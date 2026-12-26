"""Fixed survey denominator, local view planning and actual RGB-D coverage.

Predicted visibility selects views. Only conservative measured depth updates
coverage. Dynamic hazards, closed entries and failed views never remove targets.
"""
import math
import numpy as np
from rm_mts_map.model import polygon_mask
from rm_visual_perception.inspection import project_samples,rotation_matrix
from .factory_policy import reachable_distances,point_clear


class RegionSurvey:
    def __init__(self,model,region_id,spacing=.5,view_spacing=1.,heights=(.25,1.0),
                 required_fraction=.95,max_range=6.):
        if not .2<=spacing<=1. or not .5<=view_spacing<=2. or not .5<=required_fraction<=1.:
            raise ValueError('invalid coverage settings')
        self.model=model;self.region_id=region_id;self.required_fraction=required_fraction
        self.max_range=max_range;self.hfov=math.radians(60.);self.heights=tuple(heights)
        self.camera_geometry=None
        grid=model.grid;region=model.records[region_id]
        area=polygon_mask(grid,region['polygon'],0.)
        step=max(1,round(spacing/grid.resolution));sample=np.zeros(area.shape,dtype=bool)
        sample[step//2::step,step//2::step]=True
        self.cells=np.argwhere(area&(grid.data==0)&sample)
        xy=np.array([grid.world(cell) for cell in self.cells],dtype=float).reshape(-1,2)
        self.targets=np.array([[x,y,z] for x,y in xy for z in self.heights],dtype=float).reshape(-1,3)
        self.hits=np.zeros(len(self.targets),dtype=np.uint8)
        self.occluded=np.zeros(len(self.targets),dtype=bool);self.invalid_depth=self.occluded.copy()
        self.reachable_visibility=self.occluded.copy();self.fire_excluded=self.occluded.copy()
        self.last_seen=np.full(len(self.targets),-np.inf)
        self.observed_at=np.full(len(self.targets),np.nan)
        self.evidence_frames=[];self.visits={};self.failed_views=set();self.visit_history=[]
        self.visibility={};self.route=[];self.last_stamp=-math.inf;self.last_reason='等待实际 RGB-D 观测'
        self.deferred_positions=[]
        stride=max(1,round(view_spacing/grid.resolution));lattice=np.zeros(area.shape,dtype=bool)
        lattice[stride//2::stride,stride//2::stride]=True
        points=[grid.world(cell) for cell in np.argwhere(area&model.base_mask&lattice)]
        points += [list(n['position']) for n in model.nodes.values() if area[tuple(n['cell'])] and model.base_mask[tuple(n['cell'])]]
        self.positions=[]
        for p in points:
            if not any(math.dist(p,q)<.35 for q in self.positions):self.positions.append(p)
        self.views=[dict(id=f'{i}:{j}',point=p,yaw=j*math.pi/4) for i,p in enumerate(self.positions) for j in range(8)]
        self.view_points=np.asarray([v['point'] for v in self.views]).reshape(-1,2)
        self.view_yaws=np.asarray([v['yaw'] for v in self.views]);self.view_occlusion={}
        self.view_indices={v['id']:i for i,v in enumerate(self.views)}
        self.view_ids=tuple(self.view_indices)
        self.view_penalties=np.zeros(len(self.views))
        self.position_indices={tuple(p):i for i,p in enumerate(self.positions)}
        self.blocked_at=np.full((len(self.positions),len(self.targets)),-np.inf)

    @property
    def covered(self):return self.hits>=2

    @property
    def complete(self):return bool(len(self.targets)) and float(np.mean(self.covered))>=self.required_fraction

    def observe(self,frame):
        camera=frame['visibility_camera'];depth=frame['survey_depth'];stamp=float(camera['observed_at'])
        if not math.isfinite(stamp) or stamp<=self.last_stamp:return 0
        self.last_stamp=stamp
        valid,measured,expected,frustum=project_samples(self.targets,camera,depth,self.max_range,return_frustum=True)
        k=np.asarray(camera['intrinsics'],dtype=float)
        self.hfov=2*math.atan(float(camera['width'])/(2*k[0,0]))
        rotation=rotation_matrix(camera['quaternion_xyzw'])
        forward=rotation[:,2];yaw=math.atan2(forward[1],forward[0])
        c,s=math.cos(yaw),math.sin(yaw)
        # Remove the measured heading, retaining the optical mounting tilt and
        # roll. Candidate headings rotate this geometry back into the map.
        geometry=dict(intrinsics=k.copy(),width=camera['width'],height=camera['height'],
            height_m=float(camera['translation'][2]),
            rotation=np.array([[c,s,0.],[-s,c,0.],[0.,0.,1.]])@rotation)
        old=self.camera_geometry
        if (old is None or old['width']!=geometry['width'] or old['height']!=geometry['height']
            or not np.allclose(old['intrinsics'],k,rtol=0.,atol=1e-6)
            or abs(old['height_m']-geometry['height_m'])>.02
            or not np.allclose(old['rotation'],geometry['rotation'],rtol=0.,atol=.01)):
            self.camera_geometry=geometry;self.visibility.clear()
        visible=valid&(measured>=expected-.03)
        self.occluded |= valid&~visible;self.invalid_depth |= frustum&~valid
        # Recent measured foreground evidence lowers predictions only for
        # nearby, similarly directed candidate views. It never marks coverage
        # or removes survey targets. Evidence expires, allowing a passer-by's
        # former occlusion to be inspected again after other views.
        angle=self.view_yaws-yaw
        nearby=(np.linalg.norm(self.view_points-np.asarray(camera['translation'][:2]),axis=1)<1.)
        nearby &= np.abs(np.arctan2(np.sin(angle),np.cos(angle)))<math.radians(18)
        for index in np.flatnonzero(nearby):
            key=self.view_ids[index]
            if key not in self.view_occlusion:
                self.view_occlusion[key]=np.full(len(self.targets),-np.inf)
            times=self.view_occlusion[key]
            times[valid]=np.where(visible[valid],-np.inf,stamp)
        self._record_blockers(camera,stamp,valid&~visible&~self.covered,measured,expected)
        self.blocked_at[:,visible]=-np.inf
        independent=visible&(stamp-self.last_seen>=.1-1e-6)
        before=self.covered.copy()
        self.hits[independent]=np.minimum(2,self.hits[independent]+1)
        self.last_seen[independent]=stamp
        newly=self.covered&~before;self.observed_at[newly]=stamp
        count=int(newly.sum())
        if independent.any():
            self.evidence_frames.append(dict(observed_at=stamp,source_session=frame['source_session'],
                newly_covered=count,valid_samples=int(independent.sum()),camera_position=camera['translation']))
        return count

    def _record_blockers(self,camera,stamp,blocked,measured,expected):
        """Discount candidate sightlines passing close to a measured foreground.

        The depth block minimum is only an estimate of the obstruction's
        position. It may lower a score but cannot veto a route or add hits.
        """
        samples=np.flatnonzero(blocked)
        if not len(samples) or not self.positions:return
        origin=np.asarray(camera['translation'])
        targets=self.targets[samples]
        # Optical depths scale linearly along the same camera ray.
        offsets=(origin-targets)*(1.-measured[samples]/expected[samples])[:,None]
        candidates=np.column_stack((self.positions,np.full(len(self.positions),origin[2])))
        rays=candidates[:,None,:]-targets
        lengths=np.einsum('ijk,ijk->ij',rays,rays)
        projection=np.einsum('ijk,jk->ij',rays,offsets)
        fraction=projection/np.maximum(lengths,1e-9)
        separation_sq=np.einsum('ij,ij->i',offsets,offsets)-fraction*projection
        # The foreground must lie between the target and candidate camera.
        rows,cols=np.nonzero((fraction>0.)&(fraction<1.)&(separation_sq<.20**2))
        self.blocked_at[rows,samples[cols]]=stamp

    def _visible(self,view):
        key=(view['id'],round(self.hfov,4))
        if key in self.visibility:return self.visibility[key]
        points=self.targets;start=np.array(view['point']);delta=points[:,:2]-start
        distance=np.linalg.norm(delta,axis=1)
        angle=np.arctan2(delta[:,1],delta[:,0])-view['yaw']
        selected=(distance>=.6)&(distance<=self.max_range)&(np.abs(np.arctan2(np.sin(angle),np.cos(angle)))<=self.hfov/2-.04)
        if self.camera_geometry is not None:
            camera=self.camera_geometry;c,s=math.cos(view['yaw']),math.sin(view['yaw'])
            rotation=np.array([[c,-s,0.],[s,c,0.],[0.,0.,1.]])@camera['rotation']
            optical=(points-np.array([*start,camera['height_m']]))@rotation
            z=optical[:,2];safe_z=np.where(z>.001,z,1.);k=camera['intrinsics']
            u=k[0,0]*optical[:,0]/safe_z+k[0,2];v=k[1,1]*optical[:,1]/safe_z+k[1,2]
            selected &= ((z>=.2)&(z<=self.max_range)&(u>=2)&(u<camera['width']-2)
                         &(v>=2)&(v<camera['height']-2))
        indices=np.flatnonzero(selected)
        if len(indices):
            grid=self.model.grid
            t=np.linspace(0.,1.,math.ceil(self.max_range/(grid.resolution*.5))+1)
            rays=start[None,None,:]+delta[indices,None,:]*t[None,:,None]
            x=rays[:,:,0]-grid.origin[0];y=rays[:,:,1]-grid.origin[1]
            cols=np.floor((grid.c*x+grid.s*y)/grid.resolution).astype(int)
            rows=np.floor((-grid.s*x+grid.c*y)/grid.resolution).astype(int)
            inside=(rows>=0)&(rows<grid.height)&(cols>=0)&(cols<grid.width)
            free=grid.data[np.clip(rows,0,grid.height-1),np.clip(cols,0,grid.width-1)]==0
            selected[indices]&=np.all(inside&free,axis=1)
        self.visibility[key]=selected
        return selected

    def plan(self,start,scene,now,navigation_clear=None,max_views=32):
        distances=reachable_distances(self.model,start,scene,now)
        self.deferred_positions=[entry for entry in self.deferred_positions if now<entry['until']]
        self.reachable_visibility[:]=False;self.fire_excluded[:]=False
        for region in scene.get('regions',[]):
            if region.get('label')=='fire_hazard':
                mask=polygon_mask(self.model.grid,region['polygon'],0.)
                self.fire_excluded |= np.repeat(mask[self.cells[:,0],self.cells[:,1]],len(self.heights))
        # Fade the preference for untried angles as moving obstacles clear.
        age=now-self.blocked_at
        weights=np.where(age>=0.,.15+.85*np.minimum(age/90.,1.),1.)
        options=[];eligible_positions={}
        for view in self.views:
            if self.visits.get(view['id'],0)>=2:continue
            position_key=tuple(view['point'])
            if position_key not in eligible_positions:
                cell=self.model.grid.cell(view['point']);distance=float(distances[cell])
                available=(math.isfinite(distance)
                    and not any(math.dist(view['point'],entry['point'])<.6 for entry in self.deferred_positions)
                    and point_clear(self.model,view['point'],scene,now)
                    and (navigation_clear is None or navigation_clear(view['point'])))
                eligible_positions[position_key]=distance if available else math.inf
            distance=eligible_positions[position_key]
            if not math.isfinite(distance):continue
            visible=self._visible(view)
            evidence=self.view_occlusion.get(view['id'])
            if evidence is not None:
                visible=visible&~((now>=evidence)&(now-evidence<15.))
            self.reachable_visibility |= visible
            if np.any(visible&~self.covered):options.append((view,visible,distance,weights[self.position_indices[position_key]]))
        pending=~self.covered.copy();route=[];position=start
        while options and len(route)<max_views and pending.any():
            ranked=[]
            for index,(view,visible,distance,weight) in enumerate(options):
                remaining=visible&pending
                gain=int(remaining.sum())
                travel=distance if not route else math.dist(position,view['point'])
                # First-hop distance is geodesic. Every execution connection is
                # independently checked by the MTS/Nav2 action gateway.
                score=np.dot(weight,remaining)/(1.+.25*travel)/(1.+self.visits.get(view['id'],0)
                    +self.view_penalties[self.view_indices[view['id']]])
                ranked.append((score,gain,-travel,-index,index))
            _,gain,_,_,index=max(ranked)
            if gain<=0:break
            view,visible,distance,_=options.pop(index)
            route.append(dict(view,expected_unobserved_samples=gain))
            pending &= ~visible;position=view['point']
        self.route=route
        self.last_reason=('需要前往其他方向补看' if route else '无剩余可达观察方向；可能被遮挡、禁行或入口阻断')
        return route

    def defer_position(self,view,until):
        self.deferred_positions.append(dict(point=list(view['point']),until=until))

    def visited(self,view,before,successful,reason=''):
        key=view['id'];self.visits[key]=self.visits.get(key,0)+1
        gain=int(self.covered.sum())-before
        if not successful:self.failed_views.add(key)
        expected=view.get('expected_unobserved_samples',0)
        if successful and expected>0:
            # Repeated low-yield views of the same foreground must not consume
            # the budget through nearby candidate IDs. Prefer other sides;
            # keep every candidate available for later retries after blockage.
            disappointment=max(0.,1.-gain/expected)
            distance=np.linalg.norm(self.view_points-np.asarray(view['point']),axis=1)
            angle=self.view_yaws-view['yaw'];angle=np.abs(np.arctan2(np.sin(angle),np.cos(angle)))
            similarity=np.maximum(0.,1.-distance/2.)**2*np.maximum(0.,1.-angle/math.radians(60.))**2
            self.view_penalties += 8.*disappointment*similarity
        self.visit_history.append(dict(view_id=key,point=view['point'],yaw=view['yaw'],
            successful=bool(successful),reason=reason,newly_covered=gain,covered_samples=int(self.covered.sum()),
            expected_unobserved_samples=expected))

    def summary(self,include_cells=False):
        total=len(self.targets);covered=int(self.covered.sum())
        result=dict(region_id=self.region_id,total_samples=total,covered_samples=covered,
            coverage_fraction=covered/total if total else 0.,required_fraction=self.required_fraction,
            complete=self.complete,heights_m=list(self.heights),denominator_policy='fixed_known_free_region_samples',
            visits=len(self.visit_history),reason=self.last_reason,planned_views=self.route,
            failed_view_attempts=sum(not v['successful'] for v in self.visit_history),
            valid_evidence_frames=len(self.evidence_frames),uncovered_reasons=self.uncovered_reasons())
        if include_cells:
            grouped=self.covered.reshape(-1,len(self.heights)) if total else np.zeros((0,len(self.heights)),dtype=bool)
            result['cells']=[dict(position=self.model.grid.world(cell),covered=bool(all(bits)),
                observed_height_samples=int(sum(bits))) for cell,bits in zip(self.cells,grouped)]
        return result

    def uncovered_reasons(self):
        pending=~self.covered;result={}
        for name,mask in (('火源隔离范围',self.fire_excluded),('曾被前景物体遮挡',self.occluded),
                          ('曾出现无效深度',self.invalid_depth),('当前无剩余可达补看视点',~self.reachable_visibility),
                          ('尚缺有效重复观测',np.ones(len(self.targets),dtype=bool))):
            selected=pending&mask;count=int(selected.sum())
            if count:result[name]=count
            pending &= ~selected
        return result

    def audit(self):
        return dict(**self.summary(True),evidence_frames=self.evidence_frames,visit_history=self.visit_history,
            targets=self.targets.tolist(),observed_at=[float(t) if math.isfinite(t) else None for t in self.observed_at])
