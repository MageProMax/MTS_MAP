"""Registered entrance state from actual RGB-D, with hysteresis and provenance.

Out-of-view or foreground occlusion is unknown, never evidence of an open door.
Closed geometry/cargo stays blocked until positive free-space reobservation.
"""
import copy
import math
import numpy as np
from .model import polygon_mask
from .metric import polygon_margin
from rm_visual_perception.inspection import project_samples


def functional_entrances(model):
    """Find known-free shared-boundary openings, without simulator entities.

    Rectilinear factory boundaries are split into separate physical openings
    using the registered static map. Explicit doors take priority.
    """
    result=copy.deepcopy(model.semantic['portals']);regions=model.semantic['regions'];grid=model.grid
    existing=[p['position'] for p in result]
    for i,a in enumerate(regions):
        for b in regions[i+1:]:
            if b['id'] not in a.get('adjacent_to',[]) and a['id'] not in b.get('adjacent_to',[]):continue
            for u,v in zip(a['polygon'],a['polygon'][1:]+a['polygon'][:1]):
                for s,t in zip(b['polygon'],b['polygon'][1:]+b['polygon'][:1]):
                    axis=0 if abs(u[0]-v[0])<1e-6 and abs(s[0]-t[0])<1e-6 and abs(u[0]-s[0])<1e-6 else 1 if abs(u[1]-v[1])<1e-6 and abs(s[1]-t[1])<1e-6 and abs(u[1]-s[1])<1e-6 else None
                    if axis is None:continue
                    along=1-axis;lo=max(min(u[along],v[along]),min(s[along],t[along]));hi=min(max(u[along],v[along]),max(s[along],t[along]))
                    if hi-lo<2*model.envelope:continue
                    values=np.arange(lo+grid.resolution/2,hi,grid.resolution);runs=[];run=[]
                    for value in values:
                        point=[0.,0.];point[axis]=u[axis];point[along]=float(value)
                        cell=grid.cell(point)
                        free=0<=cell[0]<grid.height and 0<=cell[1]<grid.width and grid.data[cell]==0
                        if free:run.append(float(value))
                        elif run:runs.append(run);run=[]
                    if run:runs.append(run)
                    for run in runs:
                        lower=run[0]-grid.resolution/2;upper=run[-1]+grid.resolution/2
                        if upper-lower<2*model.envelope+.1:continue
                        center=[0.,0.];center[axis]=u[axis];center[along]=(lower+upper)/2
                        if any(math.dist(center,p)<.8 for p in existing):continue
                        corners=[]
                        for perpendicular,parallel in ((-.15,lower),(.15,lower),(.15,upper),(-.15,upper)):
                            p=[0.,0.];p[axis]=u[axis]+perpendicular;p[along]=parallel;corners.append(p)
                        key=f'entry_{a["id"]}_{b["id"]}_{len(result)}'
                        result.append(dict(id=key,label=a['label']+'／'+b['label']+'入口',position=center,
                            gate_polygon=corners,polygon=corners,region_ids=[a['id'],b['id']],
                            derived_from='registered_region_shared_boundary_and_static_free_space'))
                        existing.append(center)
    return result


class PortalObservations:
    def __init__(self,model):
        self.model=model;self.entries=functional_entrances(model);self.states={};self.pending={};self.session=None
        self.entry_geometry={e['id']:self.samples(e) for e in self.entries}

    @staticmethod
    def samples(entry):
        polygon=np.asarray(entry['gate_polygon'],dtype=float)
        center=polygon.mean(axis=0);_,axes=np.linalg.eigh((polygon-center).T@(polygon-center))
        direction=axes[:,-1];coordinates=(polygon-center)@direction
        low,high=float(coordinates.min()),float(coordinates.max())
        width=high-low;count=max(9,math.ceil(width/.1)+1)
        xy=center+np.linspace(low+.04,high-.04,count)[:,None]*direction
        points=np.array([[*p,z] for p in xy for z in (.2,.6,1.05,1.45)])
        return points,width,count

    def ingest(self,frame,stamp):
        if 'survey_depth' not in frame:return
        camera=frame.get('visibility_camera',{})
        if abs(camera.get('observed_at',-10)-stamp)>.03:return
        if self.session!=frame.get('source_session'):
            self.pending.clear();self.session=frame.get('source_session')
        for entry in self.entries:
            points,width,count=self.entry_geometry[entry['id']]
            try:valid,measured,expected=project_samples(points,camera,frame['survey_depth'],max_range=8.)
            except (ValueError,KeyError,TypeError):return
            valid=valid.reshape(count,4);measured=measured.reshape(count,4);expected=expected.reshape(count,4)
            if np.any(valid[:,:2],axis=1).mean()<.85:continue
            # The low two bands must both be directly measured. A remote
            # foreground occluder cannot be labeled as a closed doorway.
            free=valid&(measured>expected+.18)
            surface=valid&(np.abs(measured-expected)<.22)
            # Test actual measured surface positions against the swept gate
            # envelope. A carton face can stand in front of the gate plane;
            # requiring it to coincide with that plane would miss blockage.
            origin=np.asarray(camera['translation'],dtype=float)
            scale=measured.ravel()/np.maximum(expected.ravel(),.001)
            actual=origin+(points-origin)*scale[:,None]
            collision=np.array([ok and polygon_margin(p[0],p[1],entry['gate_polygon'])>=-self.model.envelope-.04
                for ok,p in zip(valid.ravel(),actual)]).reshape(count,4)
            free &= ~collision
            columns_free=np.all(free[:,:2],axis=1)
            columns_blocked=np.any(collision[:,:2],axis=1)
            observed=columns_free|columns_blocked
            if observed.mean()<.85:continue
            longest=0;length=0
            for clear in columns_free:
                length=length+1 if clear else 0;longest=max(longest,length)
            clear_width=max(0.,(longest-1)*width/max(1,count-1))
            required_width=2*self.model.envelope+self.model.grid.resolution*math.sqrt(2)
            possible_longest=0;length=0;contains_unknown=False
            for possible,unknown in zip(columns_free|~observed,~observed):
                if possible:
                    length+=1;contains_unknown=contains_unknown or unknown
                    if contains_unknown:possible_longest=max(possible_longest,length)
                else:length=0;contains_unknown=False
            possible_width=(possible_longest+1)*width/max(1,count-1) if possible_longest else 0.
            if clear_width>=required_width:
                state='open'
            elif possible_width>=required_width:
                # An unmeasured strip could still fit the robot. Do not
                # close an entire wide entrance from its observed portion.
                continue
            elif columns_blocked.any():
                nearby=[]
                for entity in frame.get('entities',[]):
                    try:
                        p=entity['pose']['position'];label=entity['label']
                        if polygon_margin(p[0],p[1],entry['gate_polygon'])>=-entity.get('radius',.4)-.15:
                            nearby.append(label)
                    except (ValueError,KeyError,TypeError):continue
                if any(label in ('goods','drum','pallet','board') for label in nearby):state='clutter_blocked'
                elif 'person' in nearby:state='person_blocked'
                elif surface.mean()>=.75 and entry.get('derived_from') is None:state='door_closed'
                else:state='geometry_blocked'
            else:continue
            previous=self.states.get(entry['id'],{})
            if state=='person_blocked' and previous.get('blocked') and previous.get('state')!='person_blocked':
                # A passer-by cannot turn a retained closed door/cargo record
                # into a short-lived obstruction that later expires open.
                continue
            old=self.pending.get(entry['id'])
            if old is None or old['state']!=state or stamp-old['last']>1.:
                old=dict(state=state,first=stamp,last=stamp,hits=1)
            elif stamp-old['last']>=.15:
                old.update(last=stamp,hits=old['hits']+1)
            self.pending[entry['id']]=old
            if old['hits']>=3 and stamp-old['first']>=.4-1e-6:
                self.states[entry['id']]=dict(id=entry['id'],label=entry['label'],state=state,
                    observed_at=stamp,source='registered_rgbd_entrance_geometry',source_session=self.session,
                    available_width_m=clear_width,valid_column_fraction=float(observed.mean()),
                    interpretation='geometric_inference_not_door_detector' if state=='door_closed' else 'measured_registered_entrance',
                    blocked=state!='open',gate_polygon=entry['gate_polygon'],
                    region_ids=entry.get('region_ids',[]))

    def active(self,now):
        result=[]
        for entry in self.entries:
            record=copy.deepcopy(self.states.get(entry['id'],dict(id=entry['id'],label=entry['label'],state='unknown',
                observed_at=None,blocked=False,gate_polygon=entry['gate_polygon'],region_ids=entry.get('region_ids',[]))))
            age=now-record['observed_at'] if record['observed_at'] is not None else math.inf
            record['visible']=0<=age<1.5
            if record['state']=='person_blocked' and age>2.:
                record.update(state='unknown',blocked=False,visible=False)
            result.append(record)
        return result

    def blocked_mask(self,now):
        mask=np.zeros(self.model.mask.shape,dtype=bool)
        for record in self.active(now):
            if record['blocked']:mask |= polygon_mask(self.model.grid,record['gate_polygon'],self.model.envelope)
        return mask

    def regions(self,now):
        return [dict(id='observed_'+r['id'],label=r['label']+'（'+r['state']+'）',dynamic=True,
            polygon=r['gate_polygon'],risk=1.,traversability='blocked',
            source='registered_rgbd_entrance_geometry',observed_at=r['observed_at'],last_observed_at=r['observed_at'],
            persistence_policy='observed_free_space',knowledge_asserted_at=now,
            region_ids=r['region_ids']) for r in self.active(now) if r['blocked']]
