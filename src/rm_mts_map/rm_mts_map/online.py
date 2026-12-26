"""Observed semantic overlay; static map identity never changes with a person.

Fire is latched until explicit clearance. People expire; confirmed cargo stays
until registered depth verifies its former occupied surfaces free.
No simulator truth is accepted here.
"""
from collections import deque
import copy
import hashlib
import json
import math
import threading
import time
import numpy as np
from .portal_observation import PortalObservations


STORED_CLASSES=frozenset(('goods','drum','pallet','board'))
RADII={'fire':2.,'person':.4,'goods':.4,'drum':.4,'pallet':.8,'board':.8}


class StaleObservation(ValueError):
    """Rejected packet, which cannot renew or replace prior valid evidence."""


class OnlineSemantics:
    def __init__(self, model, source_session=None, incident_object_policy='hard'):
        if incident_object_policy not in ('hard','lidar'):raise ValueError('incident object policy must be hard or lidar')
        self.incident_object_policy=incident_object_policy
        self.model=model;self.tracks={};self.next_id=1
        self.source_session=source_session;self.vision_session=None;self.cleared=deque(maxlen=32)
        self.frame_stamp=None;self.received_wall=0.;self.frames_seen=0;self.error='waiting for RGB-D observations'
        self.last_rejected_frame=None;self.rejected_frame_count=0
        self.lock=threading.RLock()
        self.portals=PortalObservations(model)

    def ingest(self, message, now, wall=None):
        wall=time.monotonic() if wall is None else wall
        if (message.get('source')!='rgbd_visual_observation' or message.get('map_id')!=self.model.map_id
                or message.get('frame_id')!='map'):
            raise ValueError('only map-aligned RGB-D observations for this MTS map are accepted')
        stamp=message['stamp']['sec']+message['stamp']['nanosec']*1e-9
        if not -.15<=now-stamp<=1.:
            raise StaleObservation('visual frame is stale or from the future')
        with self.lock:
            if message.get('status')!='ok':
                self.error=message.get('reason','perception unavailable');return
            if message.get('source_session')!=self.vision_session:
                self.frame_stamp=None;self.vision_session=message.get('source_session')
            if self.frame_stamp is not None and stamp<=self.frame_stamp:return
            entities=message.get('entities',[])
            if not isinstance(entities,list) or len(entities)>64:raise ValueError('invalid observation list')
            used=set()
            for raw in entities:
                label=raw.get('label')
                if label not in RADII or raw.get('source')!='rgbd_visual_observation':continue
                point=np.asarray(raw['pose']['position'],dtype=float)
                observed=float(raw['observed_at'])
                if point.shape!=(3,) or not np.isfinite(point).all() or abs(observed-stamp)>.03:continue
                if not 0<float(raw.get('ttl_s',1.))<=2.:continue
                try:cell=self.model.grid.cell(point[:2])
                except ValueError:continue
                if not (0<=cell[0]<self.model.grid.height and 0<=cell[1]<self.model.grid.width):continue
                options=[]
                for key,track in self.tracks.items():
                    if key in used or track['label']!=label:continue
                    if label=='person' and observed-track['observed_at']>1.2:continue
                    distance=math.dist(track['pose']['position'][:2],point[:2])
                    gate=1.2 if label=='fire' else (.6 if label in STORED_CLASSES and observed-track['observed_at']>1.2 else .5+1.2*max(0.,observed-track['observed_at']))
                    if distance<gate:options.append((distance,key))
                if options:
                    _,key=min(options);track=self.tracks[key];hits=track['hits']+1
                else:
                    if len(self.tracks)>=384:raise ValueError('persistent object capacity exceeded; no occupied memory was silently evicted')
                    key=f'online_{self.next_id:05d}';self.next_id+=1;track={};hits=1
                used.add(key)
                prior_goods=label in STORED_CLASSES and self.model.grid.data[cell]>0
                radius=RADII[label]
                record=copy.deepcopy(raw)
                record.update(id=key,hits=hits,label=label,radius=radius,
                    risk=0. if prior_goods else 1. if label=='fire' else .85 if label=='person' else .55 if self.incident_object_policy=='lidar' else .7,
                    prior_geometry_present=bool(prior_goods),
                    region_ids=self.model.query(dict(operation='locate',point=point[:2].tolist()))['regions'])
                if label=='fire' and track.get('hits',0)>=2:
                    old=np.asarray(track['pose']['position']);record['pose']['position']=(.8*old+.2*point).tolist()
                if label in STORED_CLASSES:
                    record.update(persistence_policy='observed_free_space',
                        navigation_policy='physical_lidar_hard_obstacle_semantic_soft_cost' if self.incident_object_policy=='lidar' else 'semantic_hard_obstacle',
                        knowledge_semantics='retained_occupied_object_not_current_camera_visibility',
                        memory_kind='persistent_incident_object',clear_views=0)
                    samples=record.get('surface_samples_map',[])
                    if not isinstance(samples,list) or len(samples)>25 or any(
                        np.asarray(p).shape!=(3,) or not np.isfinite(p).all() for p in samples):
                        record['surface_samples_map']=[]
                else:record['memory_kind']='transient_person' if label=='person' else 'latched_fire'
                dt=observed-track.get('observed_at',observed)
                if dt>.02:
                    velocity=(point[:2]-np.asarray(track['pose']['position'][:2]))/dt
                    previous=np.asarray(track.get('velocity_xy_mps',velocity))
                    velocity=.7*previous+.3*velocity
                    record['velocity_xy_mps']=velocity.tolist()
                    record['motion_state']='moving' if np.linalg.norm(velocity)>.15 else 'temporarily_stationary'
                else:record['motion_state']='unknown_single_observation'
                self.tracks[key]=record
            self._clear_reobserved(message,stamp,used)
            self.portals.ingest(message,stamp)
            self.frame_stamp=stamp;self.received_wall=wall;self.frames_seen+=1;self.error=''
            self._prune(now)

    def _clear_reobserved(self,message,stamp,seen):
        """Require three independent depth views of previously occupied surfaces.

        Recompute camera geometry; asserted clear counts without raw measured
        depths and matching stored surface indices cannot clear a record.
        """
        camera=message.get('visibility_camera',{})
        evidence=message.get('clearance_evidence',[])
        if not isinstance(evidence,list) or len(evidence)>384:return
        try:
            k=np.asarray(camera['intrinsics'],dtype=float).reshape(3,3)
            t=np.asarray(camera['translation'],dtype=float);q=np.asarray(camera['quaternion_xyzw'],dtype=float)
            if t.shape!=(3,) or q.shape!=(4,) or not np.isfinite(k).all() or not np.isfinite(t).all() or not np.isfinite(q).all():return
            if abs(np.linalg.norm(q)-1)>.001 or min(k[0,0],k[1,1])<=0:return
            if abs(float(camera['observed_at'])-stamp)>.03:return
            width,height=int(camera['width']),int(camera['height'])
        except (ValueError,KeyError,TypeError):return
        checked=set()
        for item in evidence:
            key=item.get('track_id');track=self.tracks.get(key)
            if key in checked or key in seen or track is None or track['label'] not in STORED_CLASSES:continue
            checked.add(key)
            samples=track.get('surface_samples_map',[])
            if len(samples)<6 or track['hits']<2:continue
            if self.source_session is not None and item.get('mts_source_session')!=self.source_session:continue
            if item.get('source')!='registered_depth_surface_reobservation':continue
            try:
                if abs(float(item['track_observed_at'])-track['observed_at'])>1e-6 or abs(float(item['observed_at'])-stamp)>.03:continue
                good=0;indices=set();rays=item['rays']
                if not isinstance(rays,list) or len(rays)>25:continue
                for ray in rays:
                    index=ray['sample_index']
                    if type(index) is not int or not 0<=index<len(samples) or index in indices:continue
                    indices.add(index)
                    point=np.asarray(samples[index])-t
                    inv=-q[:3]
                    point=point+2*np.cross(inv,np.cross(inv,point)+q[3]*point)
                    if not .15<point[2]<10.:continue
                    col,row=ray['pixel']
                    u=k[0,0]*point[0]/point[2]+k[0,2];v=k[1,1]*point[1]/point[2]+k[1,2]
                    if not (2<=col<width-2 and 2<=row<height-2) or abs(col-u)>1. or abs(row-v)>1.:continue
                    measured=float(ray['measured_depth_m'])
                    margin=.05+min(.08,float(track.get('depth_iqr_m',0.))*.25)
                    if np.isfinite(measured) and point[2]+margin<measured<=10.:good+=1
                clear=(good>=max(6,math.ceil(.7*len(samples))) and good==len(indices))
            except (ValueError,TypeError,KeyError,IndexError):clear=False
            if not clear:
                track['clear_views']=0;track.pop('clear_since',None);continue
            if stamp-track.get('last_clear_view_at',-1e10)<.15:continue
            track['last_clear_view_at']=stamp
            track.setdefault('clear_since',stamp)
            track['clear_views']=track.get('clear_views',0)+1
            if track['clear_views']>=3 and stamp-track['clear_since']>=.4-1e-9:
                self.cleared.append(dict(id=key,label=track['label'],last_observed_at=track['observed_at'],
                    cleared_at=stamp,reason='three_registered_depth_views_confirm_former_occupied_surfaces_free'))
                del self.tracks[key]
        for key,track in self.tracks.items():
            if key not in checked and key not in seen:
                track['clear_views']=0;track.pop('clear_since',None)

    def _prune(self, now):
        for key,record in list(self.tracks.items()):
            if (record['label']=='person' and now-record['observed_at']>1.2 or
                record['hits']<2 and now-record['observed_at']>2.):del self.tracks[key]

    def ready(self, now, wall=None):
        wall=time.monotonic() if wall is None else wall
        with self.lock:
            return (not self.error and self.frames_seen>=2 and self.frame_stamp is not None and
                    -.15<=now-self.frame_stamp<=1.5 and wall-self.received_wall<=2.)

    def active(self, now):
        with self.lock:
            self._prune(now)
            records=[copy.deepcopy(r) for r in self.tracks.values() if r['hits']>=2 and
                (r['label']!='person' or 0<=now-r['observed_at']<min(1.,r.get('ttl_s',1.)))]
            for record in records:
                record['visible']=0<=now-record['observed_at']<min(1.,record.get('ttl_s',1.))
                if record['label'] in STORED_CLASSES:
                    record['knowledge_asserted_at']=now
                if record['label']=='fire':
                    record['persistence_policy']='explicit_clear'
                    record['last_observed_at']=record['observed_at']
            return records

    def revision(self, now):
        records=[(r['id'],r['label'],*[round(float(v),1) for v in r['pose']['position'][:2]],
                  r['radius'],r['risk']) for r in self.active(now)]
        portals=[(r['id'],r['state'],r['blocked']) for r in self.portals.active(now)]
        return hashlib.sha256(json.dumps([sorted(records),portals]).encode()).hexdigest()

    def blocked_mask(self, now):
        mask=self.portals.blocked_mask(now);grid=self.model.grid
        for record in self.active(now):
            if record['prior_geometry_present'] or record.get('risk',0)<.7:continue
            radius=record['radius']+self.model.envelope+grid.resolution/math.sqrt(2)
            x,y=record['pose']['position'][:2];row,col=grid.cell([x,y]);span=math.ceil(radius/grid.resolution)+1
            r0,r1=max(0,row-span),min(grid.height,row+span+1)
            c0,c1=max(0,col-span),min(grid.width,col+span+1)
            rr,cc=np.mgrid[r0:r1,c0:c1]
            gx,gy=(cc+.5)*grid.resolution,(rr+.5)*grid.resolution
            wx=grid.origin[0]+grid.c*gx-grid.s*gy;wy=grid.origin[1]+grid.s*gx+grid.c*gy
            mask[r0:r1,c0:c1]|=(wx-x)**2+(wy-y)**2<=radius**2
        return mask

    def scene_records(self, now):
        entities=[];regions=[]
        for record in self.active(now):
            if record['label'] in STORED_CLASSES or 0<=now-record['observed_at']<min(1.,record.get('ttl_s',1.)):
                entities.append(record)
            if record['label']=='fire':
                x,y=record['pose']['position'][:2]
                regions.append(dict(id='hazard_'+record['id'],label='fire_hazard',aliases=['火灾危险区'],
                    polygon=[[x+2/math.cos(math.pi/24)*math.cos(a),y+2/math.cos(math.pi/24)*math.sin(a)] for a in np.linspace(0,2*math.pi,24,endpoint=False)],
                    risk=1.,traversability='blocked',dynamic=True,source='mts_latched_visual_hazard',
                    observed_at=record['observed_at'],last_observed_at=record['observed_at'],
                    persistence_policy='explicit_clear',knowledge_asserted_at=now,
                    knowledge_semantics='active_hazard_from_last_visual_observation_not_current_camera_visibility',
                    region_ids=record['region_ids']))
        regions.extend(self.portals.regions(now))
        return regions,entities

    def clear_hazard(self, key):
        with self.lock:
            record=self.tracks.get(key)
            if record is None or record['label']!='fire':raise ValueError('unknown fire track')
            del self.tracks[key]
