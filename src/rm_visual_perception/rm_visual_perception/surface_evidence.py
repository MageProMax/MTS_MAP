"""Registered-depth evidence for occupied surfaces and later free observations.

No simulator information enters these functions. A missing detection, invalid
depth, off-screen sample or occluder is never evidence that an object is gone.
"""
import math
import numpy as np
from .core import transform_point

STORED_CLASSES = frozenset(('goods', 'drum', 'pallet', 'board'))


def sample_surfaces(depth, bbox, k, translation, quaternion):
    x,y,w,h=map(float,bbox)
    if w<=0 or h<=0:return []
    points=[];depths=[]
    for v in np.linspace(y+.3*h,y+.7*h,5):
        for u in np.linspace(x+.3*w,x+.7*w,5):
            row,col=int(v),int(u)
            if not (1<=row<depth.shape[0]-1 and 1<=col<depth.shape[1]-1):continue
            patch=depth[row-1:row+2,col-1:col+2]
            valid=patch[np.isfinite(patch)&(patch>=.15)&(patch<=10.)]
            if len(valid)<8 or np.ptp(valid)>.12:continue
            z=float(np.median(valid))
            p=[(col-k[0,2])*z/k[0,0],(row-k[1,2])*z/k[1,1],z]
            world=transform_point(p,translation,quaternion)
            if not any(math.dist(world,other)<.008 for other in points):points.append(world);depths.append(z)
    if not depths:return []
    # A tilted or thin object does not fill its rectangular detector box.
    # Exclude a distant background cluster from the saved occupied surfaces;
    # otherwise unchanged wall pixels would prevent a removed board clearing.
    median=float(np.median(depths));mad=float(np.median(np.abs(np.asarray(depths)-median)))
    limit=max(.12,min(.75,3.*1.4826*mad))
    return [p for p,z in zip(points,depths) if abs(z-median)<=limit]


def clearance_evidence(depth,k,translation,quaternion,records,mts_session,observed):
    q=[-quaternion[0],-quaternion[1],-quaternion[2],quaternion[3]]
    h,w=depth.shape
    results=[]
    for record in records[:384]:
        if record.get('label') not in STORED_CLASSES or record.get('persistence_policy')!='observed_free_space':continue
        samples=record.get('surface_samples_map',[])
        if len(samples)<6:continue
        center=transform_point((np.asarray(record['pose']['position'])-translation).tolist(),[0.,0.,0.],q)
        if not .15<center[2]<10.:continue
        u=k[0,0]*center[0]/center[2]+k[0,2];v=k[1,1]*center[1]/center[2]+k[1,2]
        if not (2<=u<w-2 and 2<=v<h-2):continue
        rays=[]
        for index,point in enumerate(samples[:25]):
            optical=transform_point((np.asarray(point)-translation).tolist(),[0.,0.,0.],q)
            if not .15<optical[2]<10.:continue
            col=int(round(k[0,0]*optical[0]/optical[2]+k[0,2]))
            row=int(round(k[1,1]*optical[1]/optical[2]+k[1,2]))
            if not (2<=row<h-2 and 2<=col<w-2):continue
            patch=depth[row-1:row+2,col-1:col+2]
            valid=patch[np.isfinite(patch)&(patch>=.15)&(patch<=10.)]
            if len(valid)<9:continue
            # Minimum depth prevents a partial foreground occluder from being
            # averaged away into a spurious view of the background.
            rays.append(dict(sample_index=index,pixel=[col,row],expected_depth_m=optical[2],
                             measured_depth_m=float(valid.min())))
        results.append(dict(track_id=record['id'],track_observed_at=record['observed_at'],
            mts_source_session=mts_session,observed_at=observed,
            source='registered_depth_surface_reobservation',rays=rays))
    return results
