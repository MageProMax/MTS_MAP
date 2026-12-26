#!/usr/bin/python3
"""Fixed-transform geometry validation against independent Gazebo wall surfaces.

No transform fitting occurs. This is a point-to-surface simulation cross-check,
not manually annotated landmark RMSE or real-world registration accuracy.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
from observed_map import read_pcd


def pose(text):
    values=list(map(float,(text or '0 0 0 0 0 0').split()))
    if len(values)!=6 or not np.isfinite(values).all() or max(abs(values[3]),abs(values[4]))>1e-4:
        raise ValueError('geometry evaluator supports finite planar SDF poses only')
    return values


def compose(a,b):
    c,s=math.cos(a[5]),math.sin(a[5])
    return [a[0]+c*b[0]-s*b[1],a[1]+s*b[0]+c*b[1],a[2]+b[2],0.,0.,a[5]+b[5]]


def walls(world_path,model_pose=None):
    world=ET.parse(world_path).getroot().find('world')
    room=next((m for m in world.findall('model') if m.get('name')=='room'),None)
    if room is None or room.findtext('static') not in ('1','true'):
        raise ValueError('static room geometry missing')
    root_pose=pose(room.findtext('pose')) if model_pose is None else pose(' '.join(map(str,model_pose)))
    result=[]
    for link in room.findall('link'):
        if not link.get('name','').startswith('Wall_'):
            continue
        collision=link.find('collision')
        if collision is None or collision.find('geometry/box/size') is None:
            continue
        size=list(map(float,collision.findtext('geometry/box/size').split()))
        if len(size)!=3 or not np.isfinite(size).all() or min(size)<=0:
            raise ValueError('invalid wall size')
        center=compose(compose(root_pose,pose(link.findtext('pose'))),pose(collision.findtext('pose')))
        for side in (-1,1):
            c,s=math.cos(center[5]),math.sin(center[5])
            # Two long faces; exclude short ends so corner association cannot bias residuals.
            nx,ny=-s*side,c*side
            result.append(dict(id=link.get('name')+(':front' if side==1 else ':back'),
                wall=link.get('name'),center=[center[0]+nx*size[1]/2,center[1]+ny*size[1]/2],
                tangent=[c,s],normal=[nx,ny],length=size[0],z_bounds=[center[2]-size[2]/2,center[2]+size[2]/2]))
    if len(result)<6:
        raise ValueError('insufficient independent wall faces')
    return result


def evaluate(points,surfaces,transform,z_band=(1.8,2.3),association_limit=.6,min_points=30):
    tx,ty=map(float,transform['translation_xy']);angle=float(transform['yaw'])
    if not np.isfinite([tx,ty,angle,*z_band,association_limit]).all() or z_band[0]>=z_band[1] or association_limit<=0:
        raise ValueError('invalid evaluation transform/bounds')
    points=np.asarray(points,dtype=float)
    if points.ndim!=2 or points.shape[1]!=3 or not np.isfinite(points).all():
        raise ValueError('invalid point cloud')
    band=points[(points[:,2]>=z_band[0])&(points[:,2]<=z_band[1])]
    if len(band)<min_points:
        raise ValueError('no high-wall observation samples')
    c,s=math.cos(angle),math.sin(angle)
    delta=band[:,:2]-[tx,ty]
    xy=delta@np.array([[c,-s],[s,c]]) # Inverse world->map transform for row vectors.
    nearest=np.full(len(xy),np.inf);index=np.full(len(xy),-1,dtype=int)
    signed=np.zeros(len(xy))
    for i,face in enumerate(surfaces):
        normal=np.asarray(face['normal']);tangent=np.asarray(face['tangent'])
        offset=xy-face['center'];normal_error=offset@normal;along=offset@tangent
        eligible=(np.abs(along)<=face['length']/2-.3)&(band[:,2]>=face['z_bounds'][0])&(band[:,2]<=face['z_bounds'][1])
        distance=np.abs(normal_error)
        use=eligible&(distance<nearest)
        nearest[use]=distance[use];index[use]=i;signed[use]=normal_error[use]
    matched=nearest<=association_limit
    reports=[]
    for i,face in enumerate(surfaces):
        values=signed[matched&(index==i)]
        if len(values)<min_points:
            continue
        reports.append(dict(id=face['id'],wall=face['wall'],samples=len(values),
            median_signed_residual_m=float(np.median(values)),rmse_m=float(np.sqrt(np.mean(values**2))),
            p95_abs_residual_m=float(np.quantile(np.abs(values),.95))))
    if len(set(r['wall'] for r in reports))<3:
        raise ValueError('fewer than three observed independent walls')
    observed_indices={i for i,f in enumerate(surfaces) if f['id'] in {r['id'] for r in reports}}
    values=np.array([signed[j] for j in range(len(xy)) if matched[j] and index[j] in observed_indices])
    medians=np.array([r['median_signed_residual_m'] for r in reports])
    return dict(method='fixed_transform_point_to_independent_sdf_wall_surface',transform=transform,
        transform_fitted=False,robot_calibration_samples_used=False,cloud_points=len(points),high_band_points=len(band),
        matched_points=len(values),association_limit_m=association_limit,z_band=list(z_band),
        excluded_or_unassigned_points=len(band)-len(values),faces=reports,
        point_to_surface_rmse_m=float(np.sqrt(np.mean(values**2))),p95_abs_residual_m=float(np.quantile(np.abs(values),.95)),
        face_median_rmse_m=float(np.sqrt(np.mean(medians**2))),
        independent_landmark_rmse_m=None,
        limitations=['Simulation geometry only; no manual landmark annotation',
            'Association gated at configured distance; report excludes unmatched points',
            'Point-to-surface residual does not measure tangential landmark displacement',
            'High wall band may contain other tall objects; do not infer real-world accuracy'])


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--pcd',required=True);parser.add_argument('--world',required=True)
    parser.add_argument('--scene',required=True);parser.add_argument('--output',required=True)
    args=parser.parse_args()
    scene=json.loads(Path(args.scene).read_text());alignment=scene['alignment']
    if not alignment.get('valid'):
        raise ValueError('valid frozen semantic alignment required')
    transform={k:alignment[k] for k in ('translation_xy','yaw')}
    report=evaluate(read_pcd(args.pcd),walls(args.world,scene.get('gazebo_room_pose')),transform)
    report['inputs']={name:dict(path=str(Path(path)),sha256=hashlib.sha256(Path(path).read_bytes()).hexdigest())
                     for name,path in (('pcd',args.pcd),('world',args.world),('scene',args.scene))}
    with Path(args.output).open('x') as out:json.dump(report,out,indent=2);out.write('\n')
    print(json.dumps({k:report[k] for k in ('matched_points','point_to_surface_rmse_m','face_median_rmse_m')},ensure_ascii=False))


if __name__=='__main__':main()
