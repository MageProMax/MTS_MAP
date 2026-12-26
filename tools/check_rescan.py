#!/usr/bin/python3
"""Compare newly acquired PGO map and observed simulation reference, without ROS."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import sys
import numpy as np
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'src/rm_bnrobot_function/src'))
from observed_map import build,read_pcd
from scene_geometry_quality import evaluate,walls
from alignment_quality import evaluate as evaluate_checkpoints


def fit_planar(world,mapped):
    """Fit on the calibration partition; evaluation uses separate timestamps."""
    world=np.asarray(world,float);mapped=np.asarray(mapped,float)
    if len(world)<3 or world.shape!=mapped.shape or world.shape[1]!=2:
        raise ValueError('at least three matching XY calibration samples required')
    if not np.isfinite(world).all() or not np.isfinite(mapped).all() or np.linalg.matrix_rank(world-world.mean(axis=0))<2:
        raise ValueError('finite spatially diverse calibration samples required')
    u,_,vt=np.linalg.svd((world-world.mean(axis=0)).T@(mapped-mapped.mean(axis=0)))
    rotation=vt.T@u.T
    if np.linalg.det(rotation)<0:vt[-1]*=-1;rotation=vt.T@u.T
    translation=mapped.mean(axis=0)-rotation@world.mean(axis=0)
    return dict(translation_xy=translation.tolist(),yaw=math.atan2(rotation[1,0],rotation[0,0]))


def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--scan',required=True)
    options=parser.parse_args();scan=Path(options.scan).resolve()
    if json.loads((scan/'acquisition.json').read_text())['state']!='ACQUIRED':
        parser.error('complete successful acquisition required')
    world=json.loads((scan/'world_trajectory.json').read_text());world.sort(key=lambda p:p['stamp'])
    stamps=np.array([p['stamp'] for p in world]);pgo=scan/'pgo'
    poses={f[0]:list(map(float,f[1:])) for line in (pgo/'poses.txt').read_text().splitlines() if (f:=line.split())}
    paired=[]
    for line in (pgo/'timestamps.txt').read_text().splitlines():
        name,sec,nsec=line.split();stamp=int(sec)+int(nsec)/1e9
        index=int(np.searchsorted(stamps,stamp));indices=[i for i in (index-1,index) if 0<=i<len(stamps)]
        index=min(indices,key=lambda i:abs(stamps[i]-stamp));age=abs(stamps[index]-stamp)
        if age>.10:continue
        paired.append(dict(patch=name,stamp=stamp,world=world[index]['xyz'][:2],map=poses[name][:2],pose_match_age_s=age))
    if len(paired)<30:raise ValueError('insufficient independent simulated pose matches')
    train=[p for i,p in enumerate(paired) if i%3==0];heldout=[p for i,p in enumerate(paired) if i%3!=0]
    transform=fit_planar([p['world'] for p in train],[p['map'] for p in train])
    checkpoint_report=evaluate_checkpoints(dict(**transform,checkpoints=[dict(world=p['world'],map=p['map']) for p in heldout]))
    checkpoint_report.update(source='held-out Gazebo robot trajectory, not manual map landmarks',
        method='held-out simulated robot trajectory residual',
        calibration_samples=len(train),held_out_samples=len(heldout),max_pose_match_age_s=max(p['pose_match_age_s'] for p in paired))
    (scan/'trajectory_quality.json').write_text(json.dumps(checkpoint_report,indent=2)+'\n')
    (scan/'held_out_simulation_checkpoints.json').write_text(json.dumps(dict(**transform,checkpoints=heldout),indent=2)+'\n')
    geometry=walls(ROOT/'src/rm_bnrobot_sim/world/custom_room.world')
    reports={}
    for name,alignment in [('pgo',transform),('observed_reference',dict(translation_xy=[0.,0.],yaw=0.))]:
        directory=scan/name
        coverage=build(directory,directory/'nav2_observed')
        quality=evaluate(read_pcd(directory/'map.pcd'),geometry,alignment)
        (directory/'geometry_quality.json').write_text(json.dumps(quality,indent=2)+'\n')
        reports[name]=dict(coverage=coverage,geometry=quality,world_to_map=alignment,
            pcd_sha256=hashlib.sha256((directory/'map.pcd').read_bytes()).hexdigest())
    pg=reports['pgo'];ref=reports['observed_reference']
    pgo_pass=checkpoint_report['rmse_m']<=.20 and checkpoint_report['max_error_m']<=.45 and pg['geometry']['point_to_surface_rmse_m']<=.20
    reference_pass=ref['geometry']['point_to_surface_rmse_m']<=.08 and ref['geometry']['matched_points']>=1000
    preferred='pgo' if pgo_pass else ('observed_reference' if reference_pass else None)
    report=dict(method='separate FAST-LIO/PGO and ground-truth-registered LiDAR observation maps',
        trajectory_quality=checkpoint_report,candidates=reports,preferred_candidate=preferred,
        pgo_quality_pass=pgo_pass,reference_quality_pass=reference_pass,
        notes=['SDF is only a validation/motion-planning reference; no SDF occupancy copied to either map',
               'Ground-truth-registered reference is simulation-only and is not a SLAM result',
               'Candidate quality is provisional until fresh ICP localization remains stable',
               'Association gates exclude unmatched wall points; inspect per-face coverage'])
    (scan/'map_quality.json').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps(dict(preferred_candidate=preferred,pgo_trajectory_rmse_m=checkpoint_report['rmse_m'],
        pgo_wall_rmse_m=pg['geometry']['point_to_surface_rmse_m'],reference_wall_rmse_m=ref['geometry']['point_to_surface_rmse_m']),indent=2))
    if preferred is None:raise SystemExit(1)


if __name__=='__main__':main()
