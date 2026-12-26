#!/usr/bin/env python3
"""Render the ground-truth regression artifact, without controlling any ROS node."""
import json,sys
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon,Circle
from world_geometry import load_world
root=Path(__file__).resolve().parents[2]
directory=Path(sys.argv[1]) if len(sys.argv)>1 else root/'log/exploration_collision_20261014/final_retreat'
data=[json.loads(line) for line in (directory/'poses.jsonl').read_text().splitlines()]
t=np.array([d['t'] for d in data]);t-=t[0]
truth=np.array([d['truth'] for d in data])[:,:2,2]
estimate=np.array([d['map_pose'] for d in data])[:,:2,2]
fig,(ax,err)=plt.subplots(1,2,figsize=(14,6),gridspec_kw={'width_ratios':[1.4,1]})
for kind,inv,size in load_world(root/'src/rm_bnrobot_sim/world/custom_room.world'):
 tf=np.linalg.inv(inv)
 if kind=='circle':ax.add_patch(Circle(tf[:2,2],size,color='#718096'))
 else:
  p=np.array([[-size[0],-size[1],1],[size[0],-size[1],1],[size[0],size[1],1],[-size[0],size[1],1]]).T
  ax.add_patch(Polygon((tf@p)[:2].T,color='#718096'))
ax.plot(truth[:,0],truth[:,1],color='#2563eb',lw=2,label='Gazebo actual position')
ax.plot(estimate[:,0],estimate[:,1],color='#f59e0b',lw=1,linestyle='--',label='SLAM pose (initial frame aligned)')
ax.scatter(*truth[0],s=55,color='#16a34a',label='Start',zorder=5)
result=json.loads((directory/'result.json').read_text())
if result.get('destination_world'):ax.scatter(*result['destination_world'],s=90,color='#dc2626',marker='x',label='Requested destination',zorder=5)
ax.set_aspect('equal');ax.autoscale();ax.set_xlabel('World x (m)');ax.set_ylabel('World y (m)');ax.legend(loc='lower left',fontsize=8);ax.set_title('Autonomous exploration: actual collision geometry')
error=np.linalg.norm(truth-estimate,axis=1)
err.plot(t,error,color='#7c3aed');err.axhline(.35,linestyle='--',color='#dc2626',label='Test bound: 0.35 m');err.set_ylim(0,.38);err.set_xlabel('Simulation time since first aligned pose (s)');err.set_ylabel('Position error (m)');err.grid(alpha=.2);err.legend();err.set_title('Time-matched pose error (max matching gap 0.15 s)')
fig.tight_layout();fig.savefig(directory/'trajectory.png',dpi=160)
print(directory/'trajectory.png')
