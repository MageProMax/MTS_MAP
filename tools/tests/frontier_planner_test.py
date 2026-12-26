#!/usr/bin/env python3
import sys
from pathlib import Path
import numpy as np
from scipy.ndimage import distance_transform_edt
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'src/rm_bringup/real_bringup/scripts'))
from frontier_planner import select_frontier
# Connected known area with unknown exterior: retreat from frontier to known free space.
grid=np.full((100,100),-1,dtype=np.int16);grid[10:90,10:90]=0
rc,n=select_frontier(grid,(50,50),.1)
assert rc and n>0 and grid[rc]==0
assert distance_transform_edt(grid==0)[rc]*.1>=.48
assert np.linalg.norm(np.array(rc)-(50,50))*.1>=.8
# Obstacles separate an unreachable observed island from the current component.
grid[10:90,48:53]=100
rc,n=select_frontier(grid,(50,25),.1)
assert rc and rc[1]<48,rc
other,n=select_frontier(grid,(50,25),.1,blacklist=[(rc,1.)])
assert other and np.linalg.norm(np.array(other)-rc)*.1>=1.
# Fully enclosed observed map, no unknown side, means no reachable frontier.
closed=np.zeros((60,60),dtype=np.int16);closed[[0,-1],:]=100;closed[:,[0,-1]]=100
assert select_frontier(closed,(30,30),.1)[0] is None
# A corridor narrower than the padded body must not generate an unsafe goal.
narrow=np.full((60,60),100,dtype=np.int16);narrow[1:59,26:34]=0;narrow[59,:]=-1
assert select_frontier(narrow,(30,30),.1)[0] is None
# Live costmap exclusions must also exclude frontier goals and paths.
assert select_frontier(grid,(50,25),.1,allowed_cells=np.zeros(grid.shape,dtype=bool))[0] is None
print('PASS known-free frontier setback, reachable component, failed-goal exclusion, enclosed-map end, collision clearance')

# Guided destination outside the observed patch changes frontier preference;
# selected subgoals still remain observed, clear, and reachable.
guided=np.full((100,100),-1,dtype=np.int16);guided[10:90,10:90]=0
right,_=select_frontier(guided,(50,50),.1,destination_rc=(50,120))
left,_=select_frontier(guided,(50,50),.1,destination_rc=(50,-20))
assert right and left and right[1]>50 and left[1]<50
assert guided[right]==0 and guided[left]==0
print('PASS unknown-destination bias chooses opposite reachable frontiers without stepping into unknown')
