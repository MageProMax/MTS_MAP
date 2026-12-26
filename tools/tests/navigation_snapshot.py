#!/usr/bin/env python3
"""Read-only snapshot of live online map and navigation reachability."""
import json,time,sys
from pathlib import Path
import numpy as np
from scipy.ndimage import label,distance_transform_edt
import rclpy
from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy
from nav_msgs.msg import OccupancyGrid
from nav2_msgs.msg import Costmap
from rm_interfaces.msg import NavigationStatus
from tf2_ros import Buffer,TransformListener
from rclpy.time import Time
rclpy.init();node=rclpy.create_node('navigation_snapshot');maps={};status=None
buffer=Buffer();listener=TransformListener(buffer,node)
qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE)
node.create_subscription(OccupancyGrid,'/map',lambda m:maps.update(map=m),qos)
node.create_subscription(Costmap,'/global_costmap/costmap_raw',lambda m:maps.update(costmap=m),qos)
def state(m):
 global status
 status=m
node.create_subscription(NavigationStatus,'/navigation/client/status',state,10)
end=time.monotonic()+10;pose=None
while time.monotonic()<end:
 rclpy.spin_once(node,timeout_sec=.05)
 try:pose=buffer.lookup_transform('map','nav_base_link',Time())
 except Exception:continue
 if 'map' in maps and 'costmap' in maps and status:break
assert pose and status and len(maps)==2,('Missing data',list(maps),bool(pose),bool(status))
output=Path('log/map_click_20261014');output.mkdir(exist_ok=True)
report={'mode':status.mode,'state':status.state,'goal':[status.target.goal_x,status.target.goal_y], 'robot':[pose.transform.translation.x,pose.transform.translation.y]}
if len(sys.argv)==3:report['live_goal']=report['goal'];report['goal']=[float(sys.argv[1]),float(sys.argv[2])]
for name,msg in maps.items():
 info=msg.info if name=='map' else msg.metadata
 width=info.width if name=='map' else info.size_x;height=info.height if name=='map' else info.size_y
 grid=np.asarray(msg.data).reshape(height,width);np.savez_compressed(output/(name+'_snapshot.npz'),grid=grid,origin=[info.origin.position.x,info.origin.position.y],resolution=info.resolution)
 q=info.origin.orientation;yaw=np.arctan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z));c,s=np.cos(yaw),np.sin(yaw)
 def cell(xy):
  dx=xy[0]-info.origin.position.x;dy=xy[1]-info.origin.position.y
  return int(np.floor((-s*dx+c*dy)/info.resolution)),int(np.floor((c*dx+s*dy)/info.resolution))
 rc=cell(report['robot']);gc=cell(report['goal'])
 def cost(p):return int(grid[p]) if 0<=p[0]<height and 0<=p[1]<width else 'outside'
 free=(grid>=0)&(grid<=25) if name=='map' else grid<253
 groups,_=label(free,np.ones((3,3)))
 connected=cost(rc)!='outside' and cost(gc)!='outside' and groups[rc]!=0 and groups[rc]==groups[gc]
 report[name]={'robot_cell':rc,'goal_cell':gc,'robot_value':cost(rc),'goal_value':cost(gc),'connected':bool(connected),'size':[width,height]}
report['explanation']='map: -1 unknown, 0 free, 100 occupied; costmap: 253 inscribed, 254 lethal, 255 unknown'
(output/'live_reachability.json').write_text(json.dumps(report,indent=2));print(json.dumps(report,indent=2));node.destroy_node();rclpy.shutdown()
