#!/usr/bin/env python3
"""Read-only near-cloud snapshot; --assert-clear checks the map_fire S0 fixture."""
import sys
import json,time,math
from pathlib import Path
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from tf2_ros import Buffer,TransformListener
from sensor_msgs.msg import PointCloud2,LaserScan
from sensor_msgs_py.point_cloud2 import read_points
from livox_ros_driver2.msg import CustomMsg
from nav2_msgs.msg import Costmap
rclpy.init();n=rclpy.create_node('fire_near_cloud_readonly');last={};counts={};buf=Buffer();listener=TransformListener(buf,n)
def cb(topic,m):last[topic]=m;counts[topic]=counts.get(topic,0)+1
for topic,typ in [('/fastlio2/body_cloud',PointCloud2),('/scan',LaserScan),('/scan_2d_raw',LaserScan),('/livox/lidar',CustomMsg),('/local_costmap/costmap_raw',Costmap)]:n.create_subscription(typ,topic,lambda m,t=topic:cb(t,m),qos_profile_sensor_data)
end=time.monotonic()+6
while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.05)
out=Path(__file__).resolve().parents[2]/'artifacts/map_fire_validation/near_cloud_20261027';out.mkdir(parents=True,exist_ok=True)
report={'counts':counts}
for topic in ['/fastlio2/body_cloud','/livox/lidar']:
 if topic not in last:continue
 m=last[topic]
 if topic.endswith('body_cloud'):
  raw=read_points(m,field_names=('x','y','z'),skip_nans=True)
  p=np.column_stack([raw[name].ravel() for name in ('x','y','z')]).astype(float) if isinstance(raw,np.ndarray) and raw.dtype.names else np.array(list(raw),dtype=float).reshape(-1,3)
 else:p=np.array([[p.x,p.y,p.z] for p in m.points])
 near=p[np.linalg.norm(p[:,:2],axis=1)<1.2]
 front=near[(near[:,0]>0)&(np.abs(near[:,1])<.4)&(near[:,2]>.05)&(near[:,2]<1.55)]
 if len(front):front=front[np.argsort(np.linalg.norm(front[:,:2],axis=1))]
 report[topic]={'points':len(p),'near_points':len(near),'front_marking_points':len(front),'front_samples':front[:40].tolist(),'frame':m.header.frame_id}
 np.savez_compressed(out/(topic.split('/')[-1]+'.npz'),xyz=p)
for topic in ['/scan','/scan_2d_raw']:
 if topic not in last:continue
 m=last[topic];a=m.angle_min+np.arange(len(m.ranges))*m.angle_increment;r=np.array(m.ranges)
 valid=np.isfinite(r)&(r>=m.range_min)&(r<=m.range_max)&(np.cos(a)>.8)
 report[topic]={'minimum_front_range':float(r[valid].min()) if valid.any() else None,'frame':m.header.frame_id,'front_samples':np.column_stack([r[valid]*np.cos(a[valid]),r[valid]*np.sin(a[valid])])[:30].tolist()}
try:
 t=buf.lookup_transform('base_link','odom',Time()).transform; q=t.rotation
 c=1-2*(q.y*q.y+q.z*q.z);s=2*(q.w*q.z+q.x*q.y)
 if '/local_costmap/costmap_raw' in last:
  m=last['/local_costmap/costmap_raw'];a=np.array(m.data,dtype=np.uint8).reshape(m.metadata.size_y,m.metadata.size_x);iy,ix=np.where(a>=253)
  x=m.metadata.origin.position.x+(ix+.5)*m.metadata.resolution;y=m.metadata.origin.position.y+(iy+.5)*m.metadata.resolution
  xx=c*x-s*y+t.translation.x;yy=s*x+c*y+t.translation.y;select=(xx>0)&(xx<1.2)&(np.abs(yy)<.6)
  report['near_costmap_lethal_base']=np.column_stack([xx[select],yy[select],a[iy[select],ix[select]]]).tolist()
except Exception as e:report['tf_error']=str(e)
(out/'report.json').write_text(json.dumps(report,indent=2)+'\n');print(json.dumps({'counts':counts, 'front_points':report.get('/fastlio2/body_cloud',{}).get('front_marking_points'), 'near_lethal_cells':sum(p[2]==254 for p in report.get('near_costmap_lethal_base',[]))},indent=2));n.destroy_node();rclpy.shutdown()

if '--assert-clear' in sys.argv:
 assert counts.get('/fastlio2/body_cloud',0)>=10 and counts.get('/local_costmap/costmap_raw',0)>=10, 'missing live fixture data'
 assert report['/fastlio2/body_cloud']['front_marking_points']==0, 'ground classified as front obstacle'
 assert not any(p[2]==254 for p in report.get('near_costmap_lethal_base',[])), 'false lethal cells in front'
 assert 'tf_error' not in report, report.get('tf_error')
 print('PASS live Gazebo near-ground points and front costmap')
