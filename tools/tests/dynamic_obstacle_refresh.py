#!/usr/bin/env python3
"""Isolated real Nav2 marking/clearing regression; use an unused ROS_DOMAIN_ID.
No robot, no velocity publisher. Compare a baseline config with --expect-stale.
"""
import json,time,os,signal,subprocess,math,sys
from pathlib import Path
import numpy as np
from PIL import Image
import yaml
import rclpy
from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy
from lifecycle_msgs.srv import ChangeState
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import OccupancyGrid
from nav2_msgs.msg import Costmap
from sensor_msgs.msg import LaserScan
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Header
from tf2_ros import StaticTransformBroadcaster
ROOT=Path(__file__).resolve().parents[2];out=ROOT/'artifacts/map_fire_validation/dynamic_obstacles'
assert os.environ.get('ROS_DOMAIN_ID'),'Set an unused ROS_DOMAIN_ID'
rclpy.init();node=rclpy.create_node('dynamic_obstacle_fixture');logs=[];processes=[]
try:
 config=Path(sys.argv[1]);baseline='--expect-stale' in sys.argv;log=open(out/('baseline_fixture.log' if baseline else 'pointcloud_fixture.log'),'w');logs.append(log)
 p=subprocess.Popen(['/opt/ros/humble/lib/nav2_planner/planner_server','--ros-args','--params-file',str(config)],stdout=log,stderr=subprocess.STDOUT,start_new_session=True);processes.append(p)
 tf=StaticTransformBroadcaster(node);transforms=[]
 for parent,child,xyz in [('map','nav_base_link',[0.,0.,0.]),('nav_base_link','base_link',[0.,0.,0.]),('base_link','livox_frame',[.22157,0.,.33018])]:
  t=TransformStamped();t.header.frame_id=parent;t.child_frame_id=child;t.transform.translation.x,t.transform.translation.y,t.transform.translation.z=xyz;t.transform.rotation.w=1.;transforms.append(t)
 tf.sendTransform(transforms)
 qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE)
 maps=node.create_publisher(OccupancyGrid,'/map',qos)
 grid=OccupancyGrid();grid.header.frame_id='map';grid.info.width=grid.info.height=200;grid.info.resolution=.05;grid.info.origin.position.x=grid.info.origin.position.y=-5.;grid.info.origin.orientation.w=1.;grid.data=[0]*40000
 # A permanent map wall must survive observation clearing.
 for iy in range(80,120):grid.data[iy*200+180]=100
 maps.publish(grid)
 clouds=node.create_publisher(PointCloud2,'/fastlio2/body_cloud',10);scans=node.create_publisher(LaserScan,'/scan',10)
 states=[];node.create_subscription(Costmap,'/global_costmap/costmap_raw',lambda m:states.append((time.monotonic(),m)),qos)
 origin=np.array([.22157,0.,.33018]);phase=['obstacle']
 def surface(x,y,zmin,zmax):
  yy,zz=np.meshgrid(np.linspace(y-.15,y+.15,9),np.linspace(zmin,zmax,27));return np.column_stack([np.full(yy.size,x),yy.ravel(),zz.ravel()])
 old=surface(2.,0.,.10,1.4);low=surface(2.,1.,.06,.15);new=surface(2.,-1.,.10,1.4)
 # True background endpoints on exactly the same rays as the previous object.
 old_background=origin+(old-origin)*((4.5-origin[0])/(2.-origin[0]))
 below=old_background[:,2]<0
 old_background[below]=origin+(old_background[below]-origin)*(-origin[2]/(old_background[below,2]-origin[2]))[:,None]
 lower=surface(2.,2.,.06,.15)
 def publish():
  pts=np.concatenate([old if phase[0]=='obstacle' else old_background,low,new,lower])
  stamp=node.get_clock().now().to_msg();clouds.publish(create_cloud_xyz32(Header(stamp=stamp,frame_id='base_link'),pts.tolist()))
  # Source-compatible narrow scan, deliberately no replacement hit at old angle.
  scan=LaserScan();scan.header=Header(stamp=stamp,frame_id='base_link');scan.angle_min=-math.pi;scan.angle_increment=.0087;scan.angle_max=math.pi;scan.range_min=.3;scan.range_max=10.;scan.ranges=[11.]*723
  if phase[0]=='obstacle':
   for point in old:
    if .1<=point[2]<=.5:
     index=int((math.atan2(point[1],point[0])+math.pi)/.0087);scan.ranges[index]=float(math.hypot(point[0],point[1]))
  scans.publish(scan)
 timer=node.create_timer(.05,publish)
 def pump(seconds):
  end=time.monotonic()+seconds
  while time.monotonic()<end:
   assert p.poll() is None
   rclpy.spin_once(node,timeout_sec=.02)
 def wait(future,seconds):
  end=time.monotonic()+seconds
  while not future.done() and time.monotonic()<end:pump(.03)
  assert future.done()
 c=node.create_client(ChangeState,'/planner_server/change_state');assert c.wait_for_service(timeout_sec=10)
 for transition in [1,3]:
  req=ChangeState.Request();req.transition.id=transition;f=c.call_async(req);wait(f,10);assert f.result().success
 pump(1.5)
 def value(x,y):
  m=states[-1][1];info=m.metadata;ix=int((x-info.origin.position.x)/info.resolution);iy=int((y-info.origin.position.y)/info.resolution)
  a=np.array(m.data,dtype=np.uint8).reshape(info.size_y,info.size_x)
  return int(a[iy-1:iy+2,ix-1:ix+2].max())
 assert states
 report={'before':value(2.,0.)};assert report['before']==254,report
 phase[0]='clear';changed=time.monotonic();pump(.05)
 while value(2.,0.)>=253 and time.monotonic()-changed<3:pump(.02)
 report.update(clearance_latency_s=time.monotonic()-changed,after=value(2.,0.),new_obstacle=value(2.,-1.),low_box=value(2.,1.),map_wall=value(4.,0.))
 pump(.5);report['after_stable']=value(2.,0.)
 print(json.dumps(report,indent=2),flush=True)
 (out/('baseline_result.json' if baseline else 'pointcloud_result.json')).write_text(json.dumps(report,indent=2)+'\n')
 if baseline: assert report['after']==254 and report['map_wall']==254,report
 else: assert report['after']<253 and report['after_stable']<253 and report['new_obstacle']==254 and report['low_box']==254 and report['map_wall']==254,report
finally:
 for p in processes:
  if p.poll() is None:os.killpg(p.pid,signal.SIGINT)
 for p in processes:
  try:p.wait(timeout=3)
  except subprocess.TimeoutExpired:os.killpg(p.pid,signal.SIGKILL);p.wait()
 node.destroy_node();rclpy.shutdown()
 for f in logs:f.close()
