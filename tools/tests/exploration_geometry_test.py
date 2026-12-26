#!/usr/bin/env python3
"""Isolated exploration regression: ground truth is for assertions only, never navigation."""
import json,os,signal,subprocess,time,math
from pathlib import Path
from collections import deque
import numpy as np
from world_geometry import load_world, distance_to_world
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy,qos_profile_sensor_data
from nav_msgs.msg import OccupancyGrid,Odometry
from std_msgs.msg import String
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
from rm_interfaces.msg import Goal,NavigationStatus
from rm_interfaces.srv import ConfigurePatrol
from std_srvs.srv import Trigger
from tf2_msgs.msg import TFMessage
ROOT=Path(__file__).resolve().parents[2]

def pose(p,q):
 a=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z));c,s=math.cos(a),math.sin(a)
 return np.array([[c,-s,p.x],[s,c,p.y],[0,0,1.]])
def seconds(s):return s.sec+s.nanosec*1e-9

def main():
 assert os.environ.get('ROS_DOMAIN_ID') and os.environ.get('GAZEBO_MASTER_URI')
 directory=ROOT/'log/exploration_collision_20261014'/os.environ.get('TEST_LABEL','fixed');directory.mkdir(parents=True,exist_ok=True)
 result={'map_updates':0,'known_cells':[],'distance_m':0.,'explorer':{},'scan_bins':{},'samples':0,'max_lio_error':0.,'max_map_pose_error':0.,'min_wall_distance':100.,'wall_errors':[]}
 shapes=load_world(ROOT/'src/rm_bnrobot_sim/world/custom_room.world')
 def wall_distance(x,y):return distance_to_world(x,y,shapes)
 rclpy.init();node=Node('exploration_geometry_test');commands=deque(maxlen=1000);truth=deque(maxlen=1000);lio=deque(maxlen=1000);mt=None;align_lio=None;align_map=None;last=None;first_stamp=None;latest_map=None
 def mapping(m):
  nonlocal latest_map
  latest_map=m
  result['map_updates']+=1;grid=np.asarray(m.data,dtype=np.int16).reshape(m.info.height,m.info.width);result['known_cells'].append(int(np.sum(grid>=0)))
  np.savez_compressed(directory/'latest_map.npz',grid=grid,resolution=m.info.resolution,origin=[m.info.origin.position.x,m.info.origin.position.y])
  if align_map is not None:
   rr,cc=np.nonzero(grid>65);points=np.stack(((cc+.5)*m.info.resolution+m.info.origin.position.x,(rr+.5)*m.info.resolution+m.info.origin.position.y,np.ones(len(rr))))
   wp=align_map@points;d=wall_distance(wp[0],wp[1]);d=d[np.isfinite(d)]
   inside_room=(wp[0]>0)&(wp[0]<8.3)&(wp[1]<-3.3)&(wp[1]>-6.3)
   result['room_occupied_cells']=int(np.sum(inside_room))
   rr,cc=np.nonzero(grid>=0);freewp=align_map@np.stack(((cc+.5)*m.info.resolution+m.info.origin.position.x,(rr+.5)*m.info.resolution+m.info.origin.position.y,np.ones(len(rr))))
   result['room_known_cells']=int(np.sum((freewp[0]>0)&(freewp[0]<8.3)&(freewp[1]<-3.3)&(freewp[1]>-6.3)))
   if len(d):result['wall_errors'].append({'p50':float(np.median(d)),'p95':float(np.percentile(d,95)),'cells':len(d)})
 def odom(m):
  nonlocal last,first_stamp
  p=m.pose.pose.position;stamp=seconds(m.header.stamp);truth.append((stamp,pose(p,m.pose.pose.orientation)))
  if first_stamp is None:first_stamp=stamp
  if last:result['distance_m']+=math.hypot(p.x-last[0],p.y-last[1])
  last=(p.x,p.y);result['sim_duration']=stamp-first_stamp
  result['min_wall_distance']=min(result['min_wall_distance'],float(wall_distance(np.array([p.x]),np.array([p.y]))[0]))
 client_status=None;route_future=None;start_future=None
 configure=node.create_client(ConfigurePatrol,'/navigation/client/configure');starter=node.create_client(Trigger,'/navigation/client/start')
 def client(m):
  nonlocal client_status
  client_status=m;result['client']={'state':m.state,'point_index':m.point_index,'point_count':m.point_count}
 def status(m):result['explorer']=json.loads(m.data)
 def tf(m):
  nonlocal mt,align_lio,align_map
  for t in m.transforms:
   if t.header.frame_id=='map' and t.child_frame_id=='odom':mt=pose(t.transform.translation,t.transform.rotation)
   if t.header.frame_id!='odom' or t.child_frame_id!='base_link' or not truth:continue
   stamp=seconds(t.header.stamp);lp=pose(t.transform.translation,t.transform.rotation)
   ts,tp=min(truth,key=lambda v:abs(v[0]-stamp))
   if abs(ts-stamp)>.15:continue
   if align_lio is None:align_lio=tp@np.linalg.inv(lp)
   err=np.linalg.norm((align_lio@lp-tp)[:2,2]);result['max_lio_error']=max(result['max_lio_error'],float(err))
   if mt is not None:
    mp=mt@lp
    if align_map is None:align_map=tp@np.linalg.inv(mp)
    err=np.linalg.norm((align_map@mp-tp)[:2,2]);result['max_map_pose_error']=max(result['max_map_pose_error'],float(err));result['samples']+=1
    with (directory/'poses.jsonl').open('a') as f:f.write(json.dumps({'t':stamp,'truth':tp.tolist(),'lio':(align_lio@lp).tolist(),'map_pose':(align_map@mp).tolist()})+'\n')
 def scan(m,key):result['scan_bins'][key]=int(np.count_nonzero(np.isfinite(m.ranges)&(np.asarray(m.ranges)<m.range_max)))
 subs=[node.create_subscription(OccupancyGrid,'/map',mapping,QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE)),node.create_subscription(Odometry,'/odom',odom,qos_profile_sensor_data),node.create_subscription(String,'/exploration/status',status,10),node.create_subscription(TFMessage,'/tf',tf,100)]
 subs.append(node.create_subscription(String,'/pgo/status',lambda m:result.update(pgo=json.loads(m.data)),10))
 subs.append(node.create_subscription(NavigationStatus,'/navigation/client/status',client,10))
 subs.append(node.create_subscription(Twist,'/cmd_vel_sim',lambda m:commands.append((node.get_clock().now().nanoseconds*1e-9,m.linear.x,m.linear.y,m.angular.z)),10))
 for topic in ('/scan','/scan_mapping'):subs.append(node.create_subscription(LaserScan,topic,lambda m,t=topic:scan(m,t),qos_profile_sensor_data))
 with (directory/'nodes.log').open('w') as log:
  process=subprocess.Popen(['ros2','launch','sim_bringup','sim_nav_3d_total.launch.py','enable_motion_guard:=false','enable_semantic_ground_truth:=false','use_nav_plan:=true','navigation_mode:=explore','gui:=false','use_rviz:=false','map:=/tmp/no_prior_map.yaml','pcd_map:=/tmp/no_prior_map.pcd','patrol_file:=/tmp/no_prior_route.yaml']+(['slam_params_file:='+os.environ['TEST_SLAM_FILE']] if os.environ.get('TEST_SLAM_FILE') else []),stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
  start=time.monotonic();saved=0
  try:
   while time.monotonic()-start<float(os.environ.get('TEST_SECONDS',240)):
    rclpy.spin_once(node,timeout_sec=.01);assert process.poll() is None,'Launch exited'
    if (os.environ.get('TEST_ROOM_ROUTE')=='1' or os.environ.get('TEST_GUIDED_GOAL')=='1') and align_map is not None and client_status is not None and configure.service_is_ready() and route_future is None:
     req=ConfigurePatrol.Request();req.mode='test';req.frame_id='map';req.loop=False;req.wait_seconds=0.
     route=[(2.,-2.3),(6.,-2.3),(7.5,-2.3),(7.5,-3.8),(7.5,-5.),(7.5,-3.8),(7.5,-2.3),(6.,-2.3),(3.,-2.3)]
     if os.environ.get('TEST_GUIDED_GOAL')=='1':req.mode='explore_goal';route=[(3.,-5.)]
     for i,(x,y) in enumerate(route):
      xy=np.linalg.inv(align_map)@np.array([x,y,1.]);g=Goal();g.goal_frame_id='map';g.goal_x=xy[0];g.goal_y=xy[1];req.points.append(g);req.point_names.append('room_'+str(i))
     if os.environ.get('TEST_GUIDED_GOAL')=='1':
      result["destination_world"]=[3.,-5.]
      info=latest_map.info;q=info.origin.orientation
      angle=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
      dx=req.points[0].goal_x-info.origin.position.x;dy=req.points[0].goal_y-info.origin.position.y
      cr=math.floor((-math.sin(angle)*dx+math.cos(angle)*dy)/info.resolution)
      cc=math.floor((math.cos(angle)*dx+math.sin(angle)*dy)/info.resolution)
      result['destination_initial_map_value']=int(latest_map.data[cr*info.width+cc]) if 0<=cr<info.height and 0<=cc<info.width else -1
      assert result['destination_initial_map_value']==-1,'Scenario destination was already observed' 
     route_future=configure.call_async(req)
    if route_future is not None and route_future.done() and start_future is None:
     assert route_future.result().success;start_future=starter.call_async(Trigger.Request())
    if os.environ.get('TEST_GUIDED_GOAL')=='1' and result['explorer'].get('state')=='destination_reached':break
    if os.environ.get('TEST_ROOM_ROUTE')=='1' and start_future is not None and client_status and client_status.state=='complete' and client_status.point_index==9:break
    if time.monotonic()-saved>1:(directory/'result.json').write_text(json.dumps(result,indent=2));saved=time.monotonic()
   assert result['samples']>100,result
   if os.environ.get('TEST_GUIDED_GOAL')=='1':
    assert result['explorer'].get('state')=='destination_reached',result
    result['destination_actual_error']=math.hypot(last[0]-3.,last[1]+5.)
    assert result['destination_actual_error']<.45,result
    assert result['room_known_cells']>1000,result
   elif os.environ.get('TEST_ROOM_ROUTE')=='1':
    assert result['client']['state']=='complete' and result['client']['point_index']==9,result
    assert result['room_known_cells']>1000,result
   else:assert result['explorer'].get('completed',0)>=2,result
   assert result['distance_m']>3,result
   assert result['max_map_pose_error']<.35,result
   assert result['min_wall_distance']>.43,result
   assert result['wall_errors'][-1]['p95']<.35,result
   if os.environ.get('TEST_SCAN_LOSS')=='1':
    motion_wait=time.monotonic()
    while time.monotonic()-motion_wait<15:
     rclpy.spin_once(node,timeout_sec=.01)
     if commands and math.hypot(commands[-1][1],commands[-1][2])>.03:break
    else:raise AssertionError('No moving command before scan-loss fault injection')
    pids=subprocess.check_output(['pgrep','-P',str(process.pid),'-f','__node:=exploration_obstacle_scan'],text=True).split()
    assert len(pids)==1,pids
    os.kill(int(pids[0]),signal.SIGTERM)
    failed_at=time.monotonic()
    while time.monotonic()-failed_at<5:rclpy.spin_once(node,timeout_sec=.02)
    recent=[m for m in commands if m[0]>node.get_clock().now().nanoseconds*1e-9-1.]
    assert len(recent)>5 and all(max(abs(v) for v in m[1:])<.001 for m in recent),recent
    result['scan_loss_stops_motion']=True
   print('PASS exploration geometry, truth clearance, two goals and map alignment')
  finally:
   (directory/'result.json').write_text(json.dumps(result,indent=2));process.send_signal(signal.SIGINT)
   try:process.wait(timeout=12)
   except subprocess.TimeoutExpired:os.killpg(process.pid,signal.SIGKILL);process.wait()
 node.destroy_node();rclpy.shutdown()

if __name__=='__main__':main()
