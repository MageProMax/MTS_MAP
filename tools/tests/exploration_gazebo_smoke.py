#!/usr/bin/env python3
"""Real SLAM/frontier/Nav2/Gazebo smoke with deliberately missing prior map files."""
import json,os,signal,subprocess,time
from pathlib import Path
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy,qos_profile_sensor_data
from nav_msgs.msg import OccupancyGrid,Odometry
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
ROOT=Path(__file__).resolve().parents[2]

def main():
 assert os.environ.get('ROS_DOMAIN_ID') and os.environ.get('GAZEBO_MASTER_URI')
 directory=ROOT/'log/exploration_20261014';directory.mkdir(exist_ok=True)
 result={'map_updates':0,'known_cells':[],'distance_m':0.,'explorer':{},'tf_map_odom_messages':0,'nodes':[]}
 rclpy.init();node=Node('exploration_test');last=None
 def mapping(m):
  result['map_updates']+=1;result['known_cells'].append(int(np.sum(np.asarray(m.data)>=0)))
  np.savez_compressed(directory/'latest_map.tmp.npz',grid=np.asarray(m.data,dtype=np.int16).reshape(m.info.height,m.info.width),resolution=m.info.resolution,origin=[m.info.origin.position.x,m.info.origin.position.y]);(directory/'latest_map.tmp.npz').replace(directory/'latest_map.npz')
 def odom(m):
  nonlocal last
  p=m.pose.pose.position
  if last:result['distance_m']+=((p.x-last[0])**2+(p.y-last[1])**2)**.5
  last=(p.x,p.y)
 def status(m):result['explorer']=json.loads(m.data)
 def tf(m):result['tf_map_odom_messages']+=sum(t.header.frame_id=='map' and t.child_frame_id=='odom' for t in m.transforms)
 subs=[node.create_subscription(OccupancyGrid,'/map',mapping,QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE)),node.create_subscription(Odometry,'/odom',odom,qos_profile_sensor_data),node.create_subscription(String,'/exploration/status',status,10),node.create_subscription(TFMessage,'/tf',tf,100)]
 with (directory/'gazebo_nodes.log').open('w') as log:
  process=subprocess.Popen(['ros2','launch','sim_bringup','sim_nav_3d_total.launch.py','enable_motion_guard:=false','enable_semantic_ground_truth:=false','use_nav_plan:=true','navigation_mode:=explore','gui:=false','use_rviz:=false','map:=/tmp/no_prior_map.yaml','pcd_map:=/tmp/no_prior_map.pcd','patrol_file:=/tmp/no_prior_route.yaml'],stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
  start=time.monotonic()
  try:
   while time.monotonic()-start<180:
    rclpy.spin_once(node,timeout_sec=.01);assert process.poll() is None,'Launch exited'
    e=result['explorer']
    (directory/'gazebo_result.json').write_text(json.dumps(result,indent=2))
    if e.get('completed',0)>=2 and result['distance_m']>1. and len(result['known_cells'])>5 and max(result['known_cells'])>result['known_cells'][0]*1.1:break
   else:raise AssertionError(('Exploration did not complete two expanding-map goals',result))
   result['nodes']=node.get_node_names()
   assert 'slam_toolbox' in result['nodes'] and 'frontier_explorer' in result['nodes']
   assert not any(n in result['nodes'] for n in ['localizer_node','map_server','nav_plan_node']),result['nodes']
   result['map_publishers']=[i.node_name for i in node.get_publishers_info_by_topic('/map')]
   assert result['map_publishers']==['slam_toolbox'],result['map_publishers']
   assert result['tf_map_odom_messages']>5
   print(json.dumps(result,indent=2));print('PASS no prior YAML/PCD/route, online SLAM sole map owner, two automatic frontier goals, physical movement and map growth')
  finally:
   (directory/'gazebo_result.json').write_text(json.dumps(result,indent=2));process.send_signal(signal.SIGINT)
   try:process.wait(timeout=12)
   except subprocess.TimeoutExpired:os.killpg(process.pid,signal.SIGKILL);process.wait()
 node.destroy_node();rclpy.shutdown()

if __name__=='__main__':main()
