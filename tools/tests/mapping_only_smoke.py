#!/usr/bin/env python3
"""Pure mapping launch: no autonomy/CAN, manual simulated motion, map and PCD saving."""
import json,math,os,signal,subprocess,tempfile,time
from pathlib import Path
import rclpy
from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy,qos_profile_sensor_data
from nav_msgs.msg import OccupancyGrid,Odometry
from geometry_msgs.msg import Twist
from interface.srv import SaveMaps
ROOT=Path(__file__).resolve().parents[2]


def main():
 assert os.environ.get('ROS_DOMAIN_ID') and os.environ.get('GAZEBO_MASTER_URI')
 directory=ROOT/'log/mapping_only_20261015';directory.mkdir(parents=True,exist_ok=True)
 rclpy.init();node=rclpy.create_node('mapping_only_test');maps=[];poses=[];cmd=None
 node.create_subscription(OccupancyGrid,'/map',maps.append,QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE))
 node.create_subscription(Odometry,'/odom',lambda m:poses.append((m.pose.pose.position.x,m.pose.pose.position.y)),qos_profile_sensor_data)
 with (directory/'nodes.log').open('w') as log:
  process=subprocess.Popen(['ros2','launch','real_bringup','mapping_3d.launch.py','backend:=sim','gui:=false','use_rviz:=false'],stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
  def pump(seconds,speed=0.):
   end=time.monotonic()+seconds
   while time.monotonic()<end:
    if cmd is not None:
     m=Twist();m.linear.x=speed;cmd.publish(m)
    rclpy.spin_once(node,timeout_sec=.02);assert process.poll() is None,'Mapping launch exited'
  try:
   deadline=time.monotonic()+80
   while not maps and time.monotonic()<deadline:pump(.2)
   assert maps and poses,'Mapping failed to produce map'
   names=set(node.get_node_names());forbidden={'nav_to_pose_client','frontier_explorer','controller_server','planner_server','bt_navigator','can_twist_node','sim_can_bridge','spin_navigation_adapter'}
   assert not (names&forbidden),names
   assert not node.get_publishers_info_by_topic('/mapping/cmd_vel')
   first=poses[-1];pump(1.5);assert math.dist(first,poses[-1])<.03,'Robot moved without manual command'
   cmd=node.create_publisher(Twist,'/mapping/cmd_vel',10);pump(4.,.15);pump(.5)
   distance=math.dist(first,poses[-1]);assert distance>.3,distance
   service=node.create_client(SaveMaps,'/pgo/save_maps');assert service.wait_for_service(timeout_sec=3)
   with tempfile.TemporaryDirectory(prefix='mapping_only_save_') as tmp:
    request=SaveMaps.Request();request.file_path=tmp;request.save_patches=True;future=service.call_async(request)
    deadline=time.monotonic()+5
    while not future.done() and time.monotonic()<deadline:pump(.05)
    assert future.done() and future.result().success
    assert (Path(tmp)/'map.pcd').exists() and (Path(tmp)/'poses.txt').exists()
    saver=subprocess.Popen(['ros2','run','nav2_map_server','map_saver_cli','-f',str(Path(tmp)/'map'),'--ros-args','-p','map_subscribe_transient_local:=true','-p','use_sim_time:=true'],stdout=log,stderr=subprocess.STDOUT)
    deadline=time.monotonic()+12
    while saver.poll() is None and time.monotonic()<deadline:pump(.05)
    if saver.poll() is None:saver.terminate();saver.wait(timeout=5)
    assert saver.returncode==0 and (Path(tmp)/'map.yaml').exists() and (Path(tmp)/'map.pgm').exists(),'Grid save failed'
   result={'map_updates':len(maps),'manual_distance_m':distance,'nodes':sorted(names),'grid_saved':True,'pcd_patches_saved':True}
   (directory/'result.json').write_text(json.dumps(result,indent=2));print(json.dumps(result,indent=2))
   print('PASS mapping only: stationary without command, manual motion maps, no navigation/CAN, grid and PCD save')
  finally:
   if cmd is not None:cmd.publish(Twist())
   process.send_signal(signal.SIGINT)
   try:process.wait(timeout=12)
   except subprocess.TimeoutExpired:os.killpg(process.pid,signal.SIGKILL);process.wait()
 node.destroy_node();rclpy.shutdown()

if __name__=='__main__':main()
