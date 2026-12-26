#!/usr/bin/env python3
"""A loop-map revision cancels old Nav2 goals and holds final motion; no hardware."""
import os,signal,subprocess,tempfile,threading,time
from pathlib import Path
import rclpy
from rclpy.action import ActionServer,CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool
from geometry_msgs.msg import Twist
from rm_interfaces.msg import Goal


def main():
 assert os.environ.get('ROS_DOMAIN_ID')
 rclpy.init();node=rclpy.create_node('mapping_gate_test');executor=MultiThreadedExecutor(num_threads=4);executor.add_node(node)
 worker=threading.Thread(target=executor.spin);worker.start();observed=[];canceled=[];output=[];permissions=[];quitting=threading.Event()
 def execute(handle):
  observed.append(handle.request.pose.pose.position.x)
  while not quitting.is_set():
   if handle.is_cancel_requested:handle.canceled();canceled.append(True);return NavigateToPose.Result()
   time.sleep(.01)
  handle.abort();return NavigateToPose.Result()
 server=ActionServer(node,NavigateToPose,'navigate_to_pose',execute,cancel_callback=lambda _:CancelResponse.ACCEPT,callback_group=ReentrantCallbackGroup())
 ready=node.create_publisher(Bool,'/pgo/map_ready',QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE))
 odoms=node.create_publisher(Odometry,'/fastlio2/lio_odom',10);commands=node.create_publisher(Twist,'/nav_cmd_vel',10)
 goals=node.create_publisher(Goal,'/navigation/exploration_goal',10);node.create_subscription(Twist,'/cmd_vel',lambda m:output.append(m.linear.x),10)
 node.create_subscription(Bool,'/spin_motion_permitted',lambda m:permissions.append(m.data),10)
 processes=[]
 with tempfile.TemporaryDirectory(prefix='mapping_gate_') as tmp:
  logpath=Path(tmp)/'nodes.log'
  with logpath.open('w') as log:
   try:
    ready.publish(Bool(data=False))
    for args in [['ros2','run','rm_bnrobot_function','nav_pose','--ros-args','-p','patrol.mode:=explore','-p','require_mapping_ready:=true'],
                 ['ros2','run','real_bringup','spin_navigation_adapter.py','--ros-args','-p','require_mapping_ready:=true']]:
     processes.append(subprocess.Popen(args,stdout=log,stderr=subprocess.STDOUT,start_new_session=True))
    def pump(seconds):
     end=time.monotonic()+seconds
     while time.monotonic()<end:
      odom=Odometry();odom.header.frame_id='odom';odom.child_frame_id='base_link';odom.header.stamp=node.get_clock().now().to_msg();odom.pose.pose.orientation.w=1.;odoms.publish(odom)
      cmd=Twist();cmd.linear.x=.2;commands.publish(cmd);time.sleep(.02)
      assert all(p.poll() is None for p in processes),logpath.read_text()
    def goal(x):
     m=Goal();m.goal_frame_id='map';m.goal_x=x;goals.publish(m)
    pump(1.5);goal(1.);pump(.4);assert not observed and output[-1]==0.,(observed,output[-5:])
    ready.publish(Bool(data=True));pump(1.8);assert observed==[1.] and abs(output[-1]-.2)<1e-5,(observed,output[-5:])
    ready.publish(Bool(data=False));pump(.4);assert canceled and output[-1]==0. and permissions[-1] is False,(canceled,output[-5:])
    goal(2.);pump(.3);assert observed==[1.],observed
    ready.publish(Bool(data=True));pump(1.8);assert observed==[1.,2.] and output[-1]>.1,(observed,output[-5:])
    print('PASS initial map wait, motion hold, loop cancels old action, new map resumes a fresh target')
   finally:
    quitting.set()
    for p in processes:p.send_signal(signal.SIGINT)
    for p in processes:
     try:p.wait(timeout=6)
     except subprocess.TimeoutExpired:os.killpg(p.pid,signal.SIGKILL);p.wait()
    print(logpath.read_text())
 server.destroy();executor.shutdown();worker.join();node.destroy_node();rclpy.shutdown()

if __name__=='__main__':main()
