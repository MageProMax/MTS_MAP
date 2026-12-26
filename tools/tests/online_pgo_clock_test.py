#!/usr/bin/env python3
"""Distinguish DDS /clock lag from a real simulation time reset; isolated node only."""
import os,signal,subprocess,tempfile,time
from pathlib import Path
import rclpy
from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from std_msgs.msg import Bool,Header
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from sensor_msgs.msg import PointCloud2
from nav_msgs.msg import Odometry


def main():
 assert os.environ.get('ROS_DOMAIN_ID')
 rclpy.init();node=rclpy.create_node('pgo_clock_test')
 clock=node.create_publisher(Clock,'/clock',10);clouds=node.create_publisher(PointCloud2,'/fastlio2/body_cloud',10)
 odoms=node.create_publisher(Odometry,'/fastlio2/lio_odom',10);ready=[]
 node.create_subscription(Bool,'/pgo/map_ready',lambda m:ready.append(m.data),QoSProfile(depth=10,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE))
 with tempfile.TemporaryDirectory(prefix='pgo_clock_') as tmp:
  path=Path(tmp)/'node.log'
  with path.open('w') as log:
   process=subprocess.Popen(['ros2','run','pgo','online_pgo_node','--ros-args','-p','use_sim_time:=true'],stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
   def pump(t,seconds=.3,feed=False):
    end=time.monotonic()+seconds
    while time.monotonic()<end:
     m=Clock();m.clock.sec=int(t);m.clock.nanosec=round((t-int(t))*1e9);clock.publish(m)
     if feed:
      stamp=Clock().clock;stamp.sec=1;stamp.nanosec=100000000
      msg=create_cloud_xyz32(Header(stamp=stamp,frame_id='base_link'),[[i*.1,j*.1,.3] for i in range(20) for j in range(20)])
      odom=Odometry();odom.header.stamp=stamp;odom.header.frame_id='odom';odom.child_frame_id='base_link';odom.pose.pose.orientation.w=1.
      clouds.publish(msg);odoms.publish(odom)
     rclpy.spin_once(node,timeout_sec=.02);assert process.poll() is None,path.read_text()
   try:
    pump(1.,1.5)
    pump(1.,.5,True)  # Sensor stamp is 100 ms ahead of the received /clock.
    pump(1.1,1.)
    assert ready and ready[-1] is True,(ready,path.read_text())
    pump(4.,.3);pump(1.,.5)
    assert ready[-1] is False,(ready,path.read_text())
    print('PASS future sensor stamp does not latch map fault; real clock rollback holds motion')
   finally:
    process.send_signal(signal.SIGINT)
    try:process.wait(timeout=6)
    except subprocess.TimeoutExpired:os.killpg(process.pid,signal.SIGKILL);process.wait()
    print(path.read_text())
 node.destroy_node();rclpy.shutdown()

if __name__=='__main__':main()
