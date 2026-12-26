#!/usr/bin/env python3
"""ROS adapter + dry-run CAN integration: hits, turning frames, idle and stops."""
import math
import os
import signal
import subprocess
import tempfile
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rm_interfaces.msg import OwnPara
from std_msgs.msg import Bool,Float64
from sensor_msgs.msg import LaserScan
from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy


def main():
    assert os.environ.get('ROS_DOMAIN_ID'), 'Choose an isolated ROS domain'
    rclpy.init();node=rclpy.create_node('spin_navigation_test')
    odoms=node.create_publisher(Odometry,'/fastlio2/lio_odom',10)
    commands=node.create_publisher(Twist,'/nav_cmd_vel',1)
    health=node.create_publisher(OwnPara,'/own_para',10)
    stop=node.create_publisher(Bool,'/emergency_stop',1)
    scans=node.create_publisher(LaserScan,'/scan',10)
    heading=node.create_publisher(Float64,'/navigation/exploration_yaw_rate',1)
    guarded=os.environ.get('TEST_SCAN_GUARD')=='1'
    mapping_guard=os.environ.get('TEST_MAPPING_READY')=='1'
    ready=node.create_publisher(Bool,'/pgo/map_ready',QoSProfile(depth=10,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE))
    ready.publish(Bool(data=True))
    output=[];proxy=[]
    node.create_subscription(Twist,'/can_twist/commanded_velocity',lambda m: output.append(m),1)
    node.create_subscription(Odometry,'/navigation/odom',lambda m: proxy.append(m),10)
    processes=[]
    with tempfile.TemporaryDirectory(prefix='spin_nav_test_') as tmp:
        logs=[]
        try:
            for name,args in [('adapter',['ros2','run','real_bringup','spin_navigation_adapter.py','--ros-args','-p','scan_guard:='+str(guarded).lower(),'-p','require_mapping_ready:='+str(mapping_guard).lower()]),
                              ('can',['ros2','run','can_twist','can_twist_node','--ros-args',
                                      '-p','dry_run:=true','-p','allow_rotation:=true',
                                      '-p','require_spin_permission:=true','-p','spin_duration:=0.8',
                                      '-p','linear_limit:=1.0'])]:
                path=Path(tmp)/(name+'.log');log=path.open('w');logs.append((path,log))
                processes.append(subprocess.Popen(args,stdout=log,stderr=subprocess.STDOUT,start_new_session=True))
            def tick(yaw=0.,velocity=(.2,0.),seconds=.12,feed_odom=True,feed_command=True,feed_scan=True,near_wall=False):
                end=time.monotonic()+seconds
                while time.monotonic()<end:
                    if guarded and feed_scan:
                        scan=LaserScan();scan.header.frame_id='base_link';scan.header.stamp=node.get_clock().now().to_msg()
                        scan.angle_min=-math.pi;scan.angle_increment=math.pi/180;scan.angle_max=math.pi-scan.angle_increment
                        scan.range_min=.3;scan.range_max=10.;scan.ranges=[3.]*360
                        if near_wall:scan.ranges[180]=.44
                        scans.publish(scan)
                    if feed_odom:
                        odom=Odometry();odom.header.frame_id='odom';odom.child_frame_id='base_link'
                        odom.header.stamp=node.get_clock().now().to_msg()
                        odom.pose.pose.orientation.z=math.sin(yaw/2);odom.pose.pose.orientation.w=math.cos(yaw/2)
                        odoms.publish(odom)
                    if feed_command:
                        cmd=Twist();cmd.linear.x,cmd.linear.y=velocity;commands.publish(cmd)
                    rclpy.spin_once(node,timeout_sec=.01)
                    for _ in range(8): rclpy.spin_once(node,timeout_sec=0.)
                    time.sleep(.01)
                assert all(p.poll() is None for p in processes), 'Process exited'
                assert output, 'No effective CAN command'
                return output[-1]
            def hp(value,reason=0):
                msg=OwnPara();msg.current_hp=value;msg.maximum_hp=400;msg.hp_deduction_reason=reason
                health.publish(msg)
            tick(seconds=1.5,feed_command=False);hp(400);tick(seconds=.08,feed_command=False)
            hp(399);tick(seconds=.08,feed_command=False)
            assert output[-1].angular.z==1.,'Hit before first navigation goal did not spin'
            tick(seconds=.9,feed_command=False)
            assert output[-1].angular.z==0.
            tick();hp(400);tick(seconds=.08)
            assert abs(output[-1].angular.z)<1e-6
            hp(399);tick(seconds=.08)
            assert abs(output[-1].angular.z-1)<1e-6,'Hit spin missing'
            for yaw in [math.pi/2,math.pi,-math.pi/2]:
                m=tick(yaw=yaw,seconds=.1)
                assert abs(m.linear.x-.2*math.cos(yaw))<.02 and abs(m.linear.y+.2*math.sin(yaw))<.02, 'World translation rotated with chassis'
                assert abs(m.angular.z-1)<1e-6
            # Static centre with changing yaw must not report an IMU lever-arm velocity.
            assert proxy and abs(proxy[-1].twist.twist.linear.x)<1e-6
            assert proxy[-1].pose.pose.orientation.w==1 and proxy[-1].twist.twist.angular.z==0
            tick(seconds=.65);assert abs(output[-1].angular.z)<1e-6,'Spin failed to expire'
            hp(398);tick(velocity=(0.,0.),seconds=.1)
            assert abs(output[-1].angular.z-1)<1e-6,'Hit at idle did not spin'
            tick(velocity=(0.,0.),seconds=.32,feed_command=False)
            assert abs(output[-1].angular.z-1)<1e-6,'Explicit idle incorrectly treated as lost moving command'
            stop.publish(Bool(data=True));m=tick(seconds=.08)
            assert m.linear.x==m.linear.y==m.angular.z==0,'Emergency stop overridden'
            stop.publish(Bool(data=False));tick(seconds=.08,feed_command=False)
            assert output[-1].angular.z==0,'Old spin resumed after stop release'
            tick();hp(397);tick(seconds=.08)
            assert output[-1].angular.z==1
            m=tick(seconds=.4,feed_command=False)
            assert m.linear.x==m.linear.y==m.angular.z==0,'Moving command loss did not inhibit spin'
            tick();hp(396);tick(seconds=.08)
            m=tick(seconds=.4,feed_odom=False)
            assert m.linear.x==m.linear.y==m.angular.z==0,'Odom loss did not inhibit spin'
            tick();hp(395,reason=5);tick(seconds=.08)
            assert output[-1].angular.z==0,'Non-armor reason triggered spin'
            if guarded:
                heading.publish(Float64(data=-.4));m=tick(seconds=.15)
                assert abs(m.angular.z+.4)<.01,'Exploration scan heading did not reach CAN output'
                m=tick(velocity=(.2,0.),near_wall=True)
                assert m.linear.x==0,'Guard allowed forward penetration'
                hp(394);m=tick(velocity=(-.2,0.),near_wall=True)
                assert m.linear.x<-.1 and m.angular.z==0,'Near-wall guard blocked retreat or allowed spin'
                tick();hp(393);tick(seconds=.08)
                assert output[-1].angular.z==1.,'Hit spin did not override exploration heading'
                heading.publish(Float64(data=0.))
                m=tick(seconds=.7,feed_scan=False)
                assert m.linear.x==m.linear.y==m.angular.z==0,'Scan loss did not stop guarded motion'
                print('PASS guarded translation plus hit spin, scan loss stops motion')
            print('PASS pre-goal idle hit, hit detection, 3 chassis headings, axis-centre odometry, spin expiry, idle hit, emergency stop, release, command loss, odom loss, non-armor reason')
        finally:
            for p in reversed(processes):
                os.killpg(p.pid,signal.SIGINT)
                try:p.wait(timeout=3)
                except subprocess.TimeoutExpired:os.killpg(p.pid,signal.SIGKILL);p.wait()
            for path,log in logs:
                log.close();print(path.read_text())
    node.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()
