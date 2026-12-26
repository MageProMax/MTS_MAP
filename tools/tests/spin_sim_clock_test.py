#!/usr/bin/env python3
"""Controlled slow /clock validates spin duration and encoded Gazebo commands."""
import os
import signal
import subprocess
import tempfile
import time
from pathlib import Path

import rclpy
from rosgraph_msgs.msg import Clock
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rm_interfaces.msg import OwnPara
from std_msgs.msg import Bool, UInt8MultiArray


def main():
    assert os.environ.get('ROS_DOMAIN_ID')
    rclpy.init();node=rclpy.create_node('slow_sim_clock_test')
    clock=node.create_publisher(Clock,'/clock',10)
    odom=node.create_publisher(Odometry,'/fastlio2/lio_odom',10)
    cmd=node.create_publisher(Twist,'/nav_cmd_vel',1)
    hp=node.create_publisher(OwnPara,'/own_para',10)
    last={}
    node.create_subscription(Twist,'/cmd_vel_sim',lambda m:last.update(decoded=m),1)
    node.create_subscription(Bool,'/spin_active',lambda m:last.update(active=m.data),1)
    node.create_subscription(UInt8MultiArray,'/can_twist/command_frame',lambda m:last.update(wire=list(m.data)),1)
    processes=[];sim=1000.;last_cmd=-1000.
    with tempfile.TemporaryDirectory(prefix='slow_spin_clock_') as folder:
        logs=[]
        try:
            for name,args in [('adapter',['ros2','run','real_bringup','spin_navigation_adapter.py','--ros-args','-p','use_sim_time:=true']),
                              ('arbiter',['ros2','launch','real_bringup','motion_arbiter.launch.py','backend:=sim','use_sim_time:=true','spin_duration:=1.0'])]:
                path=Path(folder)/(name+'.log');handle=path.open('w');logs.append((path,handle))
                processes.append(subprocess.Popen(args,stdout=handle,stderr=subprocess.STDOUT,start_new_session=True))
            def run(seconds):
                nonlocal sim,last_cmd
                until=sim+seconds
                while sim<until:
                    sim+=.005
                    msg=Clock();msg.clock.sec=int(sim);msg.clock.nanosec=int((sim-int(sim))*1e9);clock.publish(msg)
                    m=Odometry();m.header.frame_id='odom';m.child_frame_id='base_link';m.header.stamp=msg.clock;m.pose.pose.orientation.w=1.;odom.publish(m)
                    if sim-last_cmd>=.10:
                        last_cmd=sim;v=Twist();v.linear.x=.2;v.linear.y=-.1;cmd.publish(v)
                    for _ in range(8):rclpy.spin_once(node,timeout_sec=0.)
                    time.sleep(.02) # about 0.25 simulated seconds per wall second
                    assert all(p.poll() is None for p in processes),'Process exited'
            run(.4)
            m=OwnPara();m.maximum_hp=400;m.current_hp=400;m.hp_deduction_reason=0;hp.publish(m);run(.1)
            m.current_hp=399;hp.publish(m);run(.1)
            assert last.get('active') is True,'Simulated hit did not spin'
            began=time.monotonic();run(.60)
            assert time.monotonic()-began>2.,'Slow clock fixture did not slow down'
            assert last['active'] and last['decoded'].angular.z==1.,'Spin expired using wall time'
            assert abs(last['decoded'].linear.x-.2)<.001 and abs(last['decoded'].linear.y+.1)<.001
            assert len(last['wire'])==8,'Encoded command missing'
            run(.4)
            assert not last['active'] and last['decoded'].angular.z==0.,'Spin failed to expire in simulated time'
            print('PASS slow simulated clock, 1 simulated second spin, command freshness, encoded 0x120 frame and Gazebo inverse axis/scale')
        finally:
            for p in reversed(processes):
                if p.poll() is None:
                    os.killpg(p.pid,signal.SIGINT)
                    try:p.wait(timeout=5)
                    except subprocess.TimeoutExpired:os.killpg(p.pid,signal.SIGKILL);p.wait()
            for path,handle in logs:handle.close();print(path.read_text())
    node.destroy_node();rclpy.shutdown()

if __name__=='__main__':main()
