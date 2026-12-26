#!/usr/bin/env python3
"""Actual Nav2 + ICP + spin adapter/CAN with a kinematic, hardware-free base.
The point cloud is synthesized from the paired PCD: tests coordinate contracts,
not sensor noise, rolling scan distortion, wheel slip or physical dynamics.
"""
import json
import math
import os
import signal
import subprocess
import time
from pathlib import Path

import numpy as np
import open3d as o3d
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from geometry_msgs.msg import Twist, TransformStamped
from nav_msgs.msg import Odometry
from nav2_msgs.action import NavigateToPose
from sensor_msgs.msg import PointCloud2, PointField
from rm_interfaces.msg import OwnPara
from tf2_ros import TransformBroadcaster

ROOT=Path(__file__).resolve().parents[2]

class Base(Node):
    def __init__(self):
        super().__init__('spin_kinematic_base')
        self.x,self.y,self.yaw=-1.96,-1.85,0.
        self.command=Twist();self.receipt=0.
        self.last=time.monotonic();self.cloud_last=0.
        points=np.asarray(o3d.io.read_point_cloud(str(ROOT/'src/rm_bnrobot_nav/maps/pcd/simmap_normal.pcd')).points)
        self.points=points[::5]
        self.odom=self.create_publisher(Odometry,'/fastlio2/lio_odom',10)
        self.cloud=self.create_publisher(PointCloud2,'/fastlio2/body_cloud',10)
        self.health=self.create_publisher(OwnPara,'/own_para',10)
        self.create_subscription(Twist,'/can_twist/commanded_velocity',self.receive,1)
        self.tf=TransformBroadcaster(self)
        self.spinning_samples=0;self.spinning_translation=0.
        self.timer=self.create_timer(.01,self.tick)

    def receive(self,msg):
        self.command=msg;self.receipt=time.monotonic()

    def tick(self):
        now=time.monotonic();dt=min(now-self.last,.05);self.last=now
        if now-self.receipt<.25:
            vx,vy,w=self.command.linear.x,self.command.linear.y,self.command.angular.z
            c,s=math.cos(self.yaw),math.sin(self.yaw)
            self.x+=(c*vx-s*vy)*dt;self.y+=(s*vx+c*vy)*dt;self.yaw+=w*dt
            if abs(w)>.5:
                self.spinning_samples+=1;self.spinning_translation+=math.hypot(vx,vy)*dt
        stamp=self.get_clock().now().to_msg()
        odom=Odometry();odom.header.stamp=stamp;odom.header.frame_id='odom';odom.child_frame_id='base_link'
        odom.pose.pose.position.x=self.x;odom.pose.pose.position.y=self.y
        odom.pose.pose.orientation.z=math.sin(self.yaw/2);odom.pose.pose.orientation.w=math.cos(self.yaw/2)
        self.odom.publish(odom)
        tf=TransformStamped();tf.header=odom.header;tf.child_frame_id='base_link'
        tf.transform.translation.x=self.x;tf.transform.translation.y=self.y
        tf.transform.rotation=odom.pose.pose.orientation;self.tf.sendTransform(tf)
        if now-self.cloud_last>.1:
            self.cloud_last=now
            p=self.points[np.sum((self.points[:,:2]-[self.x,self.y])**2,axis=1)<25].copy()
            p[:,:2]-=[self.x,self.y];c,s=math.cos(self.yaw),math.sin(self.yaw)
            p[:,:2]=p[:,:2]@np.array([[c,-s],[s,c]])
            data=np.ones((len(p),4),np.float32);data[:,:3]=p
            cloud=PointCloud2();cloud.header.stamp=stamp;cloud.header.frame_id='base_link'
            cloud.height=1;cloud.width=len(p);cloud.is_dense=True
            cloud.fields=[PointField(name=n,offset=4*i,datatype=PointField.FLOAT32,count=1) for i,n in enumerate(['x','y','z','intensity'])]
            cloud.point_step=16;cloud.row_step=16*len(p);cloud.data=data.tobytes();self.cloud.publish(cloud)

    def hp(self,value):
        m=OwnPara();m.current_hp=value;m.maximum_hp=400;m.hp_deduction_reason=0;self.health.publish(m)


def main():
    assert os.environ.get('ROS_DOMAIN_ID'),'Choose an isolated domain'
    result_path=ROOT/'log/spin_navigation_20261014/kinematic_result.json'
    log_path=ROOT/'log/spin_navigation_20261014/kinematic_nodes.log'
    processes=[]
    with log_path.open('w') as log:
        try:
            for args in [
                ['ros2','launch','real_bringup','real_nav_3d.launch.py','use_fast_lio:=false','use_rviz:=false'],
                ['ros2','run','can_twist','can_twist_node','--ros-args','-p','dry_run:=true',
                 '-p','allow_rotation:=true','-p','require_spin_permission:=true','-p','linear_limit:=1.0']]:
                processes.append(subprocess.Popen(args,stdout=log,stderr=subprocess.STDOUT,start_new_session=True))
            rclpy.init();base=Base()
            def spin(seconds):
                end=time.monotonic()+seconds
                while time.monotonic()<end:
                    rclpy.spin_once(base,timeout_sec=.002)
                    assert all(p.poll() is None for p in processes),'Node exited; inspect kinematic_nodes.log'
            spin(14.);base.hp(400);spin(.2)
            client=ActionClient(base,NavigateToPose,'/navigate_to_pose')
            assert client.wait_for_server(timeout_sec=3.),'Nav2 action unavailable'
            goal=NavigateToPose.Goal();goal.pose.header.frame_id='map';goal.pose.header.stamp=base.get_clock().now().to_msg()
            goal.pose.pose.position.x=1.04;goal.pose.pose.position.y=-1.85;goal.pose.pose.orientation.w=1.
            future=client.send_goal_async(goal)
            while not future.done():spin(.05)
            handle=future.result();assert handle.accepted,'Navigation rejected'
            outcome=handle.get_result_async();spin(.6);base.hp(399)
            deadline=time.monotonic()+30.
            while not outcome.done() and time.monotonic()<deadline:spin(.05)
            assert outcome.done(),'Navigation did not finish within 30 seconds'
            status=outcome.result().status
            distance=math.hypot(base.x-1.04,base.y+1.85)
            result={'status':status,'final_xy':[base.x,base.y],'goal':[1.04,-1.85],
                    'goal_distance_m':distance,'physical_yaw_rad':base.yaw,
                    'spinning_samples':base.spinning_samples,
                    'translation_during_spin_m':base.spinning_translation,
                    'validation_scope':'Actual Nav2/ICP with ideal kinematic base and synthetic paired point clouds'}
            result_path.write_text(json.dumps(result,indent=2));print(json.dumps(result,indent=2))
            assert status==4 and distance<.30,'Navigation failed or final position outside tolerance'
            assert base.spinning_translation>1.0 and abs(base.yaw)>2.,'Did not navigate while spinning'
            print('PASS actual MPPI navigation while hit-triggered physical base spins')
            base.destroy_node();rclpy.shutdown()
        finally:
            for p in reversed(processes):
                if p.poll() is None:
                    os.killpg(p.pid,signal.SIGINT)
                    try:p.wait(timeout=8)
                    except subprocess.TimeoutExpired:os.killpg(p.pid,signal.SIGKILL);p.wait()

if __name__=='__main__':main()
