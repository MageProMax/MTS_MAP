#!/usr/bin/env python3
"""Test final CAN ROS commands in dry_run; never opens a USB device."""
import os
import signal
import subprocess
import tempfile
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool


def test_node(node, allow_rotation):
    with tempfile.TemporaryDirectory(prefix='can_command_test_') as tmp:
        log_path = Path(tmp)/'node.log'
        with log_path.open('w') as log:
            process = subprocess.Popen(['ros2', 'run', 'can_twist', 'can_twist_node', '--ros-args',
                                        '-p', 'dry_run:=true', '-p', 'cmd_vel_timeout:=0.25',
                                        '-p', f'allow_rotation:={str(allow_rotation).lower()}'],
                                       stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            output=[]
            subscription=node.create_subscription(Twist, '/can_twist/commanded_velocity',
                                                  lambda m: output.append((m.linear.x,m.linear.y,m.angular.z)),100)
            pub=node.create_publisher(Twist, '/cmd_vel',1)
            stop=node.create_publisher(Bool, '/emergency_stop',1)
            def spin(duration):
                end=time.monotonic()+duration
                while time.monotonic()<end:
                    assert process.poll() is None, log_path.read_text()
                    rclpy.spin_once(node,timeout_sec=0.02)
            def command(x,y,w,duration=.15):
                msg=Twist();msg.linear.x=x;msg.linear.y=y;msg.angular.z=w
                output.clear()
                end=time.monotonic()+duration
                while time.monotonic()<end:
                    pub.publish(msg);rclpy.spin_once(node,timeout_sec=.02);time.sleep(.01)
                spin(.04)
                assert output,'No command output'
                return output[-1]
            try:
                spin(1.5)
                assert output and output[-1]==(0.,0.,0.)
                commanded=command(.8,-.8,.7)
                assert commanded==(.5,-.5,.7 if allow_rotation else 0.),commanded
                spin(.35)
                assert output[-1]==(0.,0.,0.),'Timeout did not clear output'
                command(.2,.1,.7)
                assert command(0.,0.,0.)==(0.,0.,0.),'Zero command overridden'
                command(.2,.1,.7)
                stop.publish(Bool(data=True));spin(.08)
                assert command(.2,.1,.7)==(0.,0.,0.),'Command bypassed stop'
                stop.publish(Bool(data=False));spin(.08)
                assert output[-1]==(0.,0.,0.),'Stop release replayed cached command'
                assert command(.2,.1,.7)==(.2,.1,.7 if allow_rotation else 0.)
                assert command(float('nan'),0.,0.)==(0.,0.,0.),'NaN accepted'
                print(f'PASS rotation={allow_rotation}: startup, clamp, timeout, zero, stop priority, release, fresh command, NaN')
            finally:
                os.killpg(process.pid,signal.SIGINT)
                try:process.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid,signal.SIGKILL);process.wait()
                node.destroy_subscription(subscription)
                node.destroy_publisher(pub);node.destroy_publisher(stop)
                print(log_path.read_text())


def main():
    if not os.environ.get('ROS_DOMAIN_ID'):
        raise RuntimeError('Set an unused ROS_DOMAIN_ID for isolated testing')
    rclpy.init();node=rclpy.create_node('can_command_test')
    try:
        test_node(node,False)
        test_node(node,True)
    finally:
        node.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()
