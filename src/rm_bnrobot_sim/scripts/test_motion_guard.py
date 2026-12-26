#!/usr/bin/python3
"""Headless Gazebo plugin test with a minimal rigid body, separate from room navigation."""
import json
import os
import subprocess
import tempfile
import time
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile,DurabilityPolicy
from geometry_msgs.msg import Twist
from std_msgs.msg import String,Bool
from std_srvs.srv import Trigger,SetBool


def main():
    root=Path(__file__).resolve().parents[3]
    rclpy.init()
    node=Node('guard_fixture')
    qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
    states=[]
    node.create_subscription(String,'/motion_guard/status',lambda m:states.append((time.monotonic(),json.loads(m.data))),qos)
    nav=node.create_publisher(Twist,'/cmd_vel',10)
    manual=node.create_publisher(Twist,'/cmd_vel_manual',10)
    lease=node.create_publisher(Bool,'/semantic_navigation/motion_lease',10)
    clients={name:node.create_client(Trigger,'/motion_guard/'+name) for name in ('estop','reset')}
    mode=node.create_client(SetBool,'/motion_guard/manual_mode')
    plugin=root/'install/rm_bnrobot_sim/lib/librm_guarded_planar_move.so'
    with tempfile.TemporaryDirectory(prefix='rm_guard_fixture_') as folder:
        world=Path(folder)/'guard.world'
        world.write_text('''<sdf version="1.6"><world name="guard"><gravity>0 0 0</gravity><physics name="ode" type="ode"><max_step_size>0.001</max_step_size><real_time_update_rate>1000</real_time_update_rate></physics><model name="robot"><link name="base_link"><inertial><mass>1</mass><inertia><ixx>1</ixx><iyy>1</iyy><izz>1</izz></inertia></inertial><collision name="body"><geometry><box><size>0.4 0.4 0.4</size></box></geometry></collision></link><plugin name="guard" filename="'''+str(plugin)+'''"/></model></world></sdf>''')
        env=dict(os.environ,GAZEBO_MASTER_URI='http://127.0.0.1:11358',GAZEBO_LOG_PATH=folder,GAZEBO_MODEL_DATABASE_URI='')
        log=(root/'artifacts/p0_p1/motion_guard_gazebo.log').open('w')
        process=subprocess.Popen(['/usr/bin/gzserver','--verbose',str(world),'-s','libgazebo_ros_init.so'],env=env,stdout=log,stderr=subprocess.STDOUT)
        def wait(predicate,timeout=12.,publish=None):
            deadline=time.monotonic()+timeout
            while time.monotonic()<deadline:
                if publish:publish()
                rclpy.spin_once(node,timeout_sec=.02)
                if predicate():return
                if process.poll() is not None:raise AssertionError('gzserver exited; inspect motion_guard_gazebo.log')
            raise AssertionError('guard timeout: '+str(states[-3:]))
        def latest():return states[-1][1] if states else {}
        def command(pub=nav):
            msg=Twist();msg.linear.x=.2;pub.publish(msg)
        def drive():lease.publish(Bool(data=True));command()
        def call(name):
            wait(lambda:clients[name].service_is_ready())
            f=clients[name].call_async(Trigger.Request());wait(f.done);return f.result()
        try:
            wait(lambda:bool(states));wait(lambda:latest().get('stopped'))
            wait(lambda:latest().get('allowed'),publish=drive)
            assert not latest()['stopped']
            # A crashed executor cannot renew lease; the velocity publisher keeps running.
            deadline=time.monotonic()+.9
            while time.monotonic()<deadline:
                command();rclpy.spin_once(node,timeout_sec=.02)
            wait(lambda:latest().get('stopped'))
            assert not latest()['allowed']
            wait(lambda:latest().get('allowed'),publish=drive)
            assert call('estop').success
            wait(lambda:latest().get('latched') and latest().get('stopped'),publish=drive)
            lease.publish(Bool(data=False));wait(lambda:latest().get('stopped'));time.sleep(.1)
            assert call('reset').success
            wait(lambda:not latest().get('latched'))
            wait(lambda:latest().get('allowed'),publish=drive)
            # Command stream loss while the lease is renewed.
            deadline=time.monotonic()+.6
            while time.monotonic()<deadline:
                lease.publish(Bool(data=True));rclpy.spin_once(node,timeout_sec=.02)
            wait(lambda:latest().get('stopped'))
            second=node.create_publisher(Twist,'/cmd_vel',10)
            wait(lambda:not latest().get('unique_owner'),publish=drive)
            assert latest()['stopped'];node.destroy_publisher(second)
            lease.publish(Bool(data=False));wait(lambda:latest().get('stopped'));time.sleep(.1)
            f=mode.call_async(SetBool.Request(data=True));wait(f.done);assert f.result().success
            wait(lambda:latest().get('manual_mode'))
            wait(lambda:latest().get('allowed'),publish=lambda:command(manual))
            assert call('estop').success;wait(lambda:latest().get('stopped'))
            report=dict(scope='minimal_headless_gazebo_plugin',lease_loss_stop=True,command_loss_stop=True,
                estop_latched=True,reset_checked=True,multiple_publishers_stop=True,manual_mode=True,
                limitations='Does not validate custom_room navigation, physical emergency stop or real hardware.')
            (root/'artifacts/p0_p1/motion_guard_validation.json').write_text(json.dumps(report,indent=2)+'\n')
            print('PASS Gazebo watchdog, lease loss, latched estop/reset, publisher arbitration and manual ownership',flush=True)
        finally:
            process.terminate()
            try:process.wait(timeout=5)
            except subprocess.TimeoutExpired:process.kill();process.wait()
            log.close();node.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()
