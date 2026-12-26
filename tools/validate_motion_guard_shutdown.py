#!/usr/bin/python3
"""Verify that ROS shutdown cannot unwind through Gazebo's physics callback."""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import time

import rclpy
from ament_index_python.packages import get_package_prefix
from rclpy.qos import QoSProfile, DurabilityPolicy
from std_msgs.msg import String, Bool
from geometry_msgs.msg import Twist


def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--output',required=True)
    parser.add_argument('--gazebo-port',type=int,default=11612);args=parser.parse_args()
    folder=Path(args.output).resolve();folder.mkdir(parents=True,exist_ok=False)
    plugin=Path(get_package_prefix('rm_bnrobot_sim'))/'lib/librm_guarded_planar_move.so'
    world=folder/'shutdown.world'
    world.write_text('<sdf version="1.6"><world name="shutdown"><gravity>0 0 0</gravity>'
        '<model name="robot"><link name="base_link"><inertial><mass>1</mass><inertia>'
        '<ixx>1</ixx><iyy>1</iyy><izz>1</izz></inertia></inertial></link>'
        '<plugin name="motion_guard" filename="'+str(plugin)+'"/></model></world></sdf>')
    rclpy.init();node=rclpy.create_node('motion_guard_shutdown_acceptance');latest={};report=dict(passed=False,cases=[])
    qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(String,'/motion_guard/status',lambda m:latest.update(json.loads(m.data)),qos)
    velocity=node.create_publisher(Twist,'/cmd_vel',10);lease=node.create_publisher(Bool,'/semantic_navigation/motion_lease',10)
    try:
        for index,stop_signal in enumerate((signal.SIGINT,signal.SIGTERM)):
            latest.clear();label=stop_signal.name;log_path=folder/(label+'.log')
            env=dict(os.environ,GAZEBO_MASTER_URI=f'http://127.0.0.1:{args.gazebo_port+index}',GAZEBO_MODEL_DATABASE_URI='',GAZEBO_LOG_PATH=str(folder/label))
            with log_path.open('w') as log:
                process=subprocess.Popen(['/usr/bin/gzserver','--verbose',str(world),'-s','libgazebo_ros_init.so'],env=env,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
                try:
                    end=time.monotonic()+20.
                    while time.monotonic()<end:
                        rclpy.spin_once(node,timeout_sec=.05)
                        if latest.get('stopped') and latest.get('unique_owner'):break
                        if process.poll() is not None:raise AssertionError('Gazebo exited before the test')
                    assert latest.get('stopped') and not latest.get('allowed'),latest
                    process.send_signal(stop_signal)
                    context_only_shutdown=False
                    if stop_signal==signal.SIGTERM:
                        # gazebo_ros_init handles TERM by shutting down ROS;
                        # Gazebo's physics loop remains alive until SIGINT.
                        time.sleep(.5)
                        if process.poll() is None:
                            context_only_shutdown=True
                            process.send_signal(signal.SIGINT)
                    process.wait(timeout=10.)
                    output=log_path.read_text(errors='replace')
                    assert process.returncode in (0,-int(stop_signal)),(label,process.returncode)
                    assert 'terminate called after' not in output and 'context is invalid' not in output,output
                    report['cases'].append(dict(signal=label,returncode=process.returncode,stopped_before_shutdown=True,
                        context_closed_with_physics_alive=context_only_shutdown,no_context_exception=True))
                    print('PASS',label,'returncode',process.returncode,flush=True)
                finally:
                    if process.poll() is None:os.killpg(process.pid,signal.SIGKILL);process.wait()
        report['passed']=True
    finally:
        (folder/'result.json').write_text(json.dumps(report,indent=2)+'\n')
        node.destroy_node();rclpy.try_shutdown()


if __name__=='__main__':main()
