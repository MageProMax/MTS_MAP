#!/usr/bin/python3
"""Check the shipped MTS task-stack launch, without a map or motion source."""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import time

import rclpy
from rcl_interfaces.srv import GetParameters
from std_msgs.msg import String
from rclpy.qos import QoSProfile,DurabilityPolicy


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--output',required=True)
    folder=Path(parser.parse_args().output).resolve();folder.mkdir(parents=True,exist_ok=False)
    if not os.environ.get('ROS_DOMAIN_ID'):raise ValueError('isolated ROS_DOMAIN_ID required')
    (folder/'empty.env').write_text('')
    (folder/'empty.env').chmod(0o600)
    report=dict(passed=False,scope='actual_mts_task_stack_launch_idle_without_map_no_model_call')
    log=(folder/'launch.log').open('w')
    process=subprocess.Popen(['ros2','launch','rm_task_agent','mts_task_stack.launch.py','use_sim_time:=false',
        'env_file:='+str(folder/'empty.env'),'state_path:='+str(folder/'closures.json'),
        'semantic_db_path:='+str(folder/'memory.sqlite3'),'task_db_path:='+str(folder/'tasks.sqlite3')],
        stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
    rclpy.init();node=rclpy.create_node('mts_launch_acceptance');latest={}
    qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
    for key,topic in [('mts','/mts_map/status'),('agent','/task_agent/status')]:
        node.create_subscription(String,topic,lambda msg,key=key:latest.update({key:json.loads(msg.data)}),qos)
    def wait(predicate):
        end=time.monotonic()+20.
        while time.monotonic()<end:
            rclpy.spin_once(node,timeout_sec=.05)
            if predicate():return
            if process.poll() is not None:raise AssertionError('launch exited; inspect launch.log')
        raise AssertionError('launch timeout: '+str(latest))
    try:
        wait(lambda:'mts' in latest and 'agent' in latest)
        assert latest['agent']['state']=='IDLE'
        assert not latest['mts']['ready']
        for name,param,expected in [('semantic_navigation','require_mts_map',True),
                                    ('semantic_memory','scene_topic','/mts_map/scene'),
                                    ('semantic_risk','scene_topic','/mts_map/scene')]:
            client=node.create_client(GetParameters,'/'+name+'/get_parameters')
            wait(client.service_is_ready)
            request=GetParameters.Request();request.names=[param]
            future=client.call_async(request);wait(future.done)
            value=future.result().values[0]
            actual=value.bool_value if isinstance(expected,bool) else value.string_value
            assert actual==expected,(name,param,actual)
        assert node.count_publishers('/map')==0
        assert node.count_publishers('/cmd_vel')==0
        report.update(passed=True,status=latest,version_checks_enabled=True,mts_scene_wired=True)
        print('PASS shipped MTS launch: version gate enabled, MTS scene wired, agent idle, no map/velocity source')
    finally:
        (folder/'result.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
        # Let ros2 launch signal its children once; signalling the whole group
        # first gives children a second SIGINT during their cleanup routines.
        try:process.send_signal(signal.SIGINT)
        except ProcessLookupError:pass
        try:process.wait(timeout=10)
        except subprocess.TimeoutExpired:os.killpg(process.pid,signal.SIGKILL);process.wait()
        log.close();node.destroy_node();rclpy.try_shutdown()


if __name__=='__main__':main()
