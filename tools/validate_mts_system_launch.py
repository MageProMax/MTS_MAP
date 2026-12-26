#!/usr/bin/python3
"""Smoke-test the shipped full MTS launch in isolated Gazebo, without a task."""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import time

import rclpy
from rcl_interfaces.srv import GetParameters
from rclpy.qos import QoSProfile, DurabilityPolicy
from std_msgs.msg import String
from mts_validation_support import start_launch, stop_launches


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', required=True)
    parser.add_argument('--gazebo-port', type=int, default=11488)
    parser.add_argument('--visualize', action='store_true', help='open Gazebo and RViz during validation')
    args = parser.parse_args()
    if args.visualize and not (os.environ.get('DISPLAY') or os.environ.get('WAYLAND_DISPLAY')):
        parser.error('--visualize requires a desktop DISPLAY or WAYLAND_DISPLAY')
    if not os.environ.get('ROS_DOMAIN_ID') or not 1024 <= args.gazebo_port <= 65000:
        parser.error('isolated ROS_DOMAIN_ID and valid Gazebo port required')
    folder = Path(args.output).resolve(); folder.mkdir(parents=True, exist_ok=False)
    (folder/'empty.env').write_text(''); (folder/'empty.env').chmod(0o600)
    env = dict(os.environ, GAZEBO_MASTER_URI=f'http://127.0.0.1:{args.gazebo_port}',
        GAZEBO_MODEL_DATABASE_URI='', GAZEBO_LOG_PATH=str(folder/'gazebo'))
    report = dict(passed=False, scope='shipped_full_mts_launch_idle_no_task_no_cloud_call',
                  visualization=dict(gazebo=args.visualize,rviz=args.visualize))
    log = (folder/'launch.log').open('w')
    process = start_launch(['ros2','launch','rm_task_agent','mts_system.launch.py',
        'gui:='+str(args.visualize).lower(),'use_rviz:='+str(args.visualize).lower(),
        'env_file:='+str(folder/'empty.env'),'state_path:='+str(folder/'closures.json'),
        'semantic_db_path:='+str(folder/'memory.sqlite3'),'task_db_path:='+str(folder/'tasks.sqlite3')],
        env=env, stdout=log, stderr=subprocess.STDOUT)
    rclpy.init(); node = rclpy.create_node('mts_system_launch_acceptance'); latest = {}
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    for key,topic in [('mts','/mts_map/status'),('risk','/semantic_risk/status'),
                      ('agent','/task_agent/status'),('guard','/motion_guard/status')]:
        node.create_subscription(String, topic, lambda msg,key=key:latest.update({key:json.loads(msg.data)}), qos)
    def wait(predicate, seconds=15.):
        end = time.monotonic()+seconds
        while time.monotonic()<end:
            rclpy.spin_once(node, timeout_sec=.05)
            if predicate(): return
            if process.poll() is not None: raise AssertionError('launch exited; inspect launch.log')
        raise AssertionError('launch timeout: '+str(latest))
    def parameters(name, keys):
        client = node.create_client(GetParameters, '/'+name+'/get_parameters')
        wait(client.service_is_ready)
        request = GetParameters.Request(); request.names = keys
        future = client.call_async(request); wait(future.done)
        return future.result().values
    try:
        wait(lambda:latest.get('mts',{}).get('ready') and latest.get('risk',{}).get('ready') and
             latest.get('guard',{}).get('unique_owner') and latest.get('guard',{}).get('stopped') and
             latest.get('agent',{}).get('state')=='IDLE', 180.)
        actual = {}
        for name in ('global_costmap/global_costmap','local_costmap/local_costmap'):
            radius,padding = parameters(name,['robot_radius','footprint_padding'])
            actual[name] = dict(robot_radius=radius.double_value,footprint_padding=padding.double_value)
            assert radius.double_value >= .570710678-1e-8, actual
        assert parameters('semantic_navigation',['require_mts_map'])[0].bool_value
        assert parameters('semantic_memory',['scene_topic'])[0].string_value=='/mts_map/scene'
        assert parameters('semantic_risk',['scene_topic'])[0].string_value=='/mts_map/scene'
        assert node.count_publishers('/map')==1
        assert node.count_publishers('/mts_map/scene')==1
        assert node.count_publishers('/semantic_sim/ground_truth')==0
        assert not latest['guard'].get('allowed') and not latest['guard'].get('latched')
        report.update(passed=True, status=latest, actual_costmaps=actual)
        print('PASS full launch: MTS ready, safe footprints applied, agent idle, robot stopped',flush=True)
    except Exception as exc:
        report['error']=str(exc); raise
    finally:
        (folder/'result.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
        report['startup_passed']=report['passed']
        report['shutdown']=stop_launches([('system',process,folder/'launch.log')])
        if not report['shutdown']['clean']:report.update(passed=False,error='launch processes did not exit cleanly')
        (folder/'result.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
        log.close(); node.destroy_node(); rclpy.try_shutdown()
    if not report['passed']:raise SystemExit(1)


if __name__=='__main__': main()
