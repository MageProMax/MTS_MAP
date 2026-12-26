#!/usr/bin/python3
"""Run the combined map_fire/MTS launch past all delayed startup actions.

Set an unused ROS_DOMAIN_ID and run through tools/run_system_ros.sh. No target
is submitted. Gazebo uses a separate master port and every test process is
stopped at the end.
"""
import json
import os
from pathlib import Path
import signal
import subprocess
import time

import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String, UInt8MultiArray
from lifecycle_msgs.srv import GetState


def main():
    assert os.environ.get('ROS_DOMAIN_ID'), 'Set an unused ROS_DOMAIN_ID'
    root = Path(__file__).resolve().parents[2]
    out = root / 'artifacts/map_fire_validation/mts_combined_startup'
    out.mkdir(parents=True, exist_ok=True)
    env = dict(os.environ, GAZEBO_MASTER_URI='http://127.0.0.1:11497',
               GAZEBO_IP='127.0.0.1', GAZEBO_MODEL_DATABASE_URI='',
               ROS_LOG_DIR=str(out / 'ros'))
    rclpy.init()
    node = rclpy.create_node('map_fire_mts_startup_check')
    latest = {}; counts = {'cloud': 0, 'can_frames': 0}
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(String, '/mts_map/status',
                             lambda m: latest.update(mts=json.loads(m.data)), qos)
    node.create_subscription(String, '/localizer/registration_status',
                             lambda m: latest.update(registration=json.loads(m.data)), 10)
    def cloud(_): counts['cloud'] += 1
    def can_frame(_): counts['can_frames'] += 1
    node.create_subscription(PointCloud2, '/fastlio2/body_cloud', cloud, qos_profile_sensor_data)
    node.create_subscription(UInt8MultiArray, '/can_twist/command_frame', can_frame, 10)
    log = (out / 'launch.log').open('w')
    process = subprocess.Popen([
        'ros2', 'launch', str(root / 'src/rm_bnrobot_nav/maps/map_fire/navigation_mts.launch.py'),
        'gui:=false', 'use_rviz:=false', 'use_ui:=false'],
        env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    report = {'passed': False}
    started = time.monotonic()
    try:
        while time.monotonic() - started < 180:
            rclpy.spin_once(node, timeout_sec=.05)
            assert process.poll() is None, 'combined launch exited; inspect launch.log'
            if (time.monotonic() - started >= 28 and latest.get('mts', {}).get('ready')
                    and latest.get('registration', {}).get('accepted')
                    and counts['cloud'] > 10 and counts['can_frames'] > 10):
                break
        else:
            raise AssertionError('startup timeout: ' + str(latest))
        lifecycle = {}
        for name in ('planner_server', 'controller_server', 'bt_navigator', 'map_server'):
            client = node.create_client(GetState, '/' + name + '/get_state')
            assert client.wait_for_service(timeout_sec=5), name
            future = client.call_async(GetState.Request())
            rclpy.spin_until_future_complete(node, future, timeout_sec=5)
            assert future.done() and future.result().current_state.id == 3, name
            lifecycle[name] = future.result().current_state.label
        assert node.count_publishers('/map') == 1
        assert node.count_publishers('/mts_map/scene') == 1
        # TF may legitimately report missing frames before LIO initializes.
        # Check launch failures rather than matching those startup messages.
        startup_log = (out / 'launch.log').read_text()
        assert 'Caught exception in launch' not in startup_log
        assert "launch configuration 'use_fast_lio' does not exist" not in startup_log
        report.update(passed=True, elapsed_s=time.monotonic() - started,
                      counts=counts, lifecycle=lifecycle, mts=latest['mts'],
                      registration=latest['registration'], automatic_target_submitted=False)
        print('PASS combined launch: delayed FAST-LIO, Nav2, CAN heartbeat, MTS ready', flush=True)
    finally:
        if process.poll() is None: os.killpg(process.pid, signal.SIGINT)
        try: process.wait(timeout=15)
        except subprocess.TimeoutExpired: os.killpg(process.pid, signal.SIGKILL); process.wait()
        (out / 'result.json').write_text(json.dumps(report, ensure_ascii=False, indent=2) + '\n')
        log.close(); node.destroy_node(); rclpy.try_shutdown()


if __name__ == '__main__':
    main()
