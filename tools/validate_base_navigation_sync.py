#!/usr/bin/env python3
"""Isolated Gazebo smoke test for synchronized navigation and semantic execution."""
import json
import os
from pathlib import Path
import signal
import subprocess
import time

import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy
from nav_msgs.msg import OccupancyGrid, Odometry
from std_msgs.msg import String, UInt8MultiArray
from sensor_msgs.msg import Image
from lifecycle_msgs.srv import GetState

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / 'artifacts/base_navigation_sync_20261015/runtime'


def main():
    assert os.environ.get('ROS_DOMAIN_ID') and os.environ.get('GAZEBO_MASTER_URI')
    OUT.mkdir(parents=True, exist_ok=True)
    processes, handles, last, seen, states = [], [], {}, {}, []
    result = {'passed': False}
    try:
        for name, args in [
            ('base', ['ros2', 'launch', 'sim_bringup', 'sim_nav_3d_total.launch.py',
                      'gui:=false', 'use_rviz:=false']),
            ('tasks', ['ros2', 'launch', 'rm_task_agent', 'task_stack.launch.py',
                       'semantic_db_path:=' + str(OUT / 'semantic.sqlite3'),
                       'task_db_path:=' + str(OUT / 'tasks.sqlite3')]),
        ]:
            handle = (OUT / (name + '.log')).open('w')
            handles.append(handle)
            processes.append(subprocess.Popen(args, stdout=handle, stderr=subprocess.STDOUT,
                                               start_new_session=True))
        rclpy.init()
        node = rclpy.create_node('base_sync_acceptance')
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        subscriptions = []

        def receive(key, message):
            seen[key] = seen.get(key, 0) + 1
            if isinstance(message, String):
                try:
                    last[key] = json.loads(message.data)
                except ValueError:
                    return
                if key == 'task' and last[key].get('task_id') == 'base-sync-smoke':
                    states.append(last[key])
            elif key == 'truth':
                p = message.pose.pose.position
                last[key] = [p.x, p.y]
            else:
                last[key] = True

        for key, topic in [('guard', '/motion_guard/status'), ('risk', '/semantic_risk/status'),
                           ('alignment', '/semantic_sim/alignment_status'),
                           ('task', '/semantic_navigation/status')]:
            subscriptions.append(node.create_subscription(String, topic,
                lambda m, key=key: receive(key, m), qos))
        for key, topic, message in [('wire', '/can_twist/command_frame', UInt8MultiArray),
                                   ('truth', '/odom', Odometry),
                                   ('color', '/camera/color/image_raw', Image),
                                   ('depth', '/camera/depth/image_raw', Image),
                                   ('costmap', '/global_costmap/costmap', OccupancyGrid)]:
            subscriptions.append(node.create_subscription(message, topic,
                lambda m, key=key: receive(key, m), 10))
        registrations = []
        subscriptions.append(node.create_subscription(String, '/localizer/registration_status',
            lambda m: registrations.append(json.loads(m.data)), 10))

        def wait_for(predicate, seconds):
            end = time.monotonic() + seconds
            while time.monotonic() < end:
                rclpy.spin_once(node, timeout_sec=.05)
                if predicate():
                    return True
                if any(p.poll() is not None for p in processes):
                    raise RuntimeError('A launch process exited; inspect runtime logs')
            return False

        ready = lambda: (last.get('guard', {}).get('unique_owner') and
                         last.get('risk', {}).get('ready') and
                         last.get('alignment', {}).get('valid') and
                         all(last.get(k) for k in ['costmap', 'wire', 'color', 'depth']))
        assert wait_for(ready, 150), 'Navigation/semantic/CAN/camera readiness timeout: ' + str(last)
        assert node.count_publishers('/semantic_sim/ground_truth') == 1, 'Duplicate semantic scene publishers'
        result['ready'] = dict(last)
        result['registration_sample'] = registrations[-1] if registrations else None
        assert last['guard']['stopped'], 'Idle semantic stack did not remain stopped'
        assert 'nav_plan_node' not in node.get_node_names(), 'Patrol decision started unexpectedly'
        for server in ['planner_server', 'controller_server', 'bt_navigator']:
            client = node.create_client(GetState, '/' + server + '/get_state')
            assert client.wait_for_service(timeout_sec=3), server + ' lifecycle service missing'
            future = client.call_async(GetState.Request())
            assert wait_for(future.done, 5), server + ' lifecycle query timed out'
            assert future.result().current_state.label == 'active', server + ' inactive'
        publisher = node.create_publisher(String, '/semantic_navigation/task', 10)
        assert wait_for(lambda: publisher.get_subscription_count() > 0, 5)
        publisher.publish(String(data=json.dumps({
            'task_id': 'base-sync-smoke', 'map_id': 'custom_room_v1',
            'instruction': '去中央通道', 'execute': True,
        }, ensure_ascii=False)))
        terminal = {'SUCCEEDED', 'FAILED', 'REJECTED', 'CANCELED', 'BLOCKED'}
        assert wait_for(lambda: bool(states) and states[-1]['state'] in terminal, 120), 'Task timed out'
        result['task_terminal'] = states[-1]
        assert states[-1]['state'] == 'SUCCEEDED', str(states[-1])
        assert wait_for(lambda: last.get('guard', {}).get('stopped'), 5), 'Missing stopped acknowledgement'
        result['passed'] = True
        print('PASS synchronized GICP/MPPI/CAN, cameras, risk layer and semantic task with stopped acknowledgement')
    finally:
        result.update(received=seen, task_states=states, last=last)
        (OUT / 'result.json').write_text(json.dumps(result, indent=2, ensure_ascii=False))
        for process in processes:
            try:
                os.killpg(process.pid, signal.SIGINT)
            except ProcessLookupError:
                pass
        for process in processes:
            try:
                process.wait(timeout=15)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait()
            try:
                os.killpg(process.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
        for handle in handles:
            handle.close()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
