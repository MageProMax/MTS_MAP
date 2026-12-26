#!/usr/bin/python3
"""Opt-in physical-simulation smoke client. Requires running Gazebo/Nav2/memory.

Without --execute it only previews. With --execute it MOVES the simulated robot.
"""
import argparse
import json
import time
import uuid

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from std_msgs.msg import String


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--execute', action='store_true')
    parser.add_argument('--instruction', default='去工作区')
    args = parser.parse_args()
    rclpy.init()
    node = Node('semantic_navigation_smoke_client')
    statuses, memory = [], {}
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    def status(msg):
        data = json.loads(msg.data)
        statuses.append(data)
        print(json.dumps(data, ensure_ascii=False), flush=True)
    node.create_subscription(String, '/semantic_navigation/status', status, qos)
    node.create_subscription(String, '/semantic_memory/status',
                             lambda msg: memory.update(json.loads(msg.data)), qos)
    pub = node.create_publisher(String, '/semantic_navigation/task', 10)
    cancel = node.create_publisher(String, '/semantic_navigation/cancel', 10)
    active = None

    def wait(predicate, seconds):
        deadline = time.monotonic()+seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.1)
            if predicate():
                return
        raise TimeoutError('smoke test deadline exceeded')

    def task(execute):
        nonlocal active
        active = 'smoke-'+uuid.uuid4().hex[:12]
        pub.publish(String(data=json.dumps(dict(task_id=active, map_id='custom_room_v1',
            instruction=args.instruction, execute=execute))))
        terminal = {'READY', 'SUCCEEDED', 'FAILED', 'REJECTED', 'CANCELED', 'BLOCKED'}
        wait(lambda: any(s['task_id'] == active and s['state'] in terminal for s in statuses), 200.)
        result = next(s for s in reversed(statuses) if s['task_id'] == active and s['state'] in terminal)
        if result['state'] != ('SUCCEEDED' if execute else 'READY'):
            raise AssertionError(result)
        active = None
        return result

    try:
        wait(lambda: pub.get_subscription_count() > 0 and memory.get('accepted_messages', 0) > 3, 60.)
        task(False)
        print('GAZEBO PREVIEW PASSED', flush=True)
        if args.execute:
            task(True)
            print('GAZEBO NAVIGATION PASSED', flush=True)
    finally:
        if active:
            cancel.publish(String(data=json.dumps({'task_id': active})))
            for _ in range(30):
                rclpy.spin_once(node, timeout_sec=.1)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
