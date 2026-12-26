#!/usr/bin/python3
"""Real ROS memory/risk/agent fault propagation; no cloud or motion.

Run in unused ROS_DOMAIN_ID=83. A fresh invalid alignment must immediately
block still-unexpired facts, and the agent must fail before calling a model.
"""
import json
import os
import time
import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import QoSProfile, DurabilityPolicy
from std_msgs.msg import String
from nav_msgs.msg import OccupancyGrid
from rm_semantic_memory.node import MemoryNode
from rm_semantic_navigation.risk_node import SemanticRisk
from rm_task_agent.node import TaskAgent


class NoModel:
    calls = 0
    def plan(self, payload):
        self.calls += 1
        raise AssertionError('faulted evidence must not reach a model')


def main():
    if os.environ.get('ROS_DOMAIN_ID') != '83':
        raise SystemExit('requires isolated ROS_DOMAIN_ID=83')
    rclpy.init(args=['--ros-args', '-p', 'db_path:=":memory:"', '-p', 'task_db_path:=":memory:"'])
    fixture = Node('alignment_fault_fixture')
    memory, risk, backend = MemoryNode(), SemanticRisk(), NoModel()
    agent = TaskAgent(backend=backend)
    executor = SingleThreadedExecutor()
    for node in (fixture, memory, risk, agent): executor.add_node(node)
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    truth = fixture.create_publisher(String, '/semantic_sim/ground_truth', qos)
    maps = fixture.create_publisher(OccupancyGrid, '/map', qos)
    request = fixture.create_publisher(String, '/task_agent/request', 10)
    statuses = []; risk_states = []
    fixture.create_subscription(String, '/task_agent/status', lambda m:statuses.append(json.loads(m.data)), qos)
    fixture.create_subscription(String, '/semantic_risk/status', lambda m:risk_states.append(json.loads(m.data)), qos)
    valid = True
    def emit():
        stamp = fixture.get_clock().now().to_msg()
        alignment = dict(valid=True, quality=dict(sample_count=20, max_translation_deviation_m=.01, max_yaw_deviation_rad=.01))
        if not valid:
            alignment = dict(valid=False, latched_fault=True, position_residual_m=.573,
                             reason='live alignment residual exceeds limits; restart required')
        scene = dict(map_id='custom_room_v1', frame_id='map', alignment=alignment,
                     stamp=dict(sec=stamp.sec, nanosec=stamp.nanosec),
                     regions=[dict(id='east_workspace', aliases=['工作区'], risk=.1,
                                   polygon=[[0,0],[2,0],[2,2],[0,2]])] if valid else [], entities=[])
        truth.publish(String(data=json.dumps(scene)))
        grid = OccupancyGrid(); grid.header.frame_id='map'; grid.header.stamp=stamp
        grid.info.width=grid.info.height=40; grid.info.resolution=.05
        grid.info.origin.orientation.w=1.; grid.data=[0]*1600; maps.publish(grid)
    timer = fixture.create_timer(.1, emit)
    def wait(predicate):
        deadline = time.monotonic()+8.
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=.01)
            if predicate(): return
        raise AssertionError('fixture timeout')
    try:
        wait(lambda:memory.received >= 3 and risk_states and risk_states[-1]['ready'])
        valid = False
        wait(lambda:memory.store.alignment_blocks and risk_states and not risk_states[-1]['ready'])
        retrieval = memory.store.query(dict(map_id='custom_room_v1'), memory.now())
        assert retrieval['status'] == 'invalid_alignment' and not retrieval['results']
        assert 'live alignment residual exceeds limits' in risk_states[-1]['reason']
        request.publish(String(data=json.dumps(dict(request_id='fault-before-model', map_id='custom_room_v1', instruction='去工作区'))))
        wait(lambda:any(s.get('request_id')=='fault-before-model' and s['state']=='FAILED' for s in statuses))
        terminal = next(s for s in reversed(statuses) if s.get('request_id')=='fault-before-model' and s['state']=='FAILED')
        assert 'fault latched' in terminal['reason'] and '0.573 m' in terminal['reason']
        assert backend.calls == 0
        print('PASS invalid alignment immediately blocks unexpired evidence and risk; agent reports latched fault without model call', flush=True)
        valid = True
        wait(lambda:not memory.store.alignment_blocks and risk_states[-1]['ready'])
        assert memory.store.query(dict(map_id='custom_room_v1'), memory.now())['status']=='ok'
        print('PASS fresh aligned scene restores current queries', flush=True)
    finally:
        executor.shutdown()
        for node in (agent, risk, memory, fixture): node.destroy_node()
        memory.store.close(); rclpy.shutdown()


if __name__ == '__main__': main()
