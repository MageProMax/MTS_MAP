#!/usr/bin/python3
"""Isolated ROS integration test: real memory/coordinator, fake sensors/Nav2.

Run with ROS_DOMAIN_ID=79 and an in-memory database. Not a Gazebo motion test.
"""
import json
import time

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.task import Future
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import OccupancyGrid
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from std_msgs.msg import String
from tf2_ros import TransformBroadcaster

from rm_semantic_memory.node import MemoryNode
from rm_semantic_navigation.node import SemanticNavigation


class Fixture(Node):
    def __init__(self):
        super().__init__('semantic_navigation_fixture')
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.truth = self.create_publisher(String, '/semantic_sim/ground_truth', qos)
        self.grid = self.create_publisher(OccupancyGrid, '/global_costmap/costmap', qos)
        self.task_pub = self.create_publisher(String, '/semantic_navigation/task', 10)
        self.cancel_pub = self.create_publisher(String, '/semantic_navigation/cancel', 10)
        self.statuses = []
        self.create_subscription(String, '/semantic_navigation/status',
                                 lambda msg: self.statuses.append(json.loads(msg.data)), qos)
        self.tf = TransformBroadcaster(self)
        self.mode, self.x, self.y = 'success', 0., 0.
        self.emit_truth, self.risk, self.plan_calls, self.nav_calls = True, .1, 0, 0
        self.waiters = []
        group = ReentrantCallbackGroup()
        self.planner = ActionServer(self, ComputePathToPose, '/compute_path_to_pose',
                                    self.plan, callback_group=group,
                                    goal_callback=self.plan_request,
                                    cancel_callback=lambda _: CancelResponse.ACCEPT)
        self.navigator = ActionServer(self, NavigateToPose, '/navigate_to_pose',
                                      self.navigate, callback_group=group,
                                      cancel_callback=lambda _: CancelResponse.ACCEPT)
        self.create_timer(.05, self.update)

    def update(self):
        now = self.get_clock().now().to_msg()
        for deadline, future in list(self.waiters):
            if time.monotonic() >= deadline:
                future.set_result(True)
                self.waiters.remove((deadline, future))
        tf = TransformStamped()
        tf.header.frame_id, tf.child_frame_id, tf.header.stamp = 'map', 'base_link', now
        tf.transform.translation.x, tf.transform.translation.y = self.x, self.y
        tf.transform.rotation.w = 1.
        self.tf.sendTransform(tf)
        grid = OccupancyGrid()
        grid.header.frame_id, grid.header.stamp = 'map', now
        grid.info.resolution, grid.info.width, grid.info.height = .1, 100, 100
        grid.info.origin.position.x, grid.info.origin.position.y = -2., -2.
        grid.info.origin.orientation.w = 1.
        grid.data = [0]*10000
        self.grid.publish(grid)
        if self.emit_truth:
            scene = dict(map_id='custom_room_v1', frame_id='map', source='fixture',
                         stamp=dict(sec=now.sec, nanosec=now.nanosec), alignment={'valid': True},
                         regions=[dict(id='east_workspace', label='workspace', aliases=['工作区'],
                             polygon=[[1, 1], [5, 1], [5, 5], [1, 5]], risk=self.risk,
                             traversability='normal')], entities=[])
            self.truth.publish(String(data=json.dumps(scene)))

    async def pause(self, seconds):
        future = Future()
        self.waiters.append((time.monotonic()+seconds, future))
        await future

    def plan_request(self, _):
        self.plan_calls += 1
        return GoalResponse.REJECT if self.mode == 'reject_plan' else GoalResponse.ACCEPT

    async def plan(self, handle):
        result = ComputePathToPose.Result()
        if self.mode == 'no_path':
            handle.abort()
        else:
            result.path.header = handle.request.goal.header
            result.path.poses = [handle.request.goal]
            handle.succeed()
        return result

    async def navigate(self, handle):
        self.nav_calls += 1
        started = time.monotonic()
        while time.monotonic()-started < 20.:
            if handle.is_cancel_requested:
                handle.canceled()
                return NavigateToPose.Result()
            if self.mode == 'success' and time.monotonic()-started > .4:
                self.x = handle.request.pose.pose.position.x
                self.y = handle.request.pose.pose.position.y
                await self.pause(.2)
                handle.succeed()
                return NavigateToPose.Result()
            await self.pause(.05)
        handle.abort()
        return NavigateToPose.Result()

    def send(self, task_id, execute=False, instruction='去工作区'):
        self.task_pub.publish(String(data=json.dumps(dict(task_id=task_id, map_id='custom_room_v1',
                                                        instruction=instruction, execute=execute))))


def main():
    rclpy.init(args=['--ros-args', '-p', 'require_motion_guard:=false', '-p', 'require_risk_layer:=false', '-p', 'require_alignment_quality:=false', '-p', 'db_path:=":memory:"'])
    fixture, memory, navigation = Fixture(), MemoryNode(), SemanticNavigation()
    executor = SingleThreadedExecutor()
    for node in (fixture, memory, navigation):
        executor.add_node(node)

    def until(predicate, timeout=8.):
        deadline = time.monotonic()+timeout
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=.02)
            if predicate():
                return
        raise AssertionError('timeout; recent statuses: '+str(fixture.statuses[-6:]))

    def status(task_id, state):
        return any(s['task_id'] == task_id and s['state'] == state for s in fixture.statuses)

    try:
        until(lambda: memory.received > 4 and navigation.grid is not None and
              navigation.planner.server_is_ready() and navigation.navigator.server_is_ready())
        fixture.send('preview')
        until(lambda: status('preview', 'READY'))
        assert fixture.nav_calls == 0
        print('PASS preview plans but never navigates', flush=True)

        fixture.send('success', True)
        until(lambda: status('success', 'SUCCEEDED'))
        assert fixture.nav_calls == 1
        print('PASS execute reaches goal and checks map-frame arrival', flush=True)

        fixture.send('success', True)
        until(lambda: status('success', 'REJECTED'))
        fixture.send('unsupported', True, '去工作区并且避开人群')
        until(lambda: status('unsupported', 'REJECTED'))
        assert fixture.nav_calls == 1
        print('PASS duplicate IDs and unsupported avoidance do not execute', flush=True)

        fixture.mode = 'hold'
        fixture.send('cancel', True)
        until(lambda: fixture.nav_calls == 2)
        fixture.send('busy', True)
        until(lambda: status('busy', 'REJECTED'))
        fixture.cancel_pub.publish(String(data=json.dumps({'task_id': 'cancel'})))
        until(lambda: status('cancel', 'CANCELED'))
        assert navigation.task is None
        print('PASS busy rejection and owned-goal cancellation', flush=True)

        fixture.send('stale', True)
        until(lambda: fixture.nav_calls == 3)
        fixture.emit_truth = False
        until(lambda: status('stale', 'FAILED'))
        assert navigation.task is None
        print('PASS stale evidence cancels active navigation', flush=True)

        fixture.emit_truth = True
        received = memory.received
        until(lambda: memory.received > received+3)
        fixture.send('risk_change', True)
        until(lambda: fixture.nav_calls == 4)
        fixture.risk = .9
        until(lambda: status('risk_change', 'FAILED'))
        print('PASS target risk change cancels active navigation', flush=True)

        fixture.risk = .1
        received = memory.received
        until(lambda: memory.received > received+3)
        fixture.mode = 'no_path'
        previous = fixture.plan_calls
        fixture.send('no_path')
        until(lambda: status('no_path', 'FAILED'))
        assert fixture.plan_calls-previous == 12 and fixture.nav_calls == 4
        print('PASS bounded 12-candidate planner failure; no motion', flush=True)

        fixture.mode = 'reject_plan'
        previous = fixture.plan_calls
        fixture.send('rejected_plans')
        until(lambda: status('rejected_plans', 'FAILED'))
        assert fixture.plan_calls-previous == 12 and navigation.task is None
        print('PASS repeated planner rejection terminates without a stuck task lock', flush=True)

        fixture.mode = 'hold'
        fixture.send('session_change', True)
        until(lambda: fixture.nav_calls == 5)
        memory.store.new_session()
        until(lambda: status('session_change', 'FAILED'))
        assert navigation.task is None
        print('PASS semantic session reset cancels active navigation', flush=True)

        fixture.mode = 'hold'
        navigation.task_timeout = 1.5
        fixture.send('timeout', True)
        until(lambda: status('timeout', 'FAILED'))
        assert navigation.task is None and fixture.nav_calls == 6
        print('PASS wall-clock task timeout cancels active navigation', flush=True)
        print('ALL ROS FIXTURE CHECKS PASSED', flush=True)
    finally:
        executor.shutdown()
        for node in (navigation, memory, fixture):
            node.destroy_node()
        memory.store.close()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
