#!/usr/bin/python3
"""Fault injection over real ROS memory/agent; NO cloud, Gazebo or motion.

The executor is a manual protocol double. Deadlines are advanced locally to
exercise timeout branches without sleeping for production timeout durations.
Run in an unused ROS_DOMAIN_ID after sourcing the workspace.
"""
import importlib.util
import json
import tempfile
import threading
import time
from pathlib import Path

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from rm_semantic_memory.node import MemoryNode
from rm_task_agent.node import TaskAgent

spec = importlib.util.spec_from_file_location('agent_fixture', Path(__file__).with_name('ros_fixture.py'))
fixture_module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(fixture_module)


class ControlledModel(fixture_module.ModelDouble):
    def __init__(self):
        super().__init__()
        self.entered, self.release = threading.Event(), threading.Event()
        self.hold = False

    def plan(self, payload):
        if self.hold:
            self.entered.set()
            if not self.release.wait(15.):
                raise RuntimeError('test model release deadline exceeded')
        if self.mode == 'error':
            raise ValueError('injected provider outage')
        return super().plan(payload)


def main():
    with tempfile.TemporaryDirectory(prefix='task-agent-fault-') as folder:
        rclpy.init(args=['--ros-args', '-p', 'require_motion_guard:=false', '-p', 'require_risk_layer:=false', '-p', 'require_alignment_quality:=false', '-p', 'db_path:=":memory:"',
                        '-p', 'task_db_path:='+folder+'/tasks.sqlite3'])
        fixture, memory = fixture_module.module.Fixture(), MemoryNode()
        fixture.truth = fixture_module.CatalogPublisher(fixture.truth)
        fixture.x, fixture.y = 2., 2.
        backend = ControlledModel()
        agent = TaskAgent(backend=backend)
        executor = SingleThreadedExecutor()
        for node in (fixture, memory, agent):
            executor.add_node(node)
        statuses, tasks, cancels = [], [], []
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        fixture.create_subscription(String, '/task_agent/status',
                                    lambda m: statuses.append(json.loads(m.data)), qos)
        fixture.create_subscription(String, '/semantic_navigation/task',
                                    lambda m: tasks.append(json.loads(m.data)), 10)
        fixture.create_subscription(String, '/semantic_navigation/cancel',
                                    lambda m: cancels.append(json.loads(m.data)), 10)
        nav_status = fixture.create_publisher(String, '/semantic_navigation/status', qos)
        pubs = {name: fixture.create_publisher(String, '/task_agent/'+name, 10)
                for name in ('request', 'confirm', 'cancel', 'acknowledge_stop')}

        def send(channel, data):
            pubs[channel].publish(String(data=json.dumps(data)))

        def has(rid, state):
            return any(s.get('request_id') == rid and s['state'] == state for s in statuses)

        def wait(predicate, seconds=8.):
            deadline = time.monotonic()+seconds
            while time.monotonic() < deadline:
                executor.spin_once(timeout_sec=.02)
                if predicate():
                    return
            raise AssertionError('timeout: '+str(statuses[-4:]))

        def request(rid):
            send('request', dict(request_id=rid, map_id='custom_room_v1',
                                 instruction='先去工作区，再去储物区，最后返回起点'))

        def settle(seconds=.2):
            deadline = time.monotonic()+seconds
            while time.monotonic() < deadline:
                executor.spin_once(timeout_sec=.02)

        def dispatch(rid):
            count = len(tasks)
            request(rid)
            wait(lambda: has(rid, 'AWAITING_CONFIRMATION'))
            send('confirm', dict(request_id=rid, plan_id=agent.job['plan_id'], approve=True))
            wait(lambda: len(tasks) == count+1)
            return tasks[-1]['task_id']

        def result(child, state):
            nav_status.publish(String(data=json.dumps(dict(task_id=child, state=state, reason='test injection'))))

        try:
            wait(lambda: memory.received > 5 and agent.capture_start(
                {'work': {'kind': 'region', 'fact': {'polygon': [[1,1],[5,1],[5,5],[1,5]]}}}, 'test') is not None)

            backend.hold = True
            request('model-cancel')
            wait(lambda: backend.entered.is_set() and has('model-cancel', 'MODELING'))
            send('cancel', dict(request_id='model-cancel'))
            wait(lambda: has('model-cancel', 'CANCELED'))
            request('while-http-pending')
            wait(lambda: has('while-http-pending', 'REJECTED'))
            backend.release.set()
            wait(lambda: agent.future is None)
            assert agent.job is None and not tasks
            assert not has('model-cancel', 'AWAITING_CONFIRMATION')
            backend.hold = False
            print('PASS cancel during pending model call; concurrent request rejected; late response discarded', flush=True)

            backend.mode = 'error'
            request('provider-error')
            wait(lambda: has('provider-error', 'FAILED'))
            assert agent.job is None and not tasks
            backend.mode = 'valid'
            print('PASS provider failure is terminal without dispatch', flush=True)

            child = dispatch('missing-ack')
            agent.job['child_deadline'] = time.monotonic()-.1
            wait(lambda: has('missing-ack', 'CANCELING') and len(cancels) == 1)
            assert cancels[-1]['task_id'] == child and len(tasks) == 1
            result(child, 'NAVIGATING')
            wait(lambda: len(cancels) == 2)
            assert cancels[-1]['task_id'] == child
            agent.job['deadline'] = time.monotonic()-.1
            wait(lambda: has('missing-ack', 'BLOCKED'))
            request('blocked-request')
            wait(lambda: has('blocked-request', 'REJECTED'))
            result('someone-elses-child', 'CANCELED')
            settle()
            assert agent.job['child'] == child and agent.job['state'] == 'BLOCKED'
            result(child, 'NAVIGATING')
            settle()
            assert agent.job['child'] == child and len(tasks) == 1 and len(cancels) == 2
            result(child, 'CANCELED')
            wait(lambda: has('missing-ack', 'FAILED'))
            assert agent.job is None and len(tasks) == 1
            print('PASS missing ACK never resends; late ACK recancels owned child; unconfirmed stop locks new tasks', flush=True)

            child = dispatch('cancel-success-race')
            count = len(tasks)
            send('cancel', dict(request_id='cancel-success-race'))
            wait(lambda: has('cancel-success-race', 'CANCELING'))
            result(child, 'SUCCEEDED')
            wait(lambda: has('cancel-success-race', 'CANCELED'))
            saved = agent.journal.get('cancel-success-race')
            assert len(saved['completed']) == 1 and len(tasks) == count
            print('PASS late success after cancel records actual step but does not dispatch the next step', flush=True)

            child = dispatch('crash-owned-task')
            count = len(tasks)
            executor.remove_node(agent)
            agent.worker.shutdown(wait=True, cancel_futures=True)
            agent.destroy_node()
            agent.journal.db.close()
            agent = TaskAgent(backend=backend)
            executor.add_node(agent)
            assert agent.restart_lock
            assert agent.journal.get('crash-owned-task')['state'] == 'INTERRUPTED'
            request('restart-blocked')
            wait(lambda: has('restart-blocked', 'REJECTED'))
            assert len(tasks) == count
            # The manual executor double never started a physical goal. Only in
            # this test is it safe to supply the operator's stop acknowledgement.
            send('acknowledge_stop', dict(operator_confirmed_nav2_stopped=True))
            wait(lambda: not agent.restart_lock)
            request('crash-owned-task')
            wait(lambda: has('crash-owned-task', 'REJECTED'))
            backend.mode = 'clarify'
            request('after-restart')
            wait(lambda: has('after-restart', 'CLARIFY'))
            assert len(tasks) == count
            print('PASS node restart keeps stop lock and persistent dedup; explicit acknowledgement never replays old motion', flush=True)
            assert fixture.nav_calls == 0
            print('ALL FAULT CHECKS PASSED; manual executor/model doubles, NO cloud or Gazebo validation', flush=True)
        finally:
            backend.release.set()
            executor.shutdown()
            agent.worker.shutdown(wait=True, cancel_futures=True)
            for node in (agent, memory, fixture):
                node.destroy_node()
            agent.journal.db.close()
            memory.store.close()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
