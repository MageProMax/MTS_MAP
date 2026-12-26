#!/usr/bin/python3
"""Real memory/task-agent/executor over ROS; injected model and fake Nav2/sensors.

Never calls DeepSeek or claims a cloud-model/physical-navigation success.
"""
import importlib.util
import json
import time
from pathlib import Path
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import QoSProfile, DurabilityPolicy
from std_msgs.msg import String
from rm_task_agent.node import TaskAgent
from rm_semantic_memory.node import MemoryNode
from rm_semantic_navigation.node import SemanticNavigation

fixture_path = Path(__file__).resolve().parents[2]/'rm_semantic_navigation/test/ros_fixture.py'
spec = importlib.util.spec_from_file_location('navigation_fixture', fixture_path)
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


class CatalogPublisher:
    def __init__(self, publisher): self.publisher = publisher
    def publish(self, msg):
        scene = json.loads(msg.data)
        scene['regions'].append(dict(id='west_storage', label='storage', aliases=['储物区'], risk=.2,
            traversability='normal', polygon=[[5,1],[8,1],[8,5],[5,5]]))
        self.publisher.publish(String(data=json.dumps(scene)))


class ModelDouble:
    def __init__(self):
        self.mode, self.calls, self.last_payload = 'valid', 0, None
    def plan(self, payload):
        self.calls += 1
        self.last_payload = payload
        rows = {r['region_id']:r for r in payload['evidence']}
        steps = [dict(action='go_region', region_id='east_workspace', evidence_id=rows['east_workspace']['evidence_id']),
                 dict(action='go_region', region_id='west_storage', evidence_id=rows['west_storage']['evidence_id']),
                 dict(action='return_start', region_id='east_workspace', evidence_id=rows['east_workspace']['evidence_id'])]
        completed = len(payload['execution_history'].get('completed', []))
        steps = steps[completed:]
        if self.mode == 'invalid': steps[0]['x'] = 999.
        if self.mode == 'clarify': return dict(status='clarify', message='请明确目标', steps=[])
        return dict(status='plan', message='测试模型：按区域顺序执行并返回起点', steps=steps)


def main():
    rclpy.init(args=['--ros-args', '-p', 'require_motion_guard:=false', '-p', 'require_risk_layer:=false', '-p', 'require_alignment_quality:=false', '-p', 'db_path:=":memory:"', '-p', 'task_db_path:=":memory:"'])
    fixture, memory, navigator = module.Fixture(), MemoryNode(), SemanticNavigation()
    fixture.truth = CatalogPublisher(fixture.truth)
    fixture.x, fixture.y = 2., 2.
    backend = ModelDouble()
    agent = TaskAgent(backend=backend)
    executor = SingleThreadedExecutor()
    for node in (fixture, memory, navigator, agent): executor.add_node(node)
    statuses, answers = [], []
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    fixture.create_subscription(String, '/task_agent/status', lambda m:statuses.append(json.loads(m.data)), qos)
    fixture.create_subscription(String, '/task_agent/history/answer', lambda m:answers.append(json.loads(m.data)), 10)
    pubs = {name:fixture.create_publisher(String, '/task_agent/'+name, 10)
            for name in ('request','confirm','cancel','replan','history/query')}

    def send(channel, data): pubs[channel].publish(String(data=json.dumps(data, ensure_ascii=False)))
    def has(rid, state): return any(s.get('request_id')==rid and s['state']==state for s in statuses)
    def wait(predicate, seconds=12.):
        deadline = time.monotonic()+seconds
        while time.monotonic()<deadline:
            executor.spin_once(timeout_sec=.02)
            if predicate(): return
        raise AssertionError('timeout: '+str(statuses[-4:]))
    def propose(rid):
        send('request', dict(request_id=rid, map_id='custom_room_v1', instruction='先去工作区，再去储物区，最后返回起点'))
        wait(lambda:has(rid,'AWAITING_CONFIRMATION'))
    def confirm(rid):
        send('confirm', dict(request_id=rid, plan_id=agent.job['plan_id'], approve=True))

    try:
        wait(lambda: memory.received>5 and navigator.grid is not None and navigator.planner.server_is_ready())
        propose('multi')
        assert fixture.nav_calls==0
        send('confirm', dict(request_id='multi', plan_id='wrong', approve=True))
        wait(lambda:any(s['state']=='REJECTED' for s in statuses))
        assert fixture.nav_calls==0
        confirm('multi')
        wait(lambda:has('multi','SUCCEEDED'))
        assert fixture.nav_calls==3
        assert abs(fixture.x-2.)<1e-6 and abs(fixture.y-2.)<1e-6
        send('history/query', dict(query_id='progress', task_id='multi'))
        wait(lambda:len(answers)>0)
        assert len(answers[-1]['completed'])==3 and answers[-1]['citations']
        print('PASS no motion before matching confirmation; 3 steps incl exact captured start; persistent result citations', flush=True)

        send('request', dict(request_id='multi', map_id='custom_room_v1', instruction='去工作区'))
        wait(lambda:has('multi','REJECTED'))
        assert fixture.nav_calls==3
        backend.mode='invalid'
        send('request', dict(request_id='invalid', map_id='custom_room_v1', instruction='去工作区'))
        wait(lambda:has('invalid','FAILED'))
        assert fixture.nav_calls==3
        print('PASS persistent replay and model-invented coordinates rejected', flush=True)

        backend.mode='valid'
        propose('session')
        memory.store.new_session()
        wait(lambda:'custom_room_v1' in memory.store.last_stamp)
        confirm('session')
        wait(lambda:has('session','FAILED'))
        assert fixture.nav_calls==3
        print('PASS evidence session changed after proposal prevents execution', flush=True)

        fixture.mode='hold'
        propose('cancel')
        confirm('cancel')
        wait(lambda:fixture.nav_calls==4)
        send('cancel', dict(request_id='cancel'))
        wait(lambda:has('cancel','CANCELED'))
        assert agent.job is None and navigator.task is None
        print('PASS whole-plan cancellation forwards only the owned active child', flush=True)

        fixture.mode='success'
        propose('partial')
        confirm('partial')
        wait(lambda:agent.job is not None and agent.job['step_index']==1)
        fixture.mode='no_path'
        wait(lambda:has('partial','FAILED'))
        assert len(agent.journal.get('partial')['completed'])==1
        fixture.mode='success'
        send('replan', dict(request_id='retry', failed_request_id='partial'))
        wait(lambda:has('retry','AWAITING_CONFIRMATION'))
        assert len(backend.last_payload['execution_history']['completed'])==1
        assert len(agent.job['plan']['steps'])==2
        confirm('retry')
        wait(lambda:has('retry','SUCCEEDED'))
        calls=backend.calls
        send('replan', dict(request_id='retry-again', failed_request_id='partial'))
        wait(lambda:has('retry-again','REJECTED'))
        assert backend.calls==calls
        print('PASS completed steps feed replan RAG; recovery needs new confirmation; original failure can replan only once', flush=True)

        propose('expired')
        agent.job['deadline']=time.monotonic()-.1
        wait(lambda:has('expired','FAILED'))
        backend.mode='clarify'
        send('request', dict(request_id='clarify', map_id='custom_room_v1', instruction='去那里'))
        wait(lambda:has('clarify','CLARIFY'))
        print('PASS confirmation expiry and model clarification do not execute', flush=True)
        print('ALL TASK AGENT ROS FIXTURE CHECKS PASSED; DeepSeek provider and physical dynamics NOT tested', flush=True)
    finally:
        executor.shutdown()
        agent.worker.shutdown(wait=True, cancel_futures=True)
        for node in (agent,navigator,memory,fixture):node.destroy_node()
        agent.journal.db.close(); memory.store.close(); rclpy.shutdown()


if __name__=='__main__': main()
