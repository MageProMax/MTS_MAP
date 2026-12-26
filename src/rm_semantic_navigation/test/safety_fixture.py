#!/usr/bin/python3
"""Production guard/risk/quality defaults with protocol doubles; no physical motion."""
import importlib.util
import json
import math
import time
from pathlib import Path
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import QoSProfile,DurabilityPolicy
from std_msgs.msg import String,Bool
from rm_semantic_memory.node import MemoryNode
from rm_semantic_navigation.node import SemanticNavigation
from rm_semantic_navigation.risk_node import SemanticRisk
from rm_task_agent.node import TaskAgent

spec=importlib.util.spec_from_file_location('fixture',Path(__file__).with_name('ros_fixture.py'))
module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)


class ScenePublisher:
    def __init__(self,pub):self.pub=pub;self.spread=.1
    def publish(self,msg):
        scene=json.loads(msg.data)
        scene['alignment']['quality']=dict(sample_count=10,max_translation_deviation_m=self.spread,max_yaw_deviation_rad=.01)
        scene['entities']=[dict(id='box',label='box',aliases=['箱子'],risk=.7,radius=.5,visible=True,dynamic=False,pose={'position':[6.,3.,0.]})]
        self.pub.publish(String(data=json.dumps(scene)))


class GridPublisher:
    def __init__(self,global_pub,map_pub):self.global_pub=global_pub;self.map_pub=map_pub
    def publish(self,msg):self.global_pub.publish(msg);self.map_pub.publish(msg)


class ObjectModel:
    def plan(self,payload):
        row=next(row for row in payload['evidence'] if row['region_id']=='box')
        return dict(status='plan',message='test double object approach',steps=[dict(action='go_object',region_id='box',evidence_id=row['evidence_id'])])


def main():
    rclpy.init(args=['--ros-args','-p','db_path:=":memory:"','-p','task_db_path:=":memory:"'])
    fixture=module.Fixture();memory=MemoryNode();navigation=SemanticNavigation();risk=SemanticRisk();agent=TaskAgent(backend=ObjectModel())
    fixture.truth=ScenePublisher(fixture.truth)
    qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
    map_pub=fixture.create_publisher(__import__('nav_msgs.msg',fromlist=['OccupancyGrid']).OccupancyGrid,'/map',qos)
    fixture.grid=GridPublisher(fixture.grid,map_pub)
    guard_pub=fixture.create_publisher(String,'/motion_guard/status',qos)
    guard={'stopped':True,'latched':False,'manual_mode':False,'unique_owner':True}
    emit_guard=[True]
    fixture.create_timer(.05,lambda:guard_pub.publish(String(data=json.dumps(guard))) if emit_guard[0] else None)
    leases=[]
    fixture.create_subscription(Bool,'/semantic_navigation/motion_lease',lambda msg:leases.append(msg.data),10)
    states=[]
    fixture.create_subscription(String,'/task_agent/status',lambda msg:states.append(json.loads(msg.data)),qos)
    request=fixture.create_publisher(String,'/task_agent/request',10)
    confirm=fixture.create_publisher(String,'/task_agent/confirm',10)
    executor=SingleThreadedExecutor()
    nodes=(fixture,memory,navigation,risk,agent)
    for n in nodes:executor.add_node(n)
    def wait(predicate,timeout=10.):
        end=time.monotonic()+timeout
        while time.monotonic()<end:
            executor.spin_once(timeout_sec=.02)
            if predicate():return
        raise AssertionError('timeout: '+str(fixture.statuses[-5:]))
    def status(tid,state):return any(row['task_id']==tid and row['state']==state for row in fixture.statuses)
    def send(tid,execute=False):fixture.task_pub.publish(String(data=json.dumps(dict(task_id=tid,map_id='custom_room_v1',instruction='去箱子',target_kind='entity',execute=execute))))
    try:
        wait(lambda:memory.received>5 and navigation.risk_status.get('ready') and navigation.guard and navigation.planner.server_is_ready())
        send('object-preview');wait(lambda:status('object-preview','READY'))
        ready=next(s for s in fixture.statuses if s['task_id']=='object-preview' and s['state']=='READY')
        assert math.hypot(ready['goal']['x']-6,ready['goal']['y']-3)>1.2
        assert fixture.nav_calls==0
        print('PASS static object stand-off preview with production safety defaults',flush=True)
        guard['stopped']=False
        request.publish(String(data=json.dumps(dict(request_id='object-mission',map_id='custom_room_v1',instruction='去箱子'))))
        wait(lambda:agent.job and agent.job['state']=='AWAITING_CONFIRMATION')
        confirm.publish(String(data=json.dumps(dict(request_id='object-mission',plan_id=agent.job['plan_id'],approve=True))))
        wait(lambda:navigation.task and navigation.task['state']=='STOPPING')
        wait(lambda:not leases[-1])
        assert agent.job['state']!='SUCCEEDED'
        fixture.send('locked',True);wait(lambda:status('locked','REJECTED'))
        guard['stopped']=True
        wait(lambda:any(s.get('request_id')=='object-mission' and s['state']=='SUCCEEDED' for s in states))
        print('PASS confirmed go_object dispatch; STOPPING retains ownership until stopped acknowledgement',flush=True)
        guard['stopped']=False;send('stop-cancel-race',True)
        wait(lambda:navigation.task and navigation.task['state']=='STOPPING')
        fixture.cancel_pub.publish(String(data=json.dumps({'task_id':'stop-cancel-race'})))
        wait(lambda:navigation.task and navigation.task.get('stop'))
        guard['stopped']=True
        wait(lambda:status('stop-cancel-race','FAILED'))
        assert not status('stop-cancel-race','SUCCEEDED')
        print('PASS cancellation during physical stop wait cannot release the saved success result',flush=True)
        fixture.mode='hold';send('guard-loss',True)
        wait(lambda:navigation.task and navigation.task['state']=='NAVIGATING')
        emit_guard[0]=False
        wait(lambda:navigation.task and navigation.task.get('completion'))
        wait(lambda:navigation.task['state']=='BLOCKED')
        assert not leases[-1]
        emit_guard[0]=True;guard['stopped']=True
        wait(lambda:status('guard-loss','FAILED'))
        print('PASS guard stream loss revokes lease; missing stop acknowledgement blocks until fresh stopped status',flush=True)
        send('risk-loss',True);wait(lambda:navigation.task and navigation.task['state']=='NAVIGATING')
        fixture.emit_truth=False
        wait(lambda:status('risk-loss','FAILED'))
        assert not leases[-1]
        fixture.emit_truth=True;fixture.truth.spread=.31
        wait(lambda:memory.store.last_stamp.get('custom_room_v1',0)>0 and not navigation.risk_status.get('ready'))
        send('bad-quality',True);wait(lambda:status('bad-quality','FAILED'))
        assert not leases[-1]
        print('PASS risk stream loss and poor alignment prevent continued execution',flush=True)
    finally:
        for n in reversed(nodes):n.destroy_node()
        rclpy.shutdown()


if __name__=='__main__':main()
