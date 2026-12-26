#!/usr/bin/python3
"""Actual room + production task stack; cloud proposal needs explicit exact-plan approval.

Each run saves persistent evidence/journals. No approval by default or task replay.
An operator may supply an explicitly approved ordered region sequence; only an
exact fresh proposal matching it is confirmed through the production interface.
"""
import argparse
import json
import os
import signal
import subprocess
import time
import uuid
import re
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile,DurabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger
from gazebo_msgs.msg import ModelStates
from tf2_ros import Buffer,TransformListener
from rclpy.time import Time


def seconds(stamp):return stamp.sec+stamp.nanosec/1e9


def approved_confirmation(proposal,request_id,sequence):
    """Bind explicit ordered-region authorization to the freshly issued plan ID."""
    if not sequence or proposal.get('request_id')!=request_id or proposal.get('state')!='AWAITING_CONFIRMATION':
        return None
    plan_id=proposal.get('plan_id')
    if not isinstance(plan_id,str) or not plan_id:
        return None
    steps=proposal.get('plan',{}).get('steps',[])
    if [(s.get('action'),s.get('region_id')) for s in steps]!=[('go_region',rid) for rid in sequence]:
        return None
    return dict(request_id=request_id,plan_id=plan_id,approve=True)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',required=True)
    parser.add_argument('--instruction')
    parser.add_argument('--approval-wait',type=float,default=55.)
    parser.add_argument('--approved-sequence',help='Operator-approved exact ordered region IDs, comma-separated; no approval if a step differs.')
    parser.add_argument('--prepare-only',action='store_true',help='Previews and geometry capture only; no cloud request.')
    options=parser.parse_args()
    authorized_sequence=options.approved_sequence.split(',') if options.approved_sequence else []
    if authorized_sequence and (not 2 <= len(authorized_sequence) <= 5 or len(set(authorized_sequence))!=len(authorized_sequence) or
        any(not re.fullmatch(r'[A-Za-z0-9_-]{1,100}',rid) for rid in authorized_sequence)):
        parser.error('approved sequence requires 2..5 distinct bounded region IDs')
    root=Path(__file__).resolve().parents[3];output=Path(options.output).resolve()
    if output.exists():parser.error('output exists; choose a fresh acceptance directory')
    output.mkdir(parents=True)
    rclpy.init();node=Node('live_mission_acceptance')
    qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
    states={key:[] for key in ('risk','alignment','guard','navigation','agent')}
    latest_scene=[None];world_room=[None];trajectory=[]
    def receive(msg,key):
        data=json.loads(msg.data);states[key].append(data)
        if key=='agent':
            print('AGENT '+data['state']+' '+data.get('reason',''),flush=True)
    for key,topic in [('risk','/semantic_risk/status'),('alignment','/semantic_sim/alignment_status'),('guard','/motion_guard/status'),('navigation','/semantic_navigation/status'),('agent','/task_agent/status')]:
        node.create_subscription(String,topic,lambda msg,k=key:receive(msg,k),qos)
    node.create_subscription(String,'/semantic_sim/ground_truth',lambda msg:latest_scene.__setitem__(0,json.loads(msg.data)),qos)
    def models(msg):
        for name,pose in zip(msg.name,msg.pose):
            if name=='room':
                q=pose.orientation
                import math
                world_room[0]=[pose.position.x,pose.position.y,pose.position.z,0.,0.,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))]
            elif name=='bngu_sentinel':
                trajectory.append(dict(wall=time.monotonic(),world=[pose.position.x,pose.position.y,pose.position.z]))
    node.create_subscription(ModelStates,'/gazebo/model_states',models,10)
    nav_task=node.create_publisher(String,'/semantic_navigation/task',10)
    request=node.create_publisher(String,'/task_agent/request',10)
    confirm=node.create_publisher(String,'/task_agent/confirm',10)
    cancel=node.create_publisher(String,'/task_agent/cancel',10)
    estop=node.create_client(Trigger,'/motion_guard/estop')
    tf=Buffer();listener=TransformListener(tf,node)
    request_id='acceptance-'+uuid.uuid4().hex[:12]
    children=[];logs=[];proposed=False;approved=False;previews=[]
    result=dict(scope='actual_gazebo_production_stack',request_id=request_id,
                cloud_called=False,confirmed=False,executed=False)
    env=dict(os.environ,GAZEBO_LOG_PATH=str(output/'gazebo'),GAZEBO_MASTER_URI='http://127.0.0.1:11360',GAZEBO_MODEL_DATABASE_URI='',
        GAZEBO_PLUGIN_PATH=str(root/'install/ros2_livox_simulation/lib')+':'+os.environ.get('GAZEBO_PLUGIN_PATH',''),
        LD_LIBRARY_PATH=str(root/'install/ros2_livox_simulation/lib')+':'+str(root/'install/livox_ros_driver2/lib')+':'+os.environ.get('LD_LIBRARY_PATH',''))
    commands=[('room',['ros2','launch','sim_bringup','sim_nav_3d_total.launch.py','gui:=false','use_rviz:=false']),
              ('stack',['ros2','launch','rm_task_agent','task_stack.launch.py','semantic_db_path:='+str(output/'scene.sqlite3'),
                        'task_db_path:='+str(output/'tasks.sqlite3'),'env_file:='+str(root/'.env')])]
    def wait(predicate,timeout):
        deadline=time.monotonic()+timeout
        while time.monotonic()<deadline:
            rclpy.spin_once(node,timeout_sec=.03)
            if predicate():return
            if any(c.poll() is not None for c in children):raise RuntimeError('acceptance child exited; inspect run logs')
        raise TimeoutError('acceptance phase timed out: '+json.dumps(
            {key:current(key) for key in ('alignment','risk','guard','agent')},ensure_ascii=False))
    def send(pub,data):pub.publish(String(data=json.dumps(data,ensure_ascii=False)))
    def current(key):return states[key][-1] if states[key] else {}
    def guard_ready():
        state=current('guard');return state.get('stopped') and state.get('unique_owner') and not state.get('allowed') and not state.get('latched')
    try:
        for name,command in commands:
            log=(output/(name+'.log')).open('w');logs.append(log)
            children.append(subprocess.Popen(command,env=env,stdout=log,stderr=subprocess.STDOUT,start_new_session=True))
        wait(lambda:current('risk').get('ready') and current('alignment').get('valid') and guard_ready() and current('agent').get('state')=='IDLE',120.)
        scene=json.loads(json.dumps(latest_scene[0]));scene['gazebo_room_pose']=world_room[0]
        (output/'frozen_scene.json').write_text(json.dumps(scene,ensure_ascii=False,indent=2)+'\n')
        print('SCENE '+str(output/'frozen_scene.json'),flush=True)
        for rid in ('east_workspace','west_storage','central_passage'):
            tid='preview-'+uuid.uuid4().hex[:8]
            send(nav_task,dict(task_id=tid,map_id='custom_room_v1',instruction='去'+rid,execute=False))
            wait(lambda:any(s.get('task_id')==tid and s['state'] in ('READY','FAILED','REJECTED') for s in states['navigation']),45.)
            terminal=next(s for s in reversed(states['navigation']) if s.get('task_id')==tid and s['state'] in ('READY','FAILED','REJECTED'))
            previews.append(dict(region_id=rid,**terminal));print('PREFLIGHT '+rid+' '+terminal['state'],flush=True)
        (output/'preflights.json').write_text(json.dumps(previews,ensure_ascii=False,indent=2)+'\n')
        result=dict(scope='actual_gazebo_production_stack',request_id=request_id,previews=previews,
                    cloud_called=False,confirmed=False,executed=False)
        if options.prepare_only:
            result.update(state='PREPARED',reason='no cloud call or execution requested');return
        ready=[p['region_id'] for p in previews if p['state']=='READY']
        if len(ready)<2:
            result.update(state='PREFLIGHT_BLOCKED',reason='fewer than two distinct regions have safe preview paths');return
        if authorized_sequence and any(rid not in ready for rid in authorized_sequence):
            result.update(state='PREFLIGHT_BLOCKED',reason='an explicitly approved region has no current safe preview');return
        targets=authorized_sequence or ready[:2]
        names={'east_workspace':'工作区','west_storage':'储物区','central_passage':'中央通道'}
        instruction=options.instruction or '先去'+names[targets[0]]+''.join('，再去'+names[rid] for rid in targets[1:])
        result['instruction']=instruction
        proposed=True;result['cloud_called']=True
        send(request,dict(request_id=request_id,map_id='custom_room_v1',instruction=instruction))
        wait(lambda:any(s.get('request_id')==request_id and s['state'] in ('AWAITING_CONFIRMATION','FAILED','CLARIFY','REJECTED') for s in states['agent']),45.)
        proposal=next(s for s in reversed(states['agent']) if s.get('request_id')==request_id)
        result['proposal']=proposal
        if proposal['state']!='AWAITING_CONFIRMATION':result['state']=proposal['state'];return
        if not options.instruction and [(s['action'],s['region_id']) for s in proposal['plan']['steps']]!=[('go_region',r) for r in targets]:
            result.update(state='INTENT_REJECTED',reason='cloud proposal differs from prepared region order');return
        approval=output/'approval.json'
        (output/'proposal.json').write_text(json.dumps(proposal,ensure_ascii=False,indent=2)+'\n')
        print('PROPOSAL '+json.dumps(dict(request_id=request_id,plan_id=proposal['plan_id'],steps=proposal['plan']['steps'],approval_file=str(approval)),ensure_ascii=False),flush=True)
        explicit=approved_confirmation(proposal,request_id,authorized_sequence)
        if explicit:
            approval.write_text(json.dumps(explicit,ensure_ascii=False)+'\n')
            result['authorization']=dict(mode='operator_approved_exact_sequence',sequence=authorized_sequence,plan_id=proposal['plan_id'])
        deadline=time.monotonic()+min(55.,options.approval_wait)
        while time.monotonic()<deadline:
            rclpy.spin_once(node,timeout_sec=.03)
            if approval.exists():
                data=json.loads(approval.read_text())
                if set(data)=={'request_id','plan_id','approve'} and data['request_id']==request_id and data['plan_id']==proposal['plan_id'] and data['approve'] is True:
                    send(confirm,data);approved=True;result['confirmed']=True;break
            if current('agent').get('request_id')==request_id and current('agent').get('state')!='AWAITING_CONFIRMATION':break
        if not approved:
            result.update(state='NOT_CONFIRMED',reason='no matching explicit approval received; no motion sent');return
        started=time.monotonic()
        wait(lambda:any(s.get('request_id')==request_id and s['state'] in ('SUCCEEDED','FAILED','CANCELED','BLOCKED') for s in states['agent']),420.)
        terminal=next(s for s in reversed(states['agent']) if s.get('request_id')==request_id)
        result.update(state=terminal['state'],terminal=terminal,elapsed_wall_s=time.monotonic()-started,
                      executed=any(s.get('request_id')==request_id and s['state']=='EXECUTING' for s in states['agent']))
        wait(lambda:current('guard').get('stopped'),5.)
        result['terminal_guard_before_cleanup']=dict(current('guard'))
    except Exception as exc:
        result.update(state='HARNESS_FAILED',reason=str(exc),request_id=request_id,confirmed=approved)
        print('ACCEPTANCE ERROR '+str(exc),flush=True)
    finally:
        if proposed and current('agent').get('request_id')==request_id and current('agent').get('state') not in ('SUCCEEDED','FAILED','CANCELED','CLARIFY','REJECTED'):
            send(cancel,dict(request_id=request_id))
            try:wait(lambda:current('agent').get('state') in ('CANCELED','FAILED','BLOCKED'),5.)
            except (TimeoutError,RuntimeError):pass
        # If execution occurred, latch stop in this isolated simulator before cleanup.
        if approved and estop.service_is_ready():
            f=estop.call_async(Trigger.Request())
            try:wait(lambda:f.done() and current('guard').get('latched') and current('guard').get('stopped'),5.)
            except (TimeoutError,RuntimeError):pass
        result.update(final_guard=current('guard'),final_alignment=current('alignment'))
        if trajectory:
            import math
            origin=trajectory[0]['world'][:2]
            result['motion_summary']=dict(samples=len(trajectory),
                max_world_displacement_m=max(math.dist(origin,p['world'][:2]) for p in trajectory),
                world_planar_distance_m=sum(math.dist(a['world'][:2],b['world'][:2])
                    for a,b in zip(trajectory,trajectory[1:])))
        (output/'result.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
        (output/'events.json').write_text(json.dumps(states,ensure_ascii=False,indent=2)+'\n')
        (output/'trajectory.json').write_text(json.dumps(trajectory,indent=2)+'\n')
        print('RESULT '+str(output/'result.json')+' '+result.get('state','UNKNOWN'),flush=True)
        for child in reversed(children):
            if child.poll() is None:os.killpg(child.pid,signal.SIGINT)
        for child in children:
            try:child.wait(timeout=8.)
            except subprocess.TimeoutExpired:os.killpg(child.pid,signal.SIGKILL);child.wait()
        for log in logs:log.close()
        node.destroy_node();rclpy.shutdown()
        if result.get('state') not in ('SUCCEEDED','PREPARED','NOT_CONFIRMED'):
            raise SystemExit(1)


if __name__=='__main__':main()
