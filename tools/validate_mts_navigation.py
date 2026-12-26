#!/usr/bin/python3
"""MTS + real Gazebo/Nav2 + task agent, using a fixed validation backend.

--prepare-only does not approve or execute tasks. Otherwise this moves only
the isolated simulated robot through the exact three-step test sequence.
It never loads credentials or calls a cloud model.
"""
import argparse
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time
import uuid

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from rclpy.time import Time
from gazebo_msgs.msg import ModelStates
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import Path as RosPath
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener

from rm_task_agent.node import TaskAgent
from rm_mts_map.bundle import build
from rm_mts_map.nav_profile import navigation_profile
import yaml
from mts_validation_support import start_launch, stop_launches


ROOT = Path(__file__).resolve().parents[1]
SEQUENCE = [('go_region', 'east_workspace'), ('go_region', 'west_storage'),
            ('return_start', 'central_passage')]


class FixedValidationBackend:
    """Explicit test double: validates execution, never claims model quality."""
    def plan(self, payload):
        evidence = {row['region_id']: row for row in payload['evidence']}
        if payload['start_region_id'] != 'central_passage':
            raise ValueError('validation requires the captured start inside central_passage')
        return dict(status='plan', message='Fixed execution-validation plan; no cloud model.',
                    steps=[dict(action=action, region_id=rid, evidence_id=evidence[rid]['evidence_id'])
                           for action, rid in SEQUENCE])


def confirmation_for(proposal, request_id):
    if (proposal.get('request_id') != request_id or proposal.get('state') != 'AWAITING_CONFIRMATION'
            or not proposal.get('plan_id')):
        raise ValueError('no current matching plan awaiting confirmation')
    actual = [(step.get('action'), step.get('region_id'))
              for step in proposal.get('plan', {}).get('steps', [])]
    if actual != SEQUENCE:
        raise ValueError('validation plan does not match the exact authorized sequence')
    return dict(request_id=request_id, plan_id=proposal['plan_id'], approve=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', required=True)
    parser.add_argument('--repetitions', type=int, default=1)
    parser.add_argument('--gazebo-port', type=int, default=11482)
    parser.add_argument('--prepare-only', action='store_true')
    parser.add_argument('--visualize', action='store_true', help='open Gazebo and RViz during validation')
    options = parser.parse_args()
    if options.visualize and not (os.environ.get('DISPLAY') or os.environ.get('WAYLAND_DISPLAY')):
        parser.error('--visualize requires a desktop DISPLAY or WAYLAND_DISPLAY')
    if not os.environ.get('ROS_DOMAIN_ID'):
        parser.error('set an isolated ROS_DOMAIN_ID')
    if not 1 <= options.repetitions <= 10 or not 1024 <= options.gazebo_port <= 65000:
        parser.error('repetitions must be 1..10 and port 1024..65000')
    output = Path(options.output).resolve()
    if output.exists():
        parser.error('output exists; preserve previous runs and choose a fresh directory')
    output.mkdir(parents=True)
    model,_=build(ROOT/'src/rm_bnrobot_nav/maps/room.yaml',
        ROOT/'src/rm_bnrobot_nav/maps/pcd/simmap_normal.pcd',ROOT/'src/rm_mts_map/config/custom_room.yaml')
    profile,budget=navigation_profile(yaml.safe_load((ROOT/'src/rm_bringup/real_bringup/config/real_nav2_params_3d.yaml').read_text()),model)
    (output/'nav2_params.yaml').write_text(yaml.safe_dump(profile,sort_keys=False))
    (output/'clearance_budget.json').write_text(json.dumps(budget,indent=2)+'\n')
    rclpy.init(args=['--ros-args', '-p', 'use_sim_time:=true', '-p',
                     'task_db_path:='+str(output/'tasks.sqlite3')])
    observer = Node('mts_navigation_acceptance')
    agent = TaskAgent(backend=FixedValidationBackend())
    start_diagnostics = []
    original_capture_start = agent.capture_start
    def capture_start(rows, session):
        start = original_capture_start(rows, session)
        diagnostic = dict(captured=start, now=agent.now(), regions=list(rows))
        try:
            transform = agent.tf.lookup_transform('map','base_link',Time())
            diagnostic.update(tf_stamp=transform.header.stamp.sec+transform.header.stamp.nanosec/1e9,
                position=[transform.transform.translation.x,transform.transform.translation.y])
        except Exception as exc:
            diagnostic['tf_error']=str(exc)
        start_diagnostics.append(diagnostic)
        print('START CAPTURE',json.dumps(diagnostic),flush=True)
        return start
    agent.capture_start = capture_start
    executor = SingleThreadedExecutor()
    executor.add_node(observer); executor.add_node(agent)
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    latest, events, trajectory, paths, missions = {}, {}, [], [], []
    def receive(key, msg):
        data = json.loads(msg.data)
        latest[key] = data
        events.setdefault(key, []).append(data)
        if key in ('agent', 'navigation'):
            print(key.upper(), data.get('state'), data.get('reason', ''), flush=True)
    for key, topic in [('mts', '/mts_map/status'), ('risk', '/semantic_risk/status'),
                       ('guard', '/motion_guard/status'), ('agent', '/task_agent/status'),
                       ('navigation', '/semantic_navigation/status'),
                       ('registration', '/localizer/registration_status')]:
        observer.create_subscription(String, topic, lambda m, key=key: receive(key, m), qos if key != 'registration' else 10)
    def models(msg):
        if 'bngu_sentinel' in msg.name:
            pose = msg.pose[msg.name.index('bngu_sentinel')]
            trajectory.append(dict(wall=time.monotonic(), sim=observer.get_clock().now().nanoseconds/1e9,
                                   world=[pose.position.x, pose.position.y, pose.position.z]))
    observer.create_subscription(ModelStates, '/gazebo/model_states', models, 10)
    observer.create_subscription(RosPath, '/semantic_navigation/preview_path',
        lambda m: paths.append(dict(stamp=observer.get_clock().now().nanoseconds/1e9,
            frame=m.header.frame_id, points=[[p.pose.position.x,p.pose.position.y] for p in m.poses])), qos)
    request = observer.create_publisher(String, '/task_agent/request', 10)
    confirm = observer.create_publisher(String, '/task_agent/confirm', 10)
    cancel = observer.create_publisher(String, '/task_agent/cancel', 10)
    preview = observer.create_publisher(String, '/semantic_navigation/task', 10)
    estop = observer.create_client(Trigger, '/motion_guard/estop')
    tf = Buffer(); listener = TransformListener(tf, observer)
    report = dict(passed=False, scope='real_gazebo_mts_fixed_plan_execution',
        backend='deterministic_validation_fixture', cloud_model_called=False,
        visualization=dict(gazebo=options.visualize,rviz=options.visualize),
        prepare_only=options.prepare_only, exact_sequence=SEQUENCE, missions=missions,
        start_diagnostics=start_diagnostics)
    children, logs, active = [], [], None
    env = dict(os.environ, GAZEBO_MASTER_URI=f'http://127.0.0.1:{options.gazebo_port}',
        GAZEBO_MODEL_DATABASE_URI='', GAZEBO_LOG_PATH=str(output/'gazebo'),
        GAZEBO_PLUGIN_PATH=str(ROOT/'install/ros2_livox_simulation/lib')+':'+os.environ.get('GAZEBO_PLUGIN_PATH',''),
        LD_LIBRARY_PATH=str(ROOT/'install/ros2_livox_simulation/lib')+':'+str(ROOT/'install/livox_ros_driver2/lib')+':'+os.environ.get('LD_LIBRARY_PATH',''))
    commands = [
        ('base', ['ros2','launch','sim_bringup','sim_nav_3d_total.launch.py',
                  'gui:='+str(options.visualize).lower(),'use_rviz:='+str(options.visualize).lower(),
                  'use_nav_plan:=false','navigation_mode:=prior',
                  'enable_motion_guard:=true','enable_semantic_ground_truth:=false']),
        ('mts', ['ros2','launch','rm_mts_map','map.launch.py','state_path:='+str(output/'closures.json')]),
        ('memory', ['ros2','launch','rm_semantic_memory','memory.launch.py',
                    'scene_topic:=/mts_map/scene','db_path:='+str(output/'scene.sqlite3')]),
        ('navigation', ['ros2','launch','rm_semantic_navigation','navigation.launch.py',
                        'scene_topic:=/mts_map/scene','require_mts_map:=true',
                        'path_diagnostics_dir:='+str(output/'rejected_paths')]),
    ]
    commands[0][1].append('param_file:='+str(output/'nav2_params.yaml'))
    def wait(predicate, seconds, phase):
        deadline = time.monotonic()+seconds
        last_update = time.monotonic()
        while time.monotonic()<deadline:
            executor.spin_once(timeout_sec=.03)
            if predicate(): return
            if any(p.poll() is not None for p in children):
                raise RuntimeError('child exited in '+phase+'; inspect run logs')
            if time.monotonic()-last_update>20.:
                print('WAIT',phase,json.dumps({k:latest.get(k) for k in ('mts','risk','guard','navigation')},ensure_ascii=False),flush=True)
                last_update=time.monotonic()
        raise TimeoutError(phase+' timed out; '+json.dumps({k:latest.get(k) for k in ('mts','risk','guard','navigation')},ensure_ascii=False))
    def send(publisher, data): publisher.publish(String(data=json.dumps(data, ensure_ascii=False)))
    def pose():
        transform = tf.lookup_transform('map','base_link',Time())
        p, q = transform.transform.translation, transform.transform.rotation
        return dict(x=p.x,y=p.y,yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z)))
    def stopped():
        guard=latest.get('guard',{})
        return guard.get('stopped') and guard.get('unique_owner') and not guard.get('latched')
    def active_state(rid):
        return next((e for e in reversed(events.get('agent',[])) if e.get('request_id')==rid),{})
    try:
        for name, command in commands:
            log=(output/(name+'.log')).open('w');logs.append(log)
            children.append(start_launch(command, env=env, stdout=log, stderr=subprocess.STDOUT))
        wait(lambda:latest.get('mts',{}).get('ready') and latest.get('risk',{}).get('ready') and
             stopped() and trajectory and agent.task_pub.get_subscription_count(),180.,'stack readiness')
        assert observer.count_publishers('/semantic_sim/ground_truth')==0
        assert observer.count_publishers('/map')==1
        assert observer.count_publishers('/mts_map/scene')==1
        for name in ('planner_server','controller_server','bt_navigator'):
            client=observer.create_client(GetState,'/'+name+'/get_state')
            wait(client.service_is_ready,15.,name+' service')
            future=client.call_async(GetState.Request());wait(future.done,5.,name+' lifecycle')
            assert future.result().current_state.label=='active',name
        wait(lambda: tf.can_transform('map','base_link',Time()),15.,'map transform')
        report['initial_map_pose']=pose()
        report['initial_mts']=latest['mts']
        report['initial_guard']=latest['guard']
        preflights=[]
        for rid in ('east_workspace','west_storage','central_passage'):
            tid='mts-preflight-'+uuid.uuid4().hex[:10]
            send(preview,dict(task_id=tid,map_id='custom_room_v1',instruction='去'+rid,execute=False))
            terminal=lambda:next((s for s in reversed(events.get('navigation',[])) if s.get('task_id')==tid and
                s['state'] in ('READY','FAILED','REJECTED','BLOCKED')),None)
            wait(terminal,60.,'preflight '+rid)
            preflights.append(terminal());report['preflights']=preflights
            if terminal()['state']!='READY':raise AssertionError('preflight failed: '+json.dumps(terminal(),ensure_ascii=False))
        assert stopped()
        if options.prepare_only:
            report.update(passed=True,state='PREPARED')
        for index in range(0 if options.prepare_only else options.repetitions):
            active='mts-mission-'+uuid.uuid4().hex[:12]
            mission=dict(request_id=active,index=index+1,start=pose(),trajectory_start=len(trajectory),
                         state='REQUESTING',confirmed=False)
            missions.append(mission)
            send(request,dict(request_id=active,map_id='custom_room_v1',
                instruction='先去工作区，再去储物区，最后返回起点'))
            wait(lambda:active_state(active).get('state') in ('AWAITING_CONFIRMATION','FAILED','CLARIFY','REJECTED'),40.,'fixed plan')
            proposal=active_state(active);mission['proposal']=proposal
            send(confirm,confirmation_for(proposal,active));mission['confirmed']=True
            started=time.monotonic()
            wait(lambda:active_state(active).get('state') in ('SUCCEEDED','FAILED','CANCELED','BLOCKED'),600.,'three-step mission')
            terminal=active_state(active)
            mission.update(state=terminal['state'],terminal=terminal,elapsed_wall_s=time.monotonic()-started,end=pose())
            wait(stopped,8.,'physical stop acknowledgement')
            mission['guard']=latest['guard']
            mission['return_error_estimate_m']=math.hypot(mission['end']['x']-mission['start']['x'],mission['end']['y']-mission['start']['y'])
            if mission['state']!='SUCCEEDED':raise AssertionError('mission failed: '+terminal.get('reason',''))
            assert len(terminal.get('completed',[]))==3
            assert mission['return_error_estimate_m']<=.4
            segment=trajectory[mission['trajectory_start']:]
            if segment:
                mission['world_distance_m']=sum(math.dist(a['world'][:2],b['world'][:2]) for a,b in zip(segment,segment[1:]))
                mission['world_return_displacement_m']=math.dist(segment[0]['world'][:2],segment[-1]['world'][:2])
                mission['trajectory_end']=len(trajectory)
            active=None
            print('MISSION PASSED',index+1,flush=True)
        if not options.prepare_only:report.update(passed=True,state='SUCCEEDED')
    except Exception as exc:
        report.update(state='FAILED',error=str(exc))
        print('VALIDATION FAILED',str(exc),flush=True)
    finally:
        if active and agent.job:
            send(cancel,dict(request_id=active))
            try:wait(lambda:agent.job is None,8.,'cancel on cleanup')
            except (RuntimeError,TimeoutError):pass
        if estop.service_is_ready():
            previous_guard=latest.get('guard')
            future=estop.call_async(Trigger.Request())
            try:wait(lambda:future.done() and latest.get('guard') is not previous_guard and
                     latest.get('guard',{}).get('latched') and latest.get('guard',{}).get('stopped'),5.,'cleanup stop')
            except (RuntimeError,TimeoutError):pass
        report.update(final_guard=latest.get('guard'),last_statuses=latest,
            requested_missions=options.repetitions,successful_missions=sum(m.get('state')=='SUCCEEDED' for m in missions))
        for filename,data in [('result.json',report),('events.json',events),('trajectory.json',trajectory),('paths.json',paths)]:
            (output/filename).write_text(json.dumps(data,ensure_ascii=False,indent=2)+'\n')
        report['execution_passed']=report['passed']
        report['shutdown']=stop_launches([(name,child,output/(name+'.log'))
            for (name,_),child in zip(commands,children)])
        if not report['shutdown']['clean']:
            report.update(passed=False,state='FAILED',shutdown_error='launch processes did not exit cleanly')
        for log in logs:log.close()
        (output/'result.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
        executor.remove_node(agent);executor.remove_node(observer)
        agent.worker.shutdown(wait=True);agent.journal.db.close()
        agent.destroy_node();observer.destroy_node();executor.shutdown();rclpy.try_shutdown()
    if not report['passed']:raise SystemExit(1)


if __name__=='__main__':main()
