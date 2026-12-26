#!/usr/bin/python3
"""Isolated real Gazebo RGB-D/MTS/gateway test; no truth feeds perception.

Run with an unused ROS_DOMAIN_ID through tools/run_system_ros.sh.
--case south runs two arbitrary navigation goals, other cases capture the
actual camera and semantic stream at selected observation poses.
"""
import argparse
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time

import cv2
import rclpy
from rclpy.action import ActionClient
from rclpy.action import get_action_server_names_and_types_by_node
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from nav2_msgs.action import NavigateToPose
from rm_interfaces.srv import ConfigurePatrol
from rm_interfaces.msg import Goal,NavigationStatus
from std_srvs.srv import Trigger
from sensor_msgs.msg import Image
from gazebo_msgs.msg import ModelStates
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener
from rclpy.time import Time
from rm_visual_perception.core import decode_image


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--case',choices=['south','factory','person','carton','fire'],default='south')
    parser.add_argument('--capture-only',action='store_true')
    parser.add_argument('--client',action='store_true',help='exercise the desktop client configure/start services')
    parser.add_argument('--seconds',type=float,default=180.)
    parser.add_argument('--output',type=Path,help='separate artifact directory for a new map revision')
    args=parser.parse_args()
    assert os.environ.get('ROS_DOMAIN_ID'), 'use an isolated ROS_DOMAIN_ID'
    root=Path(__file__).resolve().parents[2]
    out=args.output or root/'artifacts/mts_online'/args.case;out.mkdir(parents=True,exist_ok=True)
    poses={'south':(-.8,-17.4,math.pi/2),'factory':(-.8,-17.4,0.),'person':(.8,-17.4,math.pi/2),
           'carton':(-1.16,-17.,math.pi/2),'fire':(0.,1.,math.pi/2)}
    x,y,yaw=poses[args.case]
    env=dict(os.environ,GAZEBO_MASTER_URI='http://127.0.0.1:11502',GAZEBO_IP='127.0.0.1',
             GAZEBO_MODEL_DATABASE_URI='',ROS_LOG_DIR=str(out/'ros'))
    rclpy.init();node=rclpy.create_node('map_fire_online_e2e',parameter_overrides=[rclpy.parameter.Parameter('use_sim_time',value=True)])
    latest={};events=[];observations=[];queries=[];last_image=[None];counts={};positions=[]
    registration=[];truth=[None];pose_errors=[]
    # Evaluation only: Gazebo truth never enters perception, MTS or localization.
    def model_states(msg):
        if 'bngu_sentinel' in msg.name:
            p=msg.pose[msg.name.index('bngu_sentinel')].position
            truth[0]=[p.x,p.y]
    node.create_subscription(ModelStates,'/scene_state/model_states',model_states,qos_profile_sensor_data)
    node.create_subscription(String,'/localizer/registration_status',
        lambda m:registration.append(json.loads(m.data)),10)
    qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
    def status(key,msg):
        data=json.loads(msg.data);latest[key]=data;counts[key]=counts.get(key,0)+1
        if key=='vision' and data.get('status')=='ok':
            observations.append(data)
        if key=='gateway':
            compact={k:data.get(k) for k in ('state','reason','goal','replans')}
            if not events or events[-1]!=compact:
                events.append(compact);print(json.dumps(compact),flush=True)
    topics={'mts':'/mts_map/status','vision':'/semantic_vision/observations',
            'vision_status':'/semantic_vision/status','risk':'/semantic_risk/status',
            'guard':'/motion_guard/status','gateway':'/mts_navigation/status'}
    for key,topic in topics.items():
        node.create_subscription(String,topic,lambda m,k=key:status(k,m),qos)
    node.create_subscription(String,'/mts_map/query',lambda m:queries.append(json.loads(m.data)),10)
    node.create_subscription(NavigationStatus,'/navigation/client/status',lambda m:latest.update(client=m),10)
    node.create_subscription(Image,'/camera/color/image_raw',lambda m:last_image.__setitem__(0,m),qos_profile_sensor_data)
    buffer=Buffer();listener=TransformListener(buffer,node)
    client=ActionClient(node,NavigateToPose,'/mts/navigate_to_pose')
    launch_log=(out/'launch.log').open('w')
    process=subprocess.Popen(['ros2','launch',str(root/'src/rm_bnrobot_nav/maps/map_fire/navigation_mts.launch.py'),
        'gui:=false','use_rviz:=false','use_ui:=false','initial_pose_x:='+str(x),
        'initial_pose_y:='+str(y),'initial_pose_yaw:='+str(yaw)],env=env,
        stdout=launch_log,stderr=subprocess.STDOUT,start_new_session=True)
    report={'passed':False,'case':args.case};started=time.monotonic();last_saved=0.;saved=0
    def spin(duration=.1):
        nonlocal last_saved,saved
        end=time.monotonic()+duration
        while time.monotonic()<end:
            rclpy.spin_once(node,timeout_sec=.03)
            assert process.poll() is None,'launch exited'
        if time.monotonic()-last_saved>3. and last_image[0]:
            cv2.imwrite(str(out/f'camera_{saved:03d}.jpg'),decode_image(last_image[0]));saved+=1;last_saved=time.monotonic()
        try:
            p=buffer.lookup_transform('map','base_link',Time()).transform.translation
            positions.append([node.get_clock().now().nanoseconds*1e-9,p.x,p.y])
            if truth[0] is not None:
                pose_errors.append(math.hypot(p.x-truth[0][0],p.y-truth[0][1]))
        except Exception:pass
    def await_future(future,timeout):
        end=time.monotonic()+timeout
        while not future.done() and time.monotonic()<end:spin()
        assert future.done(),'future timed out'
        return future.result()
    try:
        while time.monotonic()-started<80:
            spin()
            if time.monotonic()-started>28 and latest.get('mts',{}).get('ready') and latest.get('risk',{}).get('ready'):
                break
        else:raise AssertionError('not ready: '+str(latest))
        assert node.count_publishers('/semantic_navigation/motion_lease')==1,'duplicate lease owners'
        assert latest['mts']['online_semantics_enabled']
        assert client.wait_for_server(timeout_sec=5)
        servers={name:get_action_server_names_and_types_by_node(node,name,namespace)
                 for name,namespace in node.get_node_names_and_namespaces()}
        report['action_servers']=servers
        print('ACTION_SERVERS '+json.dumps({k:v for k,v in servers.items() if v}),flush=True)
        if args.capture_only:
            end=time.monotonic()+args.seconds
            while time.monotonic()<end:spin()
        else:
            goals=([(0.,1.),(0.,8.8),(-12.5,-4.1)] if args.case=='factory' else
                   [(1.,-11.0),(-.8,-16.5)] if args.case=='south' else [(0.,8.8)])
            results=[]
            if args.client:
                configure=node.create_client(ConfigurePatrol,'/navigation/client/configure')
                start=node.create_client(Trigger,'/navigation/client/start')
                assert configure.wait_for_service(timeout_sec=5) and start.wait_for_service(timeout_sec=5)
                request=ConfigurePatrol.Request();request.mode='test';request.frame_id='map';request.loop=False
                request.point_names=['inspection_'+str(i) for i in range(len(goals))]
                request.points=[Goal(goal_frame_id='map',goal_x=gx,goal_y=gy,goal_z=0.) for gx,gy in goals]
                assert await_future(configure.call_async(request),5).success
                assert await_future(start.call_async(Trigger.Request()),5).success
                end=time.monotonic()+args.seconds
                while time.monotonic()<end:
                    spin();state=latest.get('client')
                    if state and state.state in ('failed','rejected'):raise AssertionError('client navigation failed')
                    if state and state.state=='complete' and state.point_index>=len(goals):break
                else:raise AssertionError('client route timed out')
                results=[4]*len(goals)
                report['client_route_completed']=True
            else:
                for gx,gy in goals:
                    goal=NavigateToPose.Goal();goal.pose.header.frame_id='map';goal.pose.header.stamp=node.get_clock().now().to_msg()
                    goal.pose.pose.position.x=gx;goal.pose.pose.position.y=gy;goal.pose.pose.orientation.w=1.
                    handle=await_future(client.send_goal_async(goal),8);assert handle.accepted
                    result=await_future(handle.get_result_async(),args.seconds)
                    results.append(result.status);assert result.status==4,'navigation did not succeed: '+str(latest)
                    spin(1.)
            assert any(q['operation']=='route' for q in queries)
            assert any(q['operation']=='validate_path' for q in queries)
            report['action_results']=results
        report.update(passed=True,elapsed_s=time.monotonic()-started,
            detected_labels=sorted({e['label'] for s in observations for e in s['entities']}))
        print(json.dumps(report),flush=True)
    finally:
        if 'client' in latest:
            msg=latest['client'];latest['client']={k:getattr(msg,k) for k in ('state','mode','point_index','point_count','point_name','message')}
        report.update(latest=latest,events=events,counts=counts,positions=positions,
                      registration_samples=len(registration),
                      registration_accepted=sum(r.get('accepted',False) for r in registration),
                      max_pose_error_m=max(pose_errors) if pose_errors else None,
                      final_pose_error_m=pose_errors[-1] if pose_errors else None,
                      query_counts={op:sum(q['operation']==op for q in queries) for op in ('route','validate_path')})
        (out/'result.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
        (out/'observations.json').write_text(json.dumps(observations,ensure_ascii=False,indent=2)+'\n')
        (out/'queries.json').write_text(json.dumps(queries,ensure_ascii=False,indent=2)+'\n')
        if process.poll() is None:os.killpg(process.pid,signal.SIGINT)
        try:process.wait(timeout=12)
        except subprocess.TimeoutExpired:os.killpg(process.pid,signal.SIGKILL);process.wait()
        launch_log.close();node.destroy_node();rclpy.try_shutdown()


if __name__=='__main__':main()
