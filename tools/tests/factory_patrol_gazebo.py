#!/usr/bin/python3
"""Production Qt -> factory agent -> MTS gateway -> Nav2 in the original world.

No oracle detections, fake action servers or cloud calls. Model poses are used
only to evaluate localization. Run in an unused domain with offscreen Qt.
"""
import argparse
import copy
import importlib.util
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time
import numpy as np
import yaml
from PIL import Image as PILImage
from scipy.ndimage import distance_transform_edt
from PyQt5 import QtWidgets as W
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from nav2_msgs.action import NavigateToPose
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile,DurabilityPolicy,qos_profile_sensor_data
from gazebo_msgs.msg import ModelStates
from std_msgs.msg import String
from sensor_msgs.msg import PointCloud2
from rclpy.time import Time
from factory_coverage_verdict import coverage_verdict

ROOT=Path(__file__).resolve().parents[2]


def main():
    assert os.environ.get('ROS_DOMAIN_ID') not in ('',None,'0')
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,default=ROOT/'artifacts/factory_perception/live_patrol')
    parser.add_argument('--start',choices=['default','junction'],default='default')
    parser.add_argument('--case',choices=['patrol','wall','long','coverage','recovery','sweep'],default='patrol')
    parser.add_argument('--regions',default='receiving_inspection')
    parser.add_argument('--timeout',type=float,default=1200.)
    parser.add_argument('--gazebo-port',type=int,default=11515)
    parser.add_argument('--max-observations',type=int,default=64)
    parser.add_argument('--require-complete',action='store_true',
        help='fail coverage acceptance unless every requested region meets its coverage threshold')
    args=parser.parse_args();out=args.output.resolve();out.mkdir(parents=True,exist_ok=True)
    assert not (out/'patrol.sqlite3').exists(),'use a new artifact directory for each acceptance run'
    regions=(args.regions.split(',') if args.case=='coverage'
             else ['north_main_aisle','west_transfer_aisle','central_junction'])
    rclpy.init();app=W.QApplication([])
    spec=importlib.util.spec_from_file_location('factory_live_ui',ROOT/'src/rm_bnrobot_function/src/nav_client_ui.py')
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    node=Node('factory_live_acceptance',parameter_overrides=[Parameter('use_sim_time',value=True)])
    ui=module.NavigationConsole(node);ui.show();latest={};transitions=[];reports=[];queries=[];vision=[];truth=[None];errors=[]
    registration=[];pose_samples=[];tracking=[False];readiness=[]
    raw_cloud=[None];truth_pose=[None];snapshots=[];snapshot_wall=[0.]
    if args.case=='sweep':node.create_subscription(PointCloud2,'/fastlio2/body_cloud',lambda m:raw_cloud.__setitem__(0,m),qos_profile_sensor_data)
    fault=[False];gateway_history=[];guard_history=[]
    # Evaluation only: compare simulator truth to the independent static-map
    # geometry, never feed truth into navigation or localization.
    prior=np.flipud(np.asarray(PILImage.open(ROOT/'src/rm_bnrobot_nav/maps/map_fire/map.pgm')))
    clearance=distance_transform_edt(prior>=89)*.05
    clearance_samples=[];overlay_samples=[]
    qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
    def state(msg):
        value=json.loads(msg.data);latest['factory']=value
        compact={k:value.get(k) for k in ('state','active_region','remaining','completed','current_goal','reason')}
        if not transitions or transitions[-1]!=compact:transitions.append(compact);print(json.dumps(compact,ensure_ascii=False),flush=True)
    node.create_subscription(String,'/factory_patrol/status',state,qos)
    node.create_subscription(String,'/factory_patrol/events',lambda m:reports.append(json.loads(m.data)),qos)
    def gateway_status(msg):
        value=json.loads(msg.data);latest['gateway']=value
    def gateway_event(msg):
        value=json.loads(msg.data)
        if not gateway_history or gateway_history[-1].get('state')!=value.get('state'):
            gateway_history.append(value)
    node.create_subscription(String,'/mts_navigation/status',gateway_status,qos)
    node.create_subscription(String,'/mts_navigation/events',gateway_event,100)
    node.create_subscription(String,'/motion_guard/status',lambda m:guard_history.append(dict(json.loads(m.data),wall=time.monotonic())),qos)
    def risk_status(msg):
        value=json.loads(msg.data);latest['risk']=value
        if tracking[0]:readiness.append(dict(source='risk',ready=value.get('ready'),reason=value.get('reason'),wall=time.monotonic()))
    def mts_status(msg):
        value=json.loads(msg.data)
        if tracking[0]:readiness.append(dict(source='mts',ready=value.get('ready'),reason=value.get('reason'),wall=time.monotonic(),rejected_visual_frames=value.get('rejected_visual_frames',0)))
    node.create_subscription(String,'/semantic_risk/status',risk_status,qos)
    node.create_subscription(String,'/mts_map/status',mts_status,qos)
    node.create_subscription(String,'/mts_map/query',lambda m:queries.append(json.loads(m.data)),10)
    def record_vision(msg):
        frame=json.loads(msg.data)
        vision.append({k:v for k,v in frame.items() if k not in ('survey_depth','clearance_evidence')})
    node.create_subscription(String,'/semantic_vision/observations',record_vision,qos)
    def record_registration(msg):
        value=json.loads(msg.data);value['received_sim_s']=node.get_clock().now().nanoseconds*1e-9
        value['received_wall_s']=time.monotonic();registration.append(value)
    node.create_subscription(String,'/localizer/registration_status',record_registration,10)
    def truth_state(msg):
        if 'bngu_sentinel' in msg.name:
            pose=msg.pose[msg.name.index('bngu_sentinel')];p=pose.position;q=pose.orientation
            truth[0]=[p.x,p.y];truth_pose[0]=[p.x,p.y,p.z,q.x,q.y,q.z,q.w]
    node.create_subscription(ModelStates,'/scene_state/model_states',truth_state,qos_profile_sensor_data)
    env=dict(os.environ,GAZEBO_MASTER_URI=f'http://127.0.0.1:{args.gazebo_port}',GAZEBO_IP='127.0.0.1',GAZEBO_MODEL_DATABASE_URI='',ROS_LOG_DIR=str(out/'ros'))
    log=(out/'launch.log').open('w')
    command=['ros2','launch',str(ROOT/'src/rm_bnrobot_nav/maps/map_fire/navigation_mts.launch.py'),
        'gui:=false','use_rviz:=false','use_ui:=false','enable_llm_agent:=false',
        'state_path:='+str(out/'closures.json'),'patrol_db:='+str(out/'patrol.sqlite3'),
        'agent_db:='+str(out/'agent.sqlite3'),'semantic_db:='+str(out/'memory.sqlite3'),
        'coverage_max_observations:='+str(args.max_observations)]
    if args.start=='junction':command+=['initial_pose_x:=0.','initial_pose_y:=1.','initial_pose_yaw:=0.']
    if args.case=='recovery':
        config=yaml.safe_load((ROOT/'src/rm_bnrobot_nav/maps/map_fire/nav2_params_no_mts.yaml').read_text())
        config['/localizer/localizer_node']['ros__parameters']['cloud_topic']='/acceptance/localizer_cloud'
        params=out/'recovery_params.yaml';params.write_text(yaml.safe_dump(config))
        command+=['param_file:='+str(params)]
        relay=node.create_publisher(PointCloud2,'/acceptance/localizer_cloud',10)
        def forward_cloud(msg):
            if fault[0]:
                # Fault only the localizer's copy of actual LiDAR input.
                # FAST-LIO keeps the full real scan; no false poses or
                # fabricated registration acceptance are injected.
                msg=copy.deepcopy(msg);msg.height=1;msg.width=1;msg.row_step=msg.point_step
                msg.data=msg.data[:msg.point_step]
            relay.publish(msg)
        node.create_subscription(PointCloud2,'/fastlio2/body_cloud',forward_cloud,10)
    process=subprocess.Popen(command,env=env,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
    started=time.monotonic();last_progress=0.;report=dict(passed=False,start=args.start,
        scope='original full factory, trained camera detector, actual Qt/agent/MTS/Nav2, no cloud model invocation')
    def pump(seconds=.1):
        nonlocal last_progress
        end=time.monotonic()+seconds
        while time.monotonic()<end:
            app.processEvents();rclpy.spin_once(node,timeout_sec=.005);time.sleep(.002)
            assert process.poll() is None,'launch exited'
        if truth[0] and ui.map_view.robot is not None:
            p=ui.map_view.robot.pos();errors.append(math.dist([p.x(),-p.y()],truth[0]))
        if truth[0] and tracking[0]:
            ix=int((truth[0][0]+20.)/.05);iy=int((truth[0][1]+20.)/.05)
            if 0<=iy<clearance.shape[0] and 0<=ix<clearance.shape[1]:
                clearance_samples.append(float(clearance[iy,ix]))
            if ui.camera_view.detections:
                overlay_samples.append(dict(stamp=ui.camera_view.stamp,
                    labels=[d.get('label') for d in ui.camera_view.detections]))
                if not (out/'camera_detection.png').exists():ui.camera_view.grab().save(str(out/'camera_detection.png'))
            try:
                transform=ui.buffer.lookup_transform('map','base_link',Time())
                stamp=transform.header.stamp.sec+transform.header.stamp.nanosec*1e-9
                now=node.get_clock().now().nanoseconds*1e-9
                if 0<=now-stamp<.2:
                    p=transform.transform.translation
                    pose_samples.append(dict(stamp=stamp,evaluation_clock=now,estimated=[p.x,p.y],
                        truth=truth[0][:],error_m=math.dist([p.x,p.y],truth[0])))
                    if args.case=='sweep' and raw_cloud[0] is not None and time.monotonic()-snapshot_wall[0]>.5:
                        cloud=raw_cloud[0];fields={f.name:f for f in cloud.fields};endian='>' if cloud.is_bigendian else '<'
                        dtype=np.dtype(dict(names=['x','y','z'],formats=[endian+'f4']*3,offsets=[fields[k].offset for k in ('x','y','z')],itemsize=cloud.point_step))
                        points=np.ndarray((cloud.height,cloud.width),dtype=dtype,buffer=bytes(cloud.data),strides=(cloud.row_step,cloud.point_step))
                        xyz=np.stack([points[k] for k in ('x','y','z')],axis=-1).reshape(-1,3)
                        r=transform.transform.rotation;name=f'scan_{len(snapshots):04}.npz'
                        np.savez_compressed(out/name,xyz=xyz,estimated=[p.x,p.y,p.z,r.x,r.y,r.z,r.w],truth=truth_pose[0])
                        snapshots.append(dict(file=name,cloud_stamp=cloud.header.stamp.sec+cloud.header.stamp.nanosec*1e-9,
                            transform_stamp=stamp,error_m=pose_samples[-1]['error_m']))
                        snapshot_wall[0]=time.monotonic()
            except Exception:pass
        if time.monotonic()-last_progress>2.:
            progress=dict(elapsed_s=time.monotonic()-started,latest=latest,
                registration_samples=len(registration),registration_accepted=sum(r.get('accepted',False) for r in registration),
                last_registration=registration[-1] if registration else None,last_pose=pose_samples[-1] if pose_samples else None,
                min_static_clearance_m=min(clearance_samples) if clearance_samples else None,overlay_samples=len(overlay_samples))
            tmp=out/'progress.tmp';tmp.write_text(json.dumps(progress,ensure_ascii=False));tmp.replace(out/'progress.json')
            last_progress=time.monotonic()
    def until(predicate,seconds):
        deadline=time.monotonic()+seconds
        while not predicate() and time.monotonic()<deadline:pump()
        assert predicate(),str(latest)+'\n'+ui.log.toPlainText()
    try:
        until(lambda:ui.last_status and ui.map_view.has_map and ui.semantic_scene and
            latest.get('risk',{}).get('ready') and ui.factory.configure.service_is_ready(),180)
        until(lambda:sum(r.get('accepted',False) for r in registration)>=2,15)
        tracking[0]=True
        pump(2)
        if args.case=='coverage':
            ui.mode.setCurrentIndex(ui.mode.findData('factory_patrol'))
            ui.factory.set_regions(regions);ui.changed()
            until(lambda:ui.start.isEnabled(),10);ui.start.click()
            until(lambda:latest.get('factory',{}).get('state') in ('SENDING','EXECUTING','INSPECTING'),60)
            until(lambda:latest.get('factory',{}).get('state') in ('SUCCEEDED','PARTIAL','FAILED','BLOCKED'),args.timeout)
            pump(1);final=latest['factory'];ui.grab().save(str(out/'coverage_finished.png'))
            assert final['state'] in ('SUCCEEDED','PARTIAL'),final.get('reason')
            for rid in regions:
                survey=final['coverage'][rid]
                assert survey['total_samples']>0 and survey['covered_samples']>0,survey
                assert survey['visits']>1,'whole-region test did not execute multiple views'
                assert (rid in final['completed'])==survey['complete']
                if not survey['complete']:assert any(e['region_id']==rid and e['reason'] for e in final['failed'])
            assert any(q.get('operation')=='validate_path' for q in queries)
            assert node.count_publishers('/semantic_navigation/motion_lease')==1
            if args.require_complete:assert coverage_verdict(final,regions)['coverage_requirement_met'],final.get('failed')
            report.update(passed=True,case=args.case,completed=final['completed'],task_id=final['task_id'])
            return
        if args.case in ('wall','long','recovery','sweep'):
            goal=(-5.5,-15.) if args.case=='wall' else (-1.5,-1.2) if args.case=='sweep' else (0.,1.)
            ui.mode.setCurrentIndex(ui.mode.findData('manual'))
            ui.table.setRowCount(0);ui.add_point(values=('test_goal',*goal,0.));ui.table.selectRow(0)
            ui.control('start')
            until(lambda:latest.get('gateway',{}).get('state') in ('EXECUTING','WAITING_OBSTACLE','FAILED'),60)
            if args.case=='recovery':
                until(lambda:latest.get('gateway',{}).get('state')=='EXECUTING',30)
                pump(2);fault[0]=True;fault_started=time.monotonic()
                until(lambda:any(s.get('state')=='RELOCALIZING' for s in gateway_history),25)
                assert any(not s.get('accepted') for s in registration if s['received_wall_s']>=fault_started)
                assert any(g.get('stopped') for g in guard_history if g['wall']>=fault_started)
                fault[0]=False
                until(lambda:any(s.get('accepted') and s.get('recovery_epoch',0)>0 for s in registration)
                    and latest.get('gateway',{}).get('state')=='EXECUTING',35)
                assert any(s.get('accepted') and s.get('recovery_epoch',0)>0 for s in registration)
            until(lambda:latest.get('gateway',{}).get('state') in ('SUCCEEDED','FAILED'),300 if args.case=='long' else 200)
            pump(1);ui.grab().save(str(out/'wall_goal.png'))
            if args.case=='sweep':
                inspector=ActionClient(node,NavigateToPose,'/mts/inspect_pose');results=[]
                if latest['gateway']['state']=='SUCCEEDED':
                    for angle in np.arange(8)*math.pi/4:
                        transform=ui.buffer.lookup_transform('map','base_link',Time());p=transform.transform.translation
                        request=NavigateToPose.Goal();request.pose.header.frame_id='map';request.pose.pose.position.x=p.x;request.pose.pose.position.y=p.y
                        request.pose.pose.orientation.z=math.sin(angle/2);request.pose.pose.orientation.w=math.cos(angle/2)
                        future=inspector.send_goal_async(request);until(future.done,10)
                        assert future.result().accepted;done=future.result().get_result_async();until(done.done,75)
                        results.append(dict(yaw=angle,status=done.result().status))
                        if done.result().status!=4:break
                pump(2);report.update(case='sweep',heading_results=results,
                    passed=bool(len(results)==8 and all(r['status']==4 for r in results) and max(p['error_m'] for p in pose_samples)<.2))
                return
            assert latest['gateway']['state']=='SUCCEEDED',latest['gateway']
            assert pose_samples and max(p['error_m'] for p in pose_samples)<.3
            assert clearance_samples and min(clearance_samples)>.43
            assert overlay_samples,'no real model detections displayed'
            report.update(passed=True,case=args.case,goal=goal)
            if args.case=='recovery':report.update(gateway_history=gateway_history,recovery_guard_evidence=[g for g in guard_history if g['wall']>=fault_started])
            return
        report['fire_known_before_start']=any(r.get('label')=='fire_hazard' for r in ui.semantic_scene['regions'])
        ui.mode.setCurrentIndex(ui.mode.findData('factory_patrol'))
        ui.factory.set_regions(regions);ui.changed()
        until(lambda:ui.start.isEnabled(),10);ui.start.click()
        until(lambda:latest.get('factory',{}).get('state') in ('SENDING','EXECUTING','INSPECTING'),20)
        ui.map_view.fit_map();app.processEvents();ui.grab().save(str(out/'01_start.png'))
        until(lambda:bool(reports),180)
        until(lambda:ui.incidents.rowCount()>0 and ui.factory.status.get('reports') and
            latest['factory']['remaining'][0]!='north_main_aisle',15)
        tabs=ui.incidents.parentWidget()
        while tabs is not None and not isinstance(tabs,W.QTabWidget):tabs=tabs.parentWidget()
        if tabs is not None:tabs.setCurrentIndex(2)
        app.processEvents()
        ui.grab().save(str(out/'02_fire_report.png'))
        until(lambda:latest.get('factory',{}).get('state') in ('SUCCEEDED','PARTIAL','FAILED','BLOCKED','PAUSED'),args.timeout)
        pump(2);ui.grab().save(str(out/'03_finished.png'))
        final=latest['factory'];assert final['state'] in ('SUCCEEDED','PARTIAL'),str(final)
        assert set(final['coverage'])==set(regions)
        assert len(final['completed'])+len(final['failed'])==len(regions) and final['reports']
        for rid,survey in final['coverage'].items():
            assert (rid in final['completed'])==survey['complete']
            if not survey['complete']:assert any(e['region_id']==rid and e['reason'] for e in final['failed'])
        assert any(t['remaining'] and t['remaining'][0]!='north_main_aisle' and 'north_main_aisle' in t['remaining'] for t in transitions),'unfinished regions were not reordered'
        assert any(q.get('operation')=='route' for q in queries) and any(q.get('operation')=='validate_path' for q in queries)
        assert node.count_publishers('/semantic_navigation/motion_lease')==1
        assert not report['fire_known_before_start'],'acceptance must discover fire during the patrol'
        assert any(r.get('label')=='fire_hazard' and r.get('risk',0)>=.7 for r in ui.semantic_scene['regions']),'reported fire was not retained as a hard exclusion'
        if args.require_complete:assert coverage_verdict(final,regions)['coverage_requirement_met'],final.get('failed')
        report.update(passed=True,completed=final['completed'],task_id=final['task_id'])
    finally:
        final=latest.get('factory',{})
        if args.case in ('patrol','coverage'):
            report.update(**coverage_verdict(final,regions),requested_regions=regions,
                require_complete=args.require_complete,max_observations=args.max_observations)
        report.update(elapsed_s=time.monotonic()-started,latest=latest,transitions=transitions,reports=reports,gateway_history=gateway_history,
            raw_scan_snapshots=snapshots,
            readiness_samples=len(readiness),unready_samples=[r for r in readiness if not r['ready']],
            query_counts={op:sum(q.get('operation')==op for q in queries) for op in ('route','validate_path')},
            labels=sorted({e['label'] for s in vision for e in s.get('entities',[])}),
            startup_included_display_pose_max_difference_m=max(errors) if errors else None,
            max_pose_error_m=max(p['error_m'] for p in pose_samples) if pose_samples else None,
            final_pose_error_m=pose_samples[-1]['error_m'] if pose_samples else None,
            min_static_clearance_m=min(clearance_samples) if clearance_samples else None,
            overlay_samples=len(overlay_samples),
            registration_samples=len(registration),registration_accepted=sum(r.get('accepted',False) for r in registration),
            sparse_window_updates=sum(r.get('accumulation_used_s',.5)>.5 for r in registration),
            sparse_window_accepted=sum(r.get('accepted',False) and r.get('accumulation_used_s',.5)>.5 for r in registration),
            cargo_navigation_policies=sorted({e.get('navigation_policy','missing') for e in (ui.semantic_scene or {}).get('entities',[])
                if e.get('label') in ('goods','drum','pallet','board')}),
            cargo_risk_values=sorted({e.get('risk',0) for e in (ui.semantic_scene or {}).get('entities',[])
                if e.get('label') in ('goods','drum','pallet','board')}),
            ui_log=ui.log.toPlainText())
        (out/'result.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
        (out/'observations.json').write_text(json.dumps(vision,ensure_ascii=False,indent=2)+'\n')
        (out/'pose_samples.json').write_text(json.dumps(pose_samples,indent=2)+'\n')
        (out/'registration_samples.json').write_text(json.dumps(registration,indent=2)+'\n')
        ui.close()
        if process.poll() is None:os.killpg(process.pid,signal.SIGINT)
        try:process.wait(timeout=12)
        except subprocess.TimeoutExpired:os.killpg(process.pid,signal.SIGKILL);process.wait()
        log.close();node.destroy_node();rclpy.try_shutdown()
    print(json.dumps({k:report.get(k) for k in ('passed','completed','elapsed_s','query_counts','labels','max_pose_error_m','final_pose_error_m')},ensure_ascii=False),flush=True)


if __name__=='__main__':main()
