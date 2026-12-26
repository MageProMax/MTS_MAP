#!/usr/bin/python3
"""Actual factory/LLM-agent/memory nodes, explicit model and MTS-action substitutes.

No cloud calls, simulator truth, physical motion or extra motion lease. This
contract test is separate from the real-image factory acceptance test.
"""
import json
import importlib.util
import os
from pathlib import Path
import sys
import tempfile
import threading
import time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer,GoalResponse,CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import SingleThreadedExecutor,MultiThreadedExecutor
from rclpy.qos import QoSProfile,DurabilityPolicy
from std_msgs.msg import String,Bool
from std_srvs.srv import Trigger
from nav2_msgs.action import NavigateToPose
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster
from rm_interfaces.srv import ConfigurePatrol
from rm_interfaces.msg import NavigationStatus
from nav_msgs.msg import OccupancyGrid
from rm_mts_map.bundle import write_bundle
from rm_task_agent.factory_patrol import FactoryPatrol
from rm_task_agent.node import TaskAgent
from rm_semantic_memory.node import MemoryNode
from rm_visual_perception.inspection import conservative_depth,rotation_matrix
from scipy.spatial.transform import Rotation
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'src/rm_mts_map/test'))
from test_mts_map import fixture


class ModelDouble:
    def plan(self,payload):
        rows={r['region_id']:r for r in payload['evidence']}
        return dict(status='plan',message='测试替身：按选定区域巡检',steps=[
            dict(action='go_region',region_id=rid,evidence_id=rows[rid]['evidence_id']) for rid in ('left','right')])


def main():
    assert os.environ.get('ROS_DOMAIN_ID') not in ('',None,'0')
    checks=[];model=fixture();release=threading.Event();requests=[];cancelled=[];hazards=[];positions=[1.,1.];cpp_config_states=[]
    headings=[0.];observations=[];depth_enabled=[True];registration_enabled=[True];recovery_failure=[False];tf_enabled=[True]
    app=None;ui=None;ui_node=None;display_objects=[]
    if '--ui' in sys.argv:
        from PyQt5 import QtWidgets as W
        app=W.QApplication([])
    with tempfile.TemporaryDirectory(prefix='factory_patrol_contract_') as folder:
        folder=Path(folder);bundle=folder/'bundle';write_bundle(model,{'pcd_sha256':'a'*64},bundle)
        rclpy.init(args=['--ros-args','-p','factory_patrol_agent:bundle:='+str(bundle),
            '-p','factory_patrol_agent:task_db_path:='+str(folder/'factory.sqlite3'),
            '-p','factory_patrol_agent:inspect_seconds:=0.05',
            '-p','task_agent:execution_backend:=factory_patrol','-p','task_agent:map_id:=test_map',
            '-p','task_agent:task_db_path:='+str(folder/'agent.sqlite3'),
            '-p','semantic_memory:scene_topic:=/mts_map/scene','-p','semantic_memory:db_path:='+str(folder/'memory.sqlite3')])
        backend=Node('factory_contract_gateway');group=ReentrantCallbackGroup()
        def execute(handle):
            point=handle.request.pose.pose.position;requests.append([point.x,point.y])
            if recovery_failure[0]:
                gateway_status.publish(String(data=json.dumps(dict(state='FAILED',reason='bounded localization recovery failed; manual relocalization required'))))
                time.sleep(.05);handle.abort();return NavigateToPose.Result()
            while not release.is_set() and not handle.is_cancel_requested:time.sleep(.01)
            if handle.is_cancel_requested:cancelled.append([point.x,point.y]);handle.canceled()
            else:positions[:]=[point.x,point.y];handle.succeed()
            return NavigateToPose.Result()
        server=ActionServer(backend,NavigateToPose,'/mts/navigate_to_pose',execute,
            goal_callback=lambda _:GoalResponse.ACCEPT,cancel_callback=lambda _:CancelResponse.ACCEPT,callback_group=group)
        def observe(handle):
            q=handle.request.pose.pose.orientation;headings[0]=2*np.arctan2(q.z,q.w)
            observations.append([*positions,headings[0]]);end=time.monotonic()+.4
            while time.monotonic()<end:
                if handle.is_cancel_requested:handle.canceled();return NavigateToPose.Result()
                time.sleep(.01)
            handle.succeed();return NavigateToPose.Result()
        observation_server=ActionServer(backend,NavigateToPose,'/mts/inspect_pose',observe,
            cancel_callback=lambda _:CancelResponse.ACCEPT,callback_group=group)
        qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        scenes=backend.create_publisher(String,'/mts_map/scene',qos);tf=TransformBroadcaster(backend)
        visual=backend.create_publisher(String,'/semantic_vision/observations',qos)
        gateway_status=backend.create_publisher(String,'/mts_navigation/status',qos)
        registration=backend.create_publisher(String,'/localizer/registration_status',10)
        cpp_status=backend.create_publisher(NavigationStatus,'/navigation/client/status',10)
        def pause_cpp(request,response):response.success=True;response.message='test client paused';return response
        cpp_pause=backend.create_service(Trigger,'/navigation/client/pause',pause_cpp,callback_group=group)
        def configure_cpp(request,response):
            cpp_config_states.append(factory.job['state']);response.success=True;response.message='test point route configured';return response
        cpp_config=backend.create_service(ConfigurePatrol,'/navigation/client/configure',configure_cpp,callback_group=group)
        map_pub=backend.create_publisher(OccupancyGrid,'/map',qos)
        grid=OccupancyGrid();grid.header.frame_id='map';grid.info.width=model.grid.width;grid.info.height=model.grid.height
        grid.info.resolution=model.grid.resolution;grid.info.origin.orientation.w=1.;grid.data=model.grid.data.ravel().tolist()
        map_pub.publish(grid)
        def feed():
            stamp=backend.get_clock().now().to_msg();now=stamp.sec+stamp.nanosec*1e-9
            scene=model.snapshot(now);scene.update(source='mts_map_online_semantic_knowledge',source_session='contract-mts',perception_ready=True)
            scene['regions'].extend(hazards)
            scene['entities'].extend(display_objects)
            scenes.publish(String(data=json.dumps(scene)))
            cpp_status.publish(NavigationStatus(state='ready',mode='test',distance_remaining=-1.))
            msg=TransformStamped();msg.header.stamp=stamp;msg.header.frame_id='map';msg.child_frame_id='base_link'
            msg.transform.translation.x,msg.transform.translation.y=positions
            msg.transform.rotation.z=float(np.sin(headings[0]/2));msg.transform.rotation.w=float(np.cos(headings[0]/2))
            if tf_enabled[0]:tf.sendTransform(msg)
            registration.publish(String(data=json.dumps(dict(accepted=registration_enabled[0]))))
        def feed_depth():
            if not depth_enabled[0]:return
            stamp=backend.get_clock().now().to_msg();now=stamp.sec+stamp.nanosec*1e-9
            w,h=160,120;f=138.564
            quaternion=(Rotation.from_euler('z',headings[0])*Rotation.from_quat([-.5,.5,-.5,.5])).as_quat()
            rotation=rotation_matrix(quaternion);translation=np.array([*positions,.6])
            vv,uu=np.indices((h,w));directions=np.stack(((uu-w/2)/f,(vv-h/2)/f,np.ones((h,w))),axis=-1)@rotation.T
            depth=np.full((h,w),8.);pending=np.ones((h,w),dtype=bool)
            for distance in np.arange(.15,8.,.05):
                points=translation+directions*distance
                rows=np.floor(points[:,:,1]/model.grid.resolution).astype(int);cols=np.floor(points[:,:,0]/model.grid.resolution).astype(int)
                inside=(rows>=0)&(rows<model.grid.height)&(cols>=0)&(cols<model.grid.width)
                wall=model.grid.data[np.clip(rows,0,model.grid.height-1),np.clip(cols,0,model.grid.width-1)]!=0
                hit=pending&((points[:,:,2]<=0)|(~inside)|((points[:,:,2]<2.)&wall))
                depth[hit]=distance;pending[hit]=False
            evidence=dict(source='rgbd_visual_observation',source_session='contract-camera',map_id='test_map',
                frame_id='map',status='ok',stamp=dict(sec=stamp.sec,nanosec=stamp.nanosec),rgb_stamp=dict(sec=stamp.sec,nanosec=stamp.nanosec),
                visibility_camera=dict(intrinsics=[[f,0,w/2],[0,f,h/2],[0,0,1]],translation=translation.tolist(),
                    quaternion_xyzw=quaternion.tolist(),width=w,height=h,observed_at=now),survey_depth=conservative_depth(depth,stride=2))
            visual.publish(String(data=json.dumps(evidence)))
        timer=backend.create_timer(.05,feed,callback_group=group)
        depth_timer=backend.create_timer(.15,feed_depth,callback_group=group)
        worker_executor=MultiThreadedExecutor(num_threads=4);worker_executor.add_node(backend)
        worker=threading.Thread(target=worker_executor.spin);worker.start()
        factory=FactoryPatrol();agent=TaskAgent(backend=ModelDouble());memory=MemoryNode();driver=Node('factory_contract_driver')
        executor=SingleThreadedExecutor()
        for node in (factory,agent,memory,driver):executor.add_node(node)
        statuses=[];events=[];agent_status=[]
        driver.create_subscription(String,'/factory_patrol/status',lambda m:statuses.append(json.loads(m.data)),qos)
        driver.create_subscription(String,'/factory_patrol/events',lambda m:events.append(json.loads(m.data)),qos)
        driver.create_subscription(String,'/task_agent/status',lambda m:agent_status.append(json.loads(m.data)),qos)
        config=driver.create_client(ConfigurePatrol,'/factory_patrol/configure')
        controls={n:driver.create_client(Trigger,'/factory_patrol/'+n) for n in ('start','pause','stop')}
        emergency=driver.create_publisher(Bool,'/emergency_stop',10)
        pubs={name:driver.create_publisher(String,'/task_agent/'+name,10) for name in ('request','confirm','cancel')}
        def spin(seconds=.1):
            end=time.monotonic()+seconds
            while time.monotonic()<end:
                if app:app.processEvents()
                executor.spin_once(timeout_sec=.005)
        def until(predicate,seconds=8):
            end=time.monotonic()+seconds
            while not predicate() and time.monotonic()<end:spin(.04)
            assert predicate(),str([{k:s.get(k) for k in ('state','reason','active_region','current_goal')} for s in statuses[-3:]])+str([{k:s.get(k) for k in ('state','reason')} for s in agent_status[-3:]])+(ui.log.toPlainText() if ui else '')
        def response(future):
            until(future.done);result=future.result();assert result.success,result.message;return result
        def control(name):return response(controls[name].call_async(Trigger.Request()))
        def configure():
            req=ConfigurePatrol.Request();req.mode='factory_patrol';req.point_names=['left','right']
            response(config.call_async(req))
        def send(name,data):pubs[name].publish(String(data=json.dumps(data)))
        try:
            until(lambda:factory.ready() and config.service_is_ready() and factory.nav.server_is_ready())
            configure();spin(.2);assert not requests;checks.append('configuration does not start motion')
            control('start');until(lambda:len(requests)==1)
            # Incident is in the active room but outside the stationary test
            # robot's envelope; the nearest inspection node can be beside it.
            x,y=2.4,2.5
            hazards.append(dict(id='hazard_observed_fire',label='fire_hazard',dynamic=True,risk=1.,
                source='mts_latched_visual_hazard',persistence_policy='explicit_clear',
                polygon=[[x-.18,y-.18],[x+.18,y-.18],[x+.18,y+.18],[x-.18,y+.18]],
                region_ids=['left'],last_observed_at=driver.get_clock().now().nanoseconds*1e-9))
            until(lambda:bool(events) and bool(cancelled) and len(requests)>=2)
            assert factory.job['remaining']==['right','left']
            assert requests[1][0]>3.9 and factory.job['completed']==[]
            checks.append('new fire creates a report, cancels affected owned goal, reorders unfinished regions')
            release.set();until(lambda:factory.job['state']=='SUCCEEDED',15)
            assert factory.job['completed']==['right','left'] and len(factory.job['reports'])==1
            journal=factory.journal.events(factory.job['id'],200)
            assert any(e.get('type')=='PATROL_REORDERED' for e in journal)
            checks.append('patrol continues after the report; completion order and incident evidence are persisted')
            hazards.clear();release.clear();before=len(requests);configure();control('start');until(lambda:len(requests)>before)
            emergency.publish(Bool(data=True));until(lambda:factory.job['state']=='PAUSED')
            emergency.publish(Bool(data=False));until(lambda:not factory.emergency);spin(.25)
            assert len(requests)==before+1
            control('start');until(lambda:len(requests)==before+2);control('stop');until(lambda:factory.job['state']=='CANCELED')
            checks.append('emergency cancels, release never resumes, explicit continue and cancel work')
            positions[:]=[5.8,1.];spin(.15);before=len(requests);before_cancel=len(cancelled)
            configure();control('start');until(lambda:len(requests)>before)
            hazards.append(dict(id='hazard_other_area',label='fire_hazard',dynamic=True,risk=1.,
                source='mts_latched_visual_hazard',persistence_policy='explicit_clear',
                polygon=[[3.3,3.1],[3.5,3.1],[3.5,3.3],[3.3,3.3]],region_ids=[],
                last_observed_at=driver.get_clock().now().nanoseconds*1e-9))
            until(lambda:len(cancelled)>before_cancel and len(requests)>=before+2)
            assert factory.job['remaining']==['right','left'] and factory.job['active_region']=='right'
            control('stop');until(lambda:factory.job['state']=='CANCELED');hazards.clear();positions[:]=[1.,1.]
            checks.append('an unrelated fire that changes queue priority cancels the old destination and executes the new first region')
            display_objects.append(dict(id='blocking_cargo',label='goods',risk=.7,radius=.4,
                persistence_policy='observed_free_space',observed_at=driver.get_clock().now().nanoseconds*1e-9,
                pose={'position':[*positions,.4]}))
            spin(.2);before=len(requests);configure();control('start')
            until(lambda:factory.job['state']=='WAITING_CLEARANCE');spin(.2)
            assert len(requests)==before,'blocked start must never send a goal'
            display_objects.clear();until(lambda:len(requests)>before);control('stop');until(lambda:factory.job['state']=='CANCELED')
            checks.append('occupied start waits without motion; only clearing the current scene allows continuation')
            release.set();send('request',dict(request_id='confirmed-factory-task',map_id='test_map',instruction='先巡检左室，再巡检右室'))
            until(lambda:any(s.get('request_id')=='confirmed-factory-task' and s['state']=='AWAITING_CONFIRMATION' for s in agent_status))
            before=len(requests);spin(.2);assert len(requests)==before
            plan_id=agent.job['plan_id'];send('confirm',dict(request_id='confirmed-factory-task',plan_id='incorrect',approve=True))
            spin(.2);assert len(requests)==before
            if '--long-coverage' in sys.argv:
                factory.child_timeout=300.;release.clear()
            send('confirm',dict(request_id='confirmed-factory-task',plan_id=plan_id,approve=True))
            if '--long-coverage' in sys.argv:
                until(lambda:len(requests)>before)
                for elapsed in range(0,245,10):
                    positions[0]=1. if (elapsed//10)%2==0 else 1.35
                    spin(min(10,245-elapsed))
                    assert agent.job and agent.job['state']=='EXECUTING','coverage was canceled by an obsolete single-point timeout'
                    assert factory.job['state'] not in ('CANCELED','FAILED','PAUSED','PARTIAL')
                    if elapsed%30==0:print('long coverage heartbeat/progress regression: '+str(min(elapsed+10,245))+' s',flush=True)
                release.set();factory.child_timeout=180.
                checks.append('confirmed region coverage survives more than 240 seconds with live executor heartbeat, then completes')
            until(lambda:any(s.get('request_id')=='confirmed-factory-task' and s['state']=='SUCCEEDED' for s in agent_status),15)
            record=agent.journal.get('confirmed-factory-task')
            assert len(record['completed'])==2 and len(requests)>before
            checks.append('existing TaskAgent retrieves current factory regions, requires exact confirmation, executes through factory MTS gateway')
            if '--long-only' in sys.argv:
                assert '--long-coverage' in sys.argv
                report=dict(passed=True,scope='245-second confirmed coverage contract with live heartbeat and simulated progress; explicit model/action substitutes, no physical motion',checks=checks)
                out=ROOT/'artifacts/factory_perception';out.mkdir(parents=True,exist_ok=True)
                (out/'long_factory_heartbeat.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
                print(json.dumps(report,ensure_ascii=False),flush=True)
                return
            if app:
                spec=importlib.util.spec_from_file_location('factory_ui',ROOT/'src/rm_bnrobot_function/src/nav_client_ui.py')
                module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
                ui_node=Node('factory_ui_contract');ui=module.NavigationConsole(ui_node);ui.show()
                until(lambda:ui.last_status and len(ui.factory.regions)==2 and ui.map_view.has_map)
                ui.mode.setCurrentIndex(ui.mode.findData('factory_patrol'))
                for rid in ('left','right'):
                    ui.region_picker.setCurrentIndex(ui.region_picker.findData(rid));ui.add_point()
                assert [p[0] for p in ui.points()]==['left','right'] and ui.table.isColumnHidden(1)
                release.clear();before=len(requests);until(lambda:ui.start.isEnabled());ui.start.click()
                until(lambda:len(requests)>before and not ui.busy)
                until(lambda:ui.pause.isEnabled());ui.pause.click();until(lambda:factory.job['state']=='PAUSED' and not ui.busy)
                until(lambda:ui.start.isEnabled());ui.start.click();until(lambda:len(requests)==before+2 and not ui.busy)
                until(lambda:ui.stop.isEnabled());ui.stop.click();until(lambda:factory.job['state']=='CANCELED' and not ui.busy)
                save=folder/'regions.yaml';original=W.QFileDialog.getSaveFileName
                W.QFileDialog.getSaveFileName=lambda *a,**k:(str(save),'YAML')
                try:ui.save_file()
                finally:W.QFileDialog.getSaveFileName=original
                import yaml
                assert yaml.safe_load(save.read_text())['factory_patrol']['regions']==['left','right']
                ui.load_file(save);assert ui.mode.currentData()=='factory_patrol'
                checks.append('Qt region selection, start/pause/resume/cancel and region-only YAML roundtrip')
                before=len(requests);until(lambda:ui.start.isEnabled());ui.start.click();until(lambda:len(requests)>before and not ui.busy)
                ui.mode.setCurrentIndex(ui.mode.findData('test'));ui.table.setRowCount(0)
                ui.add_point(values=('manual_takeover',1.,1.,0.));ui.apply_config()
                until(lambda:bool(cpp_config_states) and ui.applied and not ui.busy)
                assert cpp_config_states[-1]=='CANCELED' and factory.nav_handle is None
                spin(.2);assert len(requests)==before+1
                checks.append('Qt point-navigation takeover waits for patrol cancellation before configuring the other owner')
                release.set();ui.agent_instruction.setText('先巡检左室，再巡检右室')
                until(lambda:ui.agent_propose.isEnabled());ui.agent_propose.click()
                until(lambda:ui.agent_confirm.isEnabled());ui.agent_confirm.click()
                until(lambda:'任务完成' in ui.agent_plan.toPlainText(),15)
                assert ui.factory.status.get('state')=='SUCCEEDED'
                checks.append('Qt natural-language proposal shows a concrete plan and confirmed handoff completes')
                timestamp=driver.get_clock().now().nanoseconds*1e-9
                for index,label in enumerate(('fire','person','goods','drum','pallet','board')):
                    obj=dict(id='online_ui_'+label,label=label,dynamic=True,visible=True,observed_at=timestamp,ttl_s=1.,
                        source='rgbd_visual_observation',pose={'position':[.8+.8*index,1.,.5]},radius=.4,risk=.7)
                    if label not in ('fire','person'):
                        obj.update(persistence_policy='observed_free_space',knowledge_asserted_at=timestamp,
                            knowledge_semantics='retained_occupied_object_not_current_camera_visibility')
                    display_objects.append(obj)
                until(lambda:ui.objects.rowCount()==6)
                kinds={getattr(item,'kind',None) for item in ui.map_view.layers['entities']}
                assert {'drum','pallet','board'}<=kinds
                spin(1.2);until(lambda:ui.objects.rowCount()==4)
                assert all(ui.objects.item(row,2).text()=='记录 · 待复查' for row in range(4))
                ui.grab().save(str(ROOT/'artifacts/factory_perception/ui_contract.png'))
                checks.append('Qt shows six semantic types and retains four cargo classes after transient observations expire')
            hazards.clear();display_objects.clear();depth_enabled[0]=False;release.set();positions[:]=[1.,1.]
            factory.coverage_max_observations=1;spin(.25)
            send('request',dict(request_id='partial-no-camera',map_id='test_map',instruction='巡检左室和右室'))
            until(lambda:agent.job and agent.job.get('id')=='partial-no-camera' and agent.job['state']=='AWAITING_CONFIRMATION')
            send('confirm',dict(request_id='partial-no-camera',plan_id=agent.job['plan_id'],approve=True))
            until(lambda:any(s.get('request_id')=='partial-no-camera' and s['state']=='PARTIAL' for s in agent_status),15)
            assert factory.job['state']=='PARTIAL' and not factory.job['completed'] and len(factory.job['failed'])==2
            assert all(s['covered_samples']==0 and s['total_samples']>0 and not s['complete'] for s in factory.job['coverage'].values())
            checks.append('successful navigation without camera evidence stays uncovered and propagates PARTIAL through the confirmed task agent')
            depth_enabled[0]=True;registration_enabled[0]=True;recovery_failure[0]=True
            factory.coverage_max_observations=64;configure();control('start')
            until(lambda:factory.job['state']=='PAUSED')
            assert factory.job['manual_localization_required'] and factory.job['remaining']
            before=len(requests);registration_enabled[0]=False;spin(2.2)
            retry=controls['start'].call_async(Trigger.Request());until(retry.done)
            assert not retry.result().success and len(requests)==before
            recovery_failure[0]=False;registration_enabled[0]=True;spin(.2)
            control('start');until(lambda:len(requests)>before)
            control('stop');until(lambda:factory.job['state']=='CANCELED')
            checks.append('exhausted localization recovery pauses with remaining coverage preserved and requires fresh registration plus explicit resume')
            release.clear();positions[:]=[1.,1.];configure();before=len(requests);control('start')
            until(lambda:len(requests)>before);count=len(requests);tf_enabled[0]=False
            until(lambda:factory.job['state']=='WAITING_LOCALIZATION')
            tf_enabled[0]=True;spin(.6)
            assert len(requests)==count,'TF recovery duplicated the outstanding navigation goal'
            control('stop');until(lambda:factory.job['state']=='CANCELED');release.set()
            checks.append('temporary TF loss preserves the outstanding child and never duplicates it after TF recovery')
            assert not backend.count_publishers('/semantic_navigation/motion_lease')
            checks.append('factory agent introduces no competing motion lease')
            report=dict(passed=True,scope='ROS contract with explicit model and action substitutes, no physical motion',checks=checks)
            out=ROOT/'artifacts/factory_perception';out.mkdir(parents=True,exist_ok=True)
            (out/'patrol_contract.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
            print(json.dumps(report,ensure_ascii=False,indent=2),flush=True)
        finally:
            if ui:ui.close()
            if ui_node:ui_node.destroy_node()
            release.set();worker_executor.shutdown();worker.join(timeout=3)
            executor.shutdown()
            for node in (driver,memory,agent,factory):
                if hasattr(node,'journal'):node.journal.db.close()
                if hasattr(node,'worker'):node.worker.shutdown(wait=False,cancel_futures=True)
                node.destroy_node()
            backend.destroy_node();rclpy.try_shutdown()

if __name__=='__main__':main()
