#!/usr/bin/python3
"""Actual factory camera/depth -> registered D1 state -> MTS route check.

A test-only physical shutter is spawned into the original registered doorway.
Simulator state is used to arrange the experiment, never as perception input.
"""
import json,math,os,signal,subprocess,sys,time
from pathlib import Path
import numpy as np
import cv2
import xml.etree.ElementTree as ET
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile,DurabilityPolicy,qos_profile_sensor_data
from gazebo_msgs.srv import SetEntityState,SpawnEntity,DeleteEntity
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import Image
from std_msgs.msg import String
from tf2_ros import TransformBroadcaster
from scipy.spatial.transform import Rotation
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'tools/factory_dataset'))
from capture import camera_world,SOURCE
from geometry import SceneLabels
from factory_memory_gazebo import probe_xml
from rm_visual_perception.core import decode_image


def main():
    assert os.environ.get('ROS_DOMAIN_ID') not in (None,'','0')
    out=ROOT/'artifacts/factory_perception/entrance_live_v1';out.mkdir(parents=True,exist_ok=True)
    world=out/'camera.world';camera_world(world)
    env=dict(os.environ,GAZEBO_MASTER_URI='http://127.0.0.1:11516',GAZEBO_IP='127.0.0.1',GAZEBO_MODEL_DATABASE_URI='',
        GAZEBO_MODEL_PATH=str(SOURCE.parent)+os.pathsep+os.environ.get('GAZEBO_MODEL_PATH',''),ROS_LOG_DIR=str(out/'ros'))
    log=(out/'launch.log').open('w');processes=[]
    def launch(cmd,extra=None):
        processes.append(subprocess.Popen(cmd,env=dict(env,**(extra or {})),stdout=log,stderr=subprocess.STDOUT,start_new_session=True))
    rclpy.init();node=Node('factory_entrance_acceptance',parameter_overrides=[Parameter('use_sim_time',value=True)])
    qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
    scene=[{}];frames=[None];answers={};history=[];observations=[{}]
    def receive(msg):
        scene[0]=json.loads(msg.data)
        state=next((e for e in scene[0].get('portal_observations',[]) if e['id']=='door_d1'),None)
        if state and (not history or state['state']!=history[-1]['state']):history.append(state);print(json.dumps(state,ensure_ascii=False),flush=True)
    node.create_subscription(String,'/mts_map/scene',receive,qos)
    node.create_subscription(Image,'/dataset/rgb',lambda m:frames.__setitem__(0,m),qos_profile_sensor_data)
    node.create_subscription(String,'/semantic_vision/observations',lambda m:observations.__setitem__(0,json.loads(m.data)),qos)
    node.create_subscription(String,'/mts_map/result',lambda m:answers.update({json.loads(m.data)['request_id']:json.loads(m.data)}),10)
    query=node.create_publisher(String,'/mts_map/query',10);maps=node.create_publisher(OccupancyGrid,'/map',qos)
    setter=node.create_client(SetEntityState,'/scene_state/set_entity_state');spawn=node.create_client(SpawnEntity,'/spawn_entity');delete=node.create_client(DeleteEntity,'/delete_entity')
    tf=TransformBroadcaster(node)
    def broadcast():
        t=TransformStamped();t.header.stamp=node.get_clock().now().to_msg();t.header.frame_id='map';t.child_frame_id='dataset_optical'
        t.transform.translation.x=16.25;t.transform.translation.y=16.5;t.transform.translation.z=.6
        q=(Rotation.from_euler('z',-math.pi/2)*Rotation.from_euler('xyz',[-math.pi/2,0,-math.pi/2])).as_quat()
        t.transform.rotation.x,t.transform.rotation.y,t.transform.rotation.z,t.transform.rotation.w=map(float,q);tf.sendTransform(t)
    node.create_timer(.03,broadcast)
    def pump(seconds=.1):
        end=time.monotonic()+seconds
        while time.monotonic()<end:
            rclpy.spin_once(node,timeout_sec=.01)
            assert all(p.poll() is None for p in processes),'node exited; inspect launch.log'
    def until(check,seconds=30):
        end=time.monotonic()+seconds
        while not check() and time.monotonic()<end:pump()
        assert check(),str(history[-2:])
    def call(client,req):
        f=client.call_async(req);until(f.done,10);r=f.result();assert r.success,str(r);return r
    def door():return next((e for e in scene[0].get('portal_observations',[]) if e['id']=='door_d1'),{})
    def route():
        key='entry-check-'+str(time.monotonic_ns())
        query.publish(String(data=json.dumps(dict(request_id=key,operation='validate_path',expected_version=scene[0]['map_version'],path=[[16.25,13.5],[16.25,14.5]]))))
        until(lambda:key in answers,10);return answers[key]
    report=dict(passed=False,scope='original rendered factory doorway, real RGB-D observer and MTS; shutter geometry inference, not a trained door classifier')
    try:
        launch(['ros2','launch','gazebo_ros','gazebo.launch.py','world:='+str(world),'gui:=false'])
        until(lambda:setter.service_is_ready() and spawn.service_is_ready() and delete.service_is_ready() and frames[0] is not None,65)
        req=SetEntityState.Request();req.state.name='dataset_camera';req.state.reference_frame='world'
        p=req.state.pose.position;p.x=16.25;p.y=16.5;p.z=.6
        req.state.pose.orientation.z=math.sin(-math.pi/4);req.state.pose.orientation.w=math.cos(math.pi/4);call(setter,req)
        bundle=ROOT/'src/rm_bnrobot_nav/maps/map_fire/mts/bundle_factory_v3';manifest=json.loads((bundle/'manifest.json').read_text())
        with np.load(bundle/'metric.npz',allow_pickle=False) as raw:
            data=raw['data'];origin=raw['origin'];resolution=float(raw['resolution'])
        g=OccupancyGrid();g.header.frame_id='map';g.info.width=data.shape[1];g.info.height=data.shape[0];g.info.resolution=resolution
        g.info.origin.position.x=float(origin[0]);g.info.origin.position.y=float(origin[1]);g.info.origin.orientation.w=1.;g.data=data.ravel().tolist();maps.publish(g)
        base=['--ros-args','-p','use_sim_time:=true','-p','map_id:='+manifest['map_id']]
        cmd=[str(ROOT/'.venv-vision/bin/python'),str(ROOT/'src/rm_visual_perception/scripts/rgbd_observer')]+base+[
            '-p','detector:=yolo','-p','model_path:='+str(ROOT/'src/rm_visual_perception/models/factory_six_class_v1.pt'),'-p','process_period_s:=0.1']
        for source,dest in [('color/image_raw','rgb'),('depth/image_raw','depth'),('color/camera_info','info'),('depth/camera_info','depth_info')]:cmd+=['-r','/camera/'+source+':=/dataset/'+dest]
        launch(cmd,{'PYTHONPATH':str(ROOT/'.venv-vision/lib/python3.10/site-packages')+os.pathsep+os.environ['PYTHONPATH'],'YOLO_CONFIG_DIR':str(out/'yolo'),'MPLCONFIGDIR':'/tmp/entry_matplotlib'})
        launch(['ros2','run','rm_mts_map','mts_map_node']+base+['-p','bundle:='+str(bundle),'-p','enable_online_semantics:=true','-p','state_path:='+str(out/'closures.json')])
        until(lambda:scene[0].get('perception_ready') and door().get('state')=='open',100)
        version=scene[0]['map_version'];report['initial_open_route']=route();assert report['initial_open_route']['ok']
        shutter='<sdf version="1.7"><model name="acceptance_shutter"><static>true</static><link name="panel"><visual name="panel"><geometry><box><size>1.4 .08 1.9</size></box></geometry><material><ambient>.4 .4 .45 1</ambient><diffuse>.4 .4 .45 1</diffuse></material></visual><collision name="panel"><geometry><box><size>1.4 .08 1.9</size></box></geometry></collision></link></model></sdf>'
        req=SpawnEntity.Request();req.name='acceptance_shutter';req.xml=shutter;req.initial_pose.position.x=16.25;req.initial_pose.position.y=14.;req.initial_pose.position.z=.95;req.initial_pose.orientation.w=1.;call(spawn,req)
        until(lambda:door().get('state')=='door_closed',25);report['closed']=dict(door());report['closed_route']=route();assert not report['closed_route']['ok']
        req=DeleteEntity.Request();req.name='acceptance_shutter';call(delete,req)
        until(lambda:door().get('state')=='open',25);report['reopened_route']=route();assert report['reopened_route']['ok']
        labels=SceneLabels(SOURCE)
        cargo=max((g for g in labels.groups if g['label']=='goods' and g['id'].startswith('Loose_box_')),
            key=lambda g:g['shapes'][0]['size'][0])
        visuals=ET.parse(world).findall("world/model[@name='navigation_lab_dynamic']/link/visual")
        req=SpawnEntity.Request();req.name='memory_probe';req.xml=probe_xml(cargo,visuals)
        req.initial_pose.position.x=16.25;req.initial_pose.position.y=14.;req.initial_pose.orientation.w=1.;call(spawn,req)
        pump(1.)
        if frames[0] is not None:cv2.imwrite(str(out/'clutter_rgb.jpg'),decode_image(frames[0]))
        until(lambda:door().get('state')=='clutter_blocked',30)
        report['clutter']=dict(door());report['clutter_route']=route();assert not report['clutter_route']['ok']
        req=DeleteEntity.Request();req.name='memory_probe';call(delete,req)
        until(lambda:door().get('state')=='open',30);report['clutter_cleared_route']=route();assert report['clutter_cleared_route']['ok']
        assert scene[0]['map_version']==version;report.update(passed=True,static_version_unchanged=True)
    finally:
        report['last_detected_entities']=observations[0].get('entities',[])
        report['state_history']=history;(out/'result.json').write_text(json.dumps(report,ensure_ascii=False,indent=2))
        for p in reversed(processes):
            if p.poll() is None:os.killpg(p.pid,signal.SIGINT)
        for p in processes:
            try:p.wait(timeout=10)
            except subprocess.TimeoutExpired:os.killpg(p.pid,signal.SIGKILL);p.wait()
        log.close();node.destroy_node();rclpy.try_shutdown()
    print(json.dumps(report,ensure_ascii=False),flush=True)


if __name__=='__main__':main()
