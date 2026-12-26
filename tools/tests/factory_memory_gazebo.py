#!/usr/bin/python3
"""Real rendered RGB-D -> trained detector -> MTS retention/clearance -> risk.

Controlled test-camera TF is calibration, never an object-position oracle.
Scene geometry is used ONLY to clone removable test props and evaluate them.
No synthetic detections, images, depth or clearing messages enter the nodes.
"""
import argparse
import copy
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import xml.etree.ElementTree as ET
import cv2
import numpy as np
from scipy.spatial.transform import Rotation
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
from rm_visual_perception.core import decode_image

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'tools/factory_dataset'))
from capture import camera_world,SOURCE
from geometry import SceneLabels


def probe_xml(group,visuals):
    """Copy actual factory visuals, preserving materials and dimensions."""
    anchor=group['shapes'][0]['center'].copy();anchor[2]=0.
    sdf=ET.Element('sdf',version='1.7');model=ET.SubElement(sdf,'model',name='memory_probe')
    ET.SubElement(model,'static').text='true';link=ET.SubElement(model,'link',name='prop')
    selected=[]
    for shape in group['shapes']:
        matches=[v for v in visuals if np.linalg.norm(np.fromstring(v.findtext('pose'),sep=' ')[:3]-shape['center'])<.001]
        assert matches,'missing authored visual '+group['id']
        for original in matches:
            if original.get('name') in selected:continue
            selected.append(original.get('name'));v=copy.deepcopy(original)
            values=np.fromstring(v.findtext('pose'),sep=' ');values[:3]-=anchor
            v.find('pose').text=' '.join(map(str,values));link.append(v)
    return ET.tostring(sdf,encoding='unicode')


def main():
    assert os.environ.get('ROS_DOMAIN_ID') not in (None,'','0')
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,default=ROOT/'artifacts/factory_perception/live_memory')
    out=parser.parse_args().output.resolve();out.mkdir(parents=True,exist_ok=True)
    world=out/'camera.world';camera_world(world)
    tree=ET.parse(world);w=tree.find('world')
    # A measured background inside the camera's 10 m range, so removal can
    # actually be verified by finite depth, rather than assuming no returns free.
    backdrop=ET.fromstring('<model name="memory_depth_backdrop"><static>true</static><pose>0 -10 1.2 0 0 0</pose><link name="wall"><visual name="wall"><geometry><box><size>4 .1 2.4</size></box></geometry><material><ambient>.2 .25 .3 1</ambient><diffuse>.2 .25 .3 1</diffuse></material></visual></link></model>')
    w.append(backdrop);tree.write(world,encoding='utf-8',xml_declaration=True)
    labels=SceneLabels(SOURCE);visuals=tree.findall("world/model[@name='navigation_lab_dynamic']/link/visual")
    groups={label:next(g for g in labels.groups if g['label']==label and
        (label!='goods' or g['id'].startswith('Loose_box_'))) for label in ('goods','drum','pallet','board')}
    env=dict(os.environ,GAZEBO_MASTER_URI='http://127.0.0.1:11516',GAZEBO_IP='127.0.0.1',GAZEBO_MODEL_DATABASE_URI='',
        GAZEBO_MODEL_PATH=str(SOURCE.parent)+os.pathsep+os.environ.get('GAZEBO_MODEL_PATH',''),ROS_LOG_DIR=str(out/'ros'))
    log=(out/'launch.log').open('w');processes=[]
    def launch(command,extra=None):
        p=subprocess.Popen(command,env=dict(env,**(extra or {})),stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
        processes.append(p)
    launch(['ros2','launch','gazebo_ros','gazebo.launch.py','world:='+str(world),'gui:=false'])
    rclpy.init();node=Node('factory_memory_acceptance',parameter_overrides=[Parameter('use_sim_time',value=True)])
    setter=node.create_client(SetEntityState,'/scene_state/set_entity_state')
    spawn=node.create_client(SpawnEntity,'/spawn_entity');delete=node.create_client(DeleteEntity,'/delete_entity')
    qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
    maps=node.create_publisher(OccupancyGrid,'/map',qos);tf=TransformBroadcaster(node)
    frames=[None];scene=[{}];observations=[];risk=[None];risk_status=[{}];camera_yaw=[math.pi/2]
    node.create_subscription(Image,'/dataset/rgb',lambda m:frames.__setitem__(0,m),qos_profile_sensor_data)
    node.create_subscription(String,'/mts_map/scene',lambda m:scene.__setitem__(0,json.loads(m.data)),qos)
    node.create_subscription(String,'/semantic_vision/observations',lambda m:observations.append(json.loads(m.data)),qos)
    node.create_subscription(OccupancyGrid,'/semantic_risk/grid',lambda m:risk.__setitem__(0,m),qos)
    node.create_subscription(String,'/semantic_risk/status',lambda m:risk_status.__setitem__(0,json.loads(m.data)),qos)
    optical_offset=Rotation.from_euler('xyz',[-math.pi/2,0,-math.pi/2])
    def broadcast():
        msg=TransformStamped();msg.header.stamp=node.get_clock().now().to_msg();msg.header.frame_id='map';msg.child_frame_id='dataset_optical'
        msg.transform.translation.x=0.;msg.transform.translation.y=-16.;msg.transform.translation.z=.45
        q=(Rotation.from_euler('z',camera_yaw[0])*optical_offset).as_quat()
        msg.transform.rotation.x,msg.transform.rotation.y,msg.transform.rotation.z,msg.transform.rotation.w=map(float,q);tf.sendTransform(msg)
    timer=node.create_timer(.03,broadcast)
    def spin(seconds=.1):
        end=time.monotonic()+seconds
        while time.monotonic()<end:
            rclpy.spin_once(node,timeout_sec=.01)
            assert all(p.poll() is None for p in processes),'node exited; inspect launch.log'
    def until(predicate,seconds=25):
        deadline=time.monotonic()+seconds
        while not predicate() and time.monotonic()<deadline:spin()
        assert predicate(),str(scene[0].get('entities',[]))+'\n'+str(observations[-1:])[:1500]
    def call(client,request):
        f=client.call_async(request);until(f.done,8);r=f.result();assert r.success,str(r);return r
    def look(yaw):
        req=SetEntityState.Request();req.state.name='dataset_camera';req.state.reference_frame='world'
        p=req.state.pose.position;p.x,p.y,p.z=0.,-16.,.45
        req.state.pose.orientation.z=math.sin(yaw/2);req.state.pose.orientation.w=math.cos(yaw/2)
        call(setter,req);camera_yaw[0]=yaw;spin(.6)
    def get_track(key):return next((e for e in scene[0].get('entities',[]) if e['id']==key),None)
    def risk_at(point):
        grid=risk[0];row=int((point[1]-grid.info.origin.position.y)/grid.info.resolution)
        col=int((point[0]-grid.info.origin.position.x)/grid.info.resolution)
        return grid.data[row*grid.info.width+col]
    started=time.monotonic();report=dict(passed=False,scope='actual rendered props and depth, trained detector, calibrated fixed camera, MTS/risk nodes; no robot motion',classes={})
    try:
        until(lambda:setter.service_is_ready() and spawn.service_is_ready() and delete.service_is_ready() and frames[0],60)
        look(math.pi/2)
        bundle=ROOT/'src/rm_bnrobot_nav/maps/map_fire/mts/bundle_factory_v3'
        manifest=json.loads((bundle/'manifest.json').read_text());map_id=manifest['map_id']
        with np.load(bundle/'metric.npz',allow_pickle=False) as raw:
            data=raw['data'];origin=raw['origin'];resolution=float(raw['resolution'])
        grid=OccupancyGrid();grid.header.frame_id='map';grid.info.width=data.shape[1];grid.info.height=data.shape[0]
        grid.info.resolution=resolution;grid.info.origin.position.x=float(origin[0]);grid.info.origin.position.y=float(origin[1]);grid.info.origin.orientation.w=1.;grid.data=data.ravel().tolist();maps.publish(grid)
        base=['--ros-args','-p','use_sim_time:=true','-p','map_id:='+map_id]
        model=ROOT/'src/rm_visual_perception/models/factory_six_class_v1.pt'
        remaps=['/camera/color/image_raw:=/dataset/rgb','/camera/depth/image_raw:=/dataset/depth','/camera/color/camera_info:=/dataset/info','/camera/depth/camera_info:=/dataset/depth_info']
        command=[str(ROOT/'.venv-vision/bin/python'),str(ROOT/'src/rm_visual_perception/scripts/rgbd_observer')]+base+[
            '-p','detector:=yolo','-p','model_path:='+str(model),'-p','confidence:=0.5','-p','process_period_s:=0.1']
        for remap in remaps:command+=['-r',remap]
        launch(command,{'PYTHONPATH':str(ROOT/'.venv-vision/lib/python3.10/site-packages')+os.pathsep+os.environ['PYTHONPATH'],
            'YOLO_CONFIG_DIR':str(out/'yolo'),'MPLCONFIGDIR':'/tmp/factory_memory_matplotlib'})
        launch(['ros2','run','rm_mts_map','mts_map_node']+base+['-p','bundle:='+str(bundle),'-p','enable_online_semantics:=true','-p','state_path:='+str(out/'closures.json')])
        launch(['ros2','run','rm_semantic_navigation','semantic_risk_node']+base+['-p','scene_topic:=/mts_map/scene','-p','mts_bundle:='+str(bundle),'-p','padding_m:=0.45'])
        until(lambda:scene[0].get('perception_ready') and risk_status[0].get('ready'),65)
        for label,group in groups.items():
            req=SpawnEntity.Request();req.name='memory_probe';req.xml=probe_xml(group,visuals)
            req.initial_pose.position.x=0.;req.initial_pose.position.y=-13.;req.initial_pose.orientation.w=1.
            call(spawn,req)
            def target():
                return next((e for e in scene[0].get('entities',[]) if e['label']==label and e.get('visible') and
                    math.dist(e['pose']['position'][:2],[0.,-13.])<1. and len(e.get('surface_samples_map',[]))>=6),None)
            until(target,30);record=copy.deepcopy(target());key=record['id'];point=record['pose']['position'][:2]
            cv2.imwrite(str(out/(label+'_occupied.jpg')),decode_image(frames[0]));until(lambda:risk_at(point)==100,5)
            look(-math.pi/2);spin(2.)
            retained=get_track(key);assert retained and not retained['visible'];last=retained['observed_at']
            req=DeleteEntity.Request();req.name='memory_probe';call(delete,req);spin(2.)
            retained=get_track(key);assert retained and not retained['visible'] and retained['observed_at']==last
            assert risk_at(point)==100,'out-of-view deletion must not clear semantic risk'
            report['classes'][label]=dict(track_id=key,last_observed_at=last,retained_while_offscreen=True,
                sample_count=len(record['surface_samples_map']),before_remove_position=point)
            look(math.pi/2)
            until(lambda:get_track(key) is None,20)
            until(lambda:risk_at(point)<100,8)
            cv2.imwrite(str(out/(label+'_empty.jpg')),decode_image(frames[0]))
            log_record=next((c for c in scene[0].get('cleared_objects',[]) if c['id']==key),None)
            assert log_record,scene[0].keys()
            report['classes'][label].update(cleared=log_record,risk_after_clear=risk_at(point))
            print(json.dumps(dict(label=label,passed=True,**report['classes'][label])),flush=True)
        report['passed']=True
    finally:
        report.update(elapsed_s=time.monotonic()-started,final_risk_status=risk_status[0])
        (out/'result.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
        (out/'observations.json').write_text(json.dumps(observations,ensure_ascii=False,indent=2)+'\n')
        (out/'last_scene.json').write_text(json.dumps(scene[0],ensure_ascii=False,indent=2)+'\n')
        if frames[0]:cv2.imwrite(str(out/'last_camera.jpg'),decode_image(frames[0]))
        for p in reversed(processes):
            if p.poll() is None:os.killpg(p.pid,signal.SIGINT)
        for p in reversed(processes):
            try:p.wait(timeout=12)
            except subprocess.TimeoutExpired:os.killpg(p.pid,signal.SIGKILL);p.wait()
        log.close();node.destroy_node();rclpy.try_shutdown()
    print(json.dumps(report,ensure_ascii=False,indent=2),flush=True)


if __name__=='__main__':main()
