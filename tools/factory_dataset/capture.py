#!/usr/bin/python3
"""Offline six-class labels from authored geometry and rendered RGB-D.

Uses simulator truth solely to label an isolated dataset, never as live
detector input. A distinct random viewpoint belongs to exactly one split.
"""
import argparse
from collections import Counter,deque
import importlib.util
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time
import xml.etree.ElementTree as ET
import cv2
import numpy as np
from scipy.ndimage import distance_transform_edt
from scipy.spatial.transform import Rotation
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from gazebo_msgs.srv import SetEntityState,GetEntityState
from sensor_msgs.msg import Image,CameraInfo
from rm_visual_perception.core import decode_image,stamp_seconds
from geometry import SceneLabels,CLASSES

ROOT=Path(__file__).resolve().parents[2]
SOURCE=ROOT/'src/rm_bnrobot_nav/maps/map_fire/navigation_scene/navigation_lab_dynamic'


def camera_world(path):
    root=ET.parse(SOURCE/'navigation_classic.world').getroot();world=root.find('world')
    model=ET.SubElement(world,'model',name='dataset_camera');ET.SubElement(model,'static').text='true'
    ET.SubElement(model,'pose').text='0 0 0.45 0 0 0';link=ET.SubElement(model,'link',name='camera_link')
    sensors=ET.parse(ROOT/'src/rm_bnrobot_sim/urdf/bngu_sentinel/plugins/gazebo_sensor_plugin.xacro').getroot()
    sensor=next(e for e in sensors.iter('sensor') if e.get('name')=='semantic_camera')
    sensor=ET.fromstring(ET.tostring(sensor));plugin=sensor.find('plugin');plugin.find('frame_name').text='dataset_optical'
    ros=plugin.find('ros');ros.find('namespace').text='/dataset'
    names={'camera/color/image_raw':'rgb','camera/color/camera_info':'info',
           'camera/depth/image_raw':'depth','camera/depth/camera_info':'depth_info','camera/depth/points':'points'}
    for remap in ros.findall('remapping'):
        a,b=remap.text.split(':=');remap.text=a+':='+names[b]
    link.append(sensor);ET.ElementTree(root).write(path,encoding='utf-8',xml_declaration=True)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True);parser.add_argument('--frames',type=int,default=330)
    parser.add_argument('--seed',type=int,default=20261028);parser.add_argument('--port',type=int,default=11510)
    args=parser.parse_args();assert os.environ.get('ROS_DOMAIN_ID') not in (None,'','0')
    args.output=args.output.resolve();args.output.mkdir(parents=True,exist_ok=False)
    for name in ('images','depth','masks','labels','review'):(args.output/name).mkdir()
    world=args.output/'capture.world';camera_world(world);labels=SceneLabels(SOURCE)
    spec=importlib.util.spec_from_file_location('prior_rebuild',ROOT/'src/rm_bnrobot_nav/maps/map_fire/rebuild.py')
    rebuild=importlib.util.module_from_spec(spec);spec.loader.exec_module(rebuild)
    clearance=distance_transform_edt(~rebuild.raster(labels.source['obstacles']))*.05
    rng=np.random.default_rng(args.seed)
    env=dict(os.environ,GAZEBO_MASTER_URI=f'http://127.0.0.1:{args.port}',GAZEBO_IP='127.0.0.1',GAZEBO_MODEL_DATABASE_URI='',
        GAZEBO_MODEL_PATH=str(SOURCE.parent)+os.pathsep+os.environ.get('GAZEBO_MODEL_PATH',''),ROS_LOG_DIR=str(args.output/'ros'))
    log=(args.output/'capture.log').open('w')
    process=subprocess.Popen(['ros2','launch','gazebo_ros','gazebo.launch.py','world:='+str(world),'gui:=false','verbose:=true'],
        env=env,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
    rclpy.init();node=Node('factory_dataset_capture',parameter_overrides=[Parameter('use_sim_time',value=True)])
    frames={'rgb':deque(maxlen=8),'depth':deque(maxlen=8)};calibration=[None]
    for key,topic in [('rgb','/dataset/rgb'),('depth','/dataset/depth')]:
        node.create_subscription(Image,topic,lambda msg,k=key:frames[k].append(msg),qos_profile_sensor_data)
    node.create_subscription(CameraInfo,'/dataset/info',lambda msg:calibration.__setitem__(0,msg),qos_profile_sensor_data)
    setter=node.create_client(SetEntityState,'/scene_state/set_entity_state')
    getter=node.create_client(GetEntityState,'/scene_state/get_entity_state')
    manifest=dict(schema_version='1.0',annotation_status='simulator_geometry_depth_verified',classes=list(CLASSES),
        source='isolated_original_factory_renderer_no_detector_labels',seed=args.seed,
        split_protocol='distinct random viewpoints; same factory/assets across splits; not a real-world benchmark',frames=[],
        instances={str(g['instance_id']):dict(id=g['id'],label=g['label']) for g in labels.groups})
    optical_offset=Rotation.from_euler('xyz',[-math.pi/2,0,-math.pi/2]).as_matrix()
    def spin(seconds=.05):
        end=time.monotonic()+seconds
        while time.monotonic()<end:
            rclpy.spin_once(node,timeout_sec=.02)
            assert process.poll() is None,'renderer exited; inspect capture.log'
    def wait_future(future,seconds=8):
        end=time.monotonic()+seconds
        while not future.done() and time.monotonic()<end:spin()
        assert future.done(),'Gazebo state service timeout'
        result=future.result();assert result.success,'Gazebo state request rejected';return result
    def set_pose(name,t,yaw):
        request=SetEntityState.Request();request.state.name=name;request.state.reference_frame='world'
        p=request.state.pose.position;p.x,p.y,p.z=map(float,t)
        q=request.state.pose.orientation;q.z=float(math.sin(yaw/2));q.w=float(math.cos(yaw/2))
        wait_future(setter.call_async(request))
    def camera_pose(t,yaw):
        set_pose('dataset_camera',t,yaw)
        request=GetEntityState.Request();request.name='dataset_camera';request.reference_frame='world'
        response=wait_future(getter.call_async(request));p=response.state.pose.position;q=response.state.pose.orientation
        return np.array([p.x,p.y,p.z]),Rotation.from_quat([q.x,q.y,q.z,q.w]).as_matrix()@optical_offset
    def fresh_pair(after):
        end=time.monotonic()+8
        while time.monotonic()<end:
            spin()
            for depth in reversed(frames['depth']):
                if stamp_seconds(depth.header.stamp)<=after+.22:continue
                for rgb in reversed(frames['rgb']):
                    if abs(stamp_seconds(rgb.header.stamp)-stamp_seconds(depth.header.stamp))<.015:return rgb,depth
        raise TimeoutError('no registered RGB-D after camera move')
    try:
        deadline=time.monotonic()+55
        while not (setter.service_is_ready() and getter.service_is_ready() and calibration[0]) and time.monotonic()<deadline:spin()
        assert setter.service_is_ready() and calibration[0],'renderer camera/state services not ready'
        k=np.asarray(calibration[0].k).reshape(3,3)
        by_class={label:[g for g in labels.groups if g['label']==label] for label in CLASSES};counts=Counter()
        split_rng=np.random.default_rng(args.seed+1)
        splits={label:split_rng.permutation(['train']*7+['val']+['test']*2).tolist() for label in CLASSES}
        for i in range(args.frames):
            desired=CLASSES[i%6]
            if i%6==1:
                for person in labels.source['people']:
                    a,b=np.asarray(person['path'][0]),np.asarray(person['path'][1]);alpha=rng.uniform(.05,.95)
                    xy=a+alpha*(b-a);yaw=math.atan2(*(b-a)[::-1])+float(rng.choice([0,math.pi]))
                    set_pose(person['model'],[*xy,0.],yaw)
                    labels.set_person_pose(person['model'],np.array([*xy,0.]),Rotation.from_euler('z',yaw).as_matrix())
            for attempt in range(8):
                group=by_class[desired][int(rng.integers(len(by_class[desired])))];low,high=labels.bounds(group);target=(low+high)/2
                for _ in range(100):
                    angle=rng.uniform(-math.pi,math.pi)
                    distance=rng.uniform(3.2,6.5) if desired in ('fire','person') else rng.uniform(1.7,4.5)
                    xy=target[:2]+distance*np.array([math.cos(angle),math.sin(angle)])
                    col,row=np.floor((xy+20)/.05).astype(int)
                    if 1<=row<799 and 1<=col<799 and clearance[row,col]>.38:break
                else:continue
                yaw=math.atan2(target[1]-xy[1],target[0]-xy[0])+rng.uniform(-.14,.14)
                if i%11==10:yaw+=math.pi
                t,optical_r=camera_pose([*xy,.45],yaw);moved=node.get_clock().now().nanoseconds*1e-9
                rgb,depth_msg=fresh_pair(moved);rgb_image=decode_image(rgb);depth=decode_image(depth_msg)
                annotations,mask=labels.annotate(depth,k,t,optical_r)
                if any(a['label']==desired for a in annotations) or attempt==7 or i%11==10:break
            else:raise RuntimeError('could not sample camera pose')
            split=splits[desired][(i//6)%10]
            stem=f'view_{i:04d}';image_path='images/'+stem+'.png';depth_path='depth/'+stem+'.npy'
            assert cv2.imwrite(str(args.output/image_path),rgb_image)
            np.save(args.output/depth_path,depth,allow_pickle=False);cv2.imwrite(str(args.output/'masks'/f'{stem}.png'),mask)
            yolo=[]
            for ann in annotations:
                x,y,w,h=ann['bbox_xywh'];cid=CLASSES.index(ann['label'])
                yolo.append(f'{cid} {(x+w/2)/rgb.width:.8f} {(y+h/2)/rgb.height:.8f} {w/rgb.width:.8f} {h/rgb.height:.8f}')
                counts[(split,ann['label'])]+=1
            (args.output/'labels'/f'{stem}.txt').write_text('\n'.join(yolo)+('\n' if yolo else ''))
            manifest['frames'].append(dict(id=stem,capture_group=stem,split=split,image=image_path,depth_npy=depth_path,
                instance_mask='masks/'+stem+'.png',annotations=annotations,intrinsics=k.tolist(),camera_world_translation=t.tolist(),
                optical_to_world_rotation=optical_r.tolist(),stamp=stamp_seconds(depth_msg.header.stamp),desired_class=desired))
            (args.output/'manifest.json').write_text(json.dumps(manifest,ensure_ascii=False,indent=2)+'\n')
            if i%10==0:print(f'CAPTURE {i+1}/{args.frames} '+str(dict(counts)),flush=True)
        for split in ('train','val','test'):
            (args.output/f'{split}.txt').write_text('\n'.join(str(args.output/f['image']) for f in manifest['frames'] if f['split']==split)+'\n')
        import yaml
        (args.output/'data.yaml').write_text(yaml.safe_dump(dict(path=str(args.output),train='train.txt',val='val.txt',test='test.txt',names=dict(enumerate(CLASSES))),sort_keys=False))
        report=dict(frames=len(manifest['frames']),counts={split:{label:counts[(split,label)] for label in CLASSES} for split in ('train','val','test')},dataset=str(args.output),annotation_status=manifest['annotation_status'])
        (args.output/'capture_summary.json').write_text(json.dumps(report,indent=2)+'\n');print(json.dumps(report),flush=True)
    finally:
        if process.poll() is None:os.killpg(process.pid,signal.SIGINT)
        try:process.wait(timeout=12)
        except subprocess.TimeoutExpired:os.killpg(process.pid,signal.SIGKILL);process.wait()
        log.close();node.destroy_node();rclpy.try_shutdown()

if __name__=='__main__':main()
