#!/usr/bin/python3
"""Verify actual Mid-360 rays render in an isolated Gazebo GUI and save its window."""
import json
import os
from pathlib import Path
import re
import signal
import subprocess
import time
import numpy as np
from PyQt5 import QtGui
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from livox_ros_driver2.msg import CustomMsg

ROOT=Path(__file__).resolve().parents[2]

def main():
    assert os.environ.get('ROS_DOMAIN_ID') not in (None,'','0')
    out=ROOT/'artifacts/livox_ray_visual';out.mkdir(parents=True,exist_ok=True)
    world=out/'visual.world'
    world.write_text('''<sdf version="1.6"><world name="livox_visual_test">
      <physics type="ode"><max_step_size>0.001</max_step_size><real_time_update_rate>1000</real_time_update_rate></physics>
      <scene><ambient>0.6 0.6 0.6 1</ambient><shadows>false</shadows></scene>
      <light name="sun" type="directional"><direction>-0.5 0.3 -1</direction><diffuse>0.8 0.8 0.8 1</diffuse></light>
      <gui><camera name="user_camera"><pose>4 -5 3 0 0.43 2.245</pose><view_controller>orbit</view_controller></camera></gui>
      <model name="ground"><static>true</static><link name="plane">
        <collision name="plane"><geometry><plane><normal>0 0 1</normal><size>30 30</size></plane></geometry></collision>
        <visual name="plane"><geometry><plane><normal>0 0 1</normal><size>30 30</size></plane></geometry><material><ambient>0.4 0.4 0.4 1</ambient></material></visual>
      </link></model>
      <model name="wall"><static>true</static><pose>4 0 1 0 0 0</pose><link name="wall">
        <collision name="wall"><geometry><box><size>0.2 8 2</size></box></geometry></collision>
        <visual name="wall"><geometry><box><size>0.2 8 2</size></box></geometry></visual>
      </link></model></world></sdf>''')
    env=dict(os.environ,GAZEBO_MASTER_URI='http://127.0.0.1:11565',GAZEBO_IP='127.0.0.1',
             GAZEBO_MODEL_DATABASE_URI='',ROS_LOG_DIR=str(out/'ros'))
    log=(out/'launch.log').open('w')
    command=['ros2','launch','rm_bnrobot_sim','gazebo_sim.launch.py','gui:=true',
             'enable_semantic_ground_truth:=false','world:='+str(world),
             'initial_pose_x:=0.','initial_pose_y:=0.']
    rclpy.init();node=Node('livox_visual_acceptance');clouds=[]
    node.create_subscription(CustomMsg,'/livox/lidar',clouds.append,qos_profile_sensor_data)
    app=QtGui.QGuiApplication([])
    process=subprocess.Popen(command,env=env,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
    report=dict(passed=False)
    try:
        deadline=time.monotonic()+60;rendered=False
        while time.monotonic()<deadline:
            assert process.poll() is None,'test launch exited'
            rclpy.spin_once(node,timeout_sec=.05);app.processEvents()
            text=(out/'launch.log').read_text(errors='replace')
            client_log=Path.home()/'.gazebo/client-11565/default.log'
            if client_log.exists():text+='\n'+client_log.read_text(errors='replace')
            rendered='Livox actual ray visualization:' in text
            if rendered and len(clouds)>2:break
        assert rendered,'GUI did not render Livox rays; inspect launch.log'
        assert clouds,'actual Livox sensor did not publish'
        match=re.search(r'\[gzclient-\d+\]: process started with pid \[(\d+)\]',text)
        assert match,'gzclient PID missing'
        client_pid=int(match.group(1));window=None
        time.sleep(.5)
        tree=subprocess.check_output(['xwininfo','-root','-tree'],text=True,env=env)
        for line in tree.splitlines():
            if 'Gazebo' not in line:continue
            identity=re.search(r'0x[0-9a-fA-F]+',line)
            if not identity:continue
            wid=identity.group(0)
            prop=subprocess.check_output(['xprop','-id',wid,'_NET_WM_PID'],text=True,env=env)
            if re.search(r'=\s*'+str(client_pid)+r'\b',prop):window=int(wid,16);break
        assert window,'test Gazebo window not found'
        pixmap=app.primaryScreen().grabWindow(window)
        assert not pixmap.isNull();pixmap.save(str(out/'gazebo_rays.png'))
        image=pixmap.toImage().convertToFormat(QtGui.QImage.Format_RGBA8888)
        data=image.bits();data.setsize(image.byteCount())
        pixels=np.frombuffer(data,dtype=np.uint8).reshape(image.height(),image.bytesPerLine())[:,:image.width()*4].reshape(-1,4)
        green=int(np.sum((pixels[:,1]>100)&(pixels[:,1]>pixels[:,0]*1.5)&(pixels[:,1]>pixels[:,2]*1.5)))
        assert green>100,'rendered window has no visible green rays'
        points=np.asarray([[p.x,p.y,p.z] for p in clouds[-1].points]);valid=points[np.linalg.norm(points,axis=1)>.1]
        assert len(valid)>50 and np.std(valid[:,2])>.01
        report.update(passed=True,green_pixels=green,cloud_frames=len(clouds),
                      last_cloud_points=len(points),valid_returns=len(valid),
                      rendered_rays=int(re.search(r'visualization: (\d+) rays',text).group(1)))
        print(json.dumps(report),flush=True)
    finally:
        (out/'result.json').write_text(json.dumps(report,indent=2)+'\n')
        client_log=Path.home()/'.gazebo/client-11565/default.log'
        if client_log.exists():(out/'client.log').write_text(client_log.read_text(errors='replace'))
        if process.poll() is None:os.killpg(process.pid,signal.SIGINT)
        try:process.wait(timeout=12)
        except subprocess.TimeoutExpired:os.killpg(process.pid,signal.SIGKILL);process.wait()
        log.close();node.destroy_node();rclpy.try_shutdown()

if __name__=='__main__':main()
