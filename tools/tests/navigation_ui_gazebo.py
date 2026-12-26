#!/usr/bin/python3
"""Render the actual workstation with live Gazebo RGB-D and MTS, then navigate.

No synthetic images, detection fixtures, or simulator truth are sent to the UI.
Run through run_system_ros.sh with QT_QPA_PLATFORM=offscreen in an unused domain.
"""
import importlib.util
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time
from PyQt5 import QtWidgets as W
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter

ROOT=Path(__file__).resolve().parents[2]

def main():
    assert os.environ.get('ROS_DOMAIN_ID') not in ('','0',None)
    out=ROOT/'artifacts/navigation_workstation';out.mkdir(parents=True,exist_ok=True)
    rclpy.init();app=W.QApplication([])
    spec=importlib.util.spec_from_file_location('nav_ui',ROOT/'src/rm_bnrobot_function/src/nav_client_ui.py')
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    node=Node('workstation_live_validation',parameter_overrides=[Parameter('use_sim_time',value=True),
        Parameter('patrol_file',value=str(ROOT/'src/rm_bnrobot_nav/maps/map_fire/patrol_formal.yaml'))])
    ui=module.NavigationConsole(node);ui.show()
    env=dict(os.environ,GAZEBO_MASTER_URI='http://127.0.0.1:11504',GAZEBO_IP='127.0.0.1',
             GAZEBO_MODEL_DATABASE_URI='',ROS_LOG_DIR=str(out/'ros'))
    log=(out/'launch.log').open('w')
    process=subprocess.Popen(['ros2','launch',str(ROOT/'src/rm_bnrobot_nav/maps/map_fire/navigation_mts.launch.py'),
        'gui:=false','use_rviz:=false','use_ui:=false','initial_pose_x:=0.',
        'initial_pose_y:=1.','initial_pose_yaw:='+str(math.pi/2),
        'state_path:='+str(out/'closures.json')],env=env,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
    started=time.monotonic();report={'passed':False};labels=set();frames=set();max_gap=0.;last_pump=time.monotonic()
    def pump(seconds=.1):
        nonlocal max_gap,last_pump
        end=time.monotonic()+seconds
        while time.monotonic()<end:
            app.processEvents();current=time.monotonic();max_gap=max(max_gap,current-last_pump);last_pump=current
            assert process.poll() is None,'ROS launch exited'
            if ui.camera_view.stamp is not None:frames.add(ui.camera_view.stamp)
            if ui.semantic_scene:
                labels.update(e['label'] for e in ui.semantic_scene['entities'] if e.get('dynamic'))
            time.sleep(.005)
    def until(predicate,seconds):
        end=time.monotonic()+seconds
        while not predicate() and time.monotonic()<end:pump()
        assert predicate(),ui.log.toPlainText()+'\n'+ui.semantic_label.text()
    try:
        until(lambda:ui.semantic_scene and ui.map_view.has_map and
              not ui.camera_view.image.isNull() and ui.last_status and 'fire' in labels,90)
        pump(3);ui.map_view.fit_map();app.processEvents()
        ui.grab().save(str(out/'live_fire.png'))
        assert len(ui.map_view.layers['regions'])>=30
        assert any(e.get('label')=='fire_hazard' for e in ui.semantic_scene['regions'])
        assert any(ui.objects.item(row,0).text().startswith('火源') for row in range(ui.objects.rowCount()))
        report['initial_camera_size']=[ui.camera_view.image.width(),ui.camera_view.image.height()]
        report['semantic_map_id']=ui.semantic_scene['map_id']
        report['region_graphics']=len(ui.map_view.layers['regions'])
        # The same public UI operations a user performs; draft map click then Start.
        ui.mode.setCurrentIndex(ui.mode.findData('manual'));ui.table.setRowCount(0)
        ui.add_point(values=('inspection',0.,1.,0.));ui.map_selected(0.,8.8)
        assert not ui.busy and not ui.applied
        ui.control('start')
        until(lambda:ui.last_client_state and ui.last_client_state[1]=='executing',30)
        until(lambda:bool(ui.map_view.layers['path']),10)
        ui.grab().save(str(out/'live_navigation.png'))
        until(lambda:ui.last_client_state and ui.last_client_state[1]=='complete',110)
        pump(2);ui.map_view.fit_map();app.processEvents();ui.grab().save(str(out/'live_arrived.png'))
        assert ui.camera_view.received>0 and time.monotonic()-ui.camera_view.received<1.5
        assert len(frames)>20
        assert max_gap<1.,f'Qt event loop blocked {max_gap}s'
        report.update(passed=True,labels_seen=sorted(labels),unique_camera_frames=len(frames),
            max_event_gap_s=max_gap,elapsed_s=time.monotonic()-started,
            final_state=list(ui.last_client_state),semantic_label=ui.semantic_label.text())
        print(json.dumps(report,ensure_ascii=False,indent=2),flush=True)
    finally:
        report.update(log=ui.log.toPlainText(),labels_seen=sorted(labels),unique_camera_frames=len(frames),max_event_gap_s=max_gap)
        (out/'result.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
        ui.close()
        if process.poll() is None:os.killpg(process.pid,signal.SIGINT)
        try:process.wait(timeout=12)
        except subprocess.TimeoutExpired:os.killpg(process.pid,signal.SIGKILL);process.wait()
        log.close();node.destroy_node();rclpy.try_shutdown()

if __name__=='__main__':main()
