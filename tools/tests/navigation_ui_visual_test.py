#!/usr/bin/python3
"""Qt display contract: pixel formats, semantic lifetime, map geometry and layers.

Uses explicitly synthetic ROS messages, never injects fixtures into a running stack.
"""
import importlib.util
import json
import math
import os
import time
from pathlib import Path
from PyQt5 import QtWidgets as W, QtGui, QtCore
import rclpy
from rclpy.node import Node
from nav_msgs.msg import OccupancyGrid, Path as NavPath
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import Image
from std_msgs.msg import String

ROOT=Path(__file__).resolve().parents[2]

def main():
    assert os.environ.get('ROS_DOMAIN_ID')
    rclpy.init();app=W.QApplication([])
    spec=importlib.util.spec_from_file_location('nav_ui',ROOT/'src/rm_bnrobot_function/src/nav_client_ui.py')
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    node=Node('ui_visual_contract');ui=module.NavigationConsole(node);ui.show();app.processEvents()
    checks=[]
    try:
        grid=OccupancyGrid();grid.header.frame_id='map';grid.info.width=100;grid.info.height=80
        grid.info.resolution=.1;grid.info.origin.position.x=-4.;grid.info.origin.position.y=-3.
        angle=.4;grid.info.origin.orientation.z=math.sin(angle/2);grid.info.origin.orientation.w=math.cos(angle/2)
        grid.data=[0]*8000;grid.data[20*100+30]=100;ui.receive_map(grid)
        x=-4+math.cos(angle)*3.05-math.sin(angle)*2.05
        y=-3+math.sin(angle)*3.05+math.cos(angle)*2.05
        assert ui.map_view.value_at(x,y)==100
        point=ui.map_view.map_item.mapFromScene(QtCore.QPointF(x,-y))
        assert abs(point.x()-30.5)<.001 and abs(point.y()-59.5)<.001
        ui.table.setRowCount(0);ui.add_point(values=('inspection',0,0,0));ui.map_selected(x,y)
        assert abs(ui.points()[0][1]-x)<.001
        checks.append('rotated occupancy map and map selection use the same coordinates')
        # BGR + padded rows, owned QImage data, RGBA, mono; invalid data cannot crash Qt.
        image=Image();image.width=2;image.height=2;image.encoding='bgr8';image.step=8
        image.data=[0,0,255,0,255,0,99,99,255,0,0,255,255,255,99,99]
        ui.camera_view.accept(image,time.monotonic())
        assert ui.camera_view.image.pixelColor(0,0)==QtGui.QColor('red')
        assert ui.camera_view.image.pixelColor(0,1)==QtGui.QColor('blue')
        image.data=[0]*16
        assert ui.camera_view.image.pixelColor(0,0)==QtGui.QColor('red')
        image.width=1;image.height=1;image.encoding='rgba8';image.step=4;image.data=[7,13,21,255]
        ui.camera_view.accept(image,time.monotonic());assert ui.camera_view.image.pixelColor(0,0).red()==7
        image.encoding='mono8';image.step=1;image.data=[89];ui.camera_view.accept(image,time.monotonic())
        assert ui.camera_view.image.pixelColor(0,0).red()==89
        image.data=[];ui.camera_view.accept(image,time.monotonic());assert ui.camera_view.error
        checks.append('padded BGR, RGBA, mono, buffer ownership and truncated image handling')
        now=node.get_clock().now().nanoseconds*1e-9
        scene=dict(frame_id='map',map_id='fixture',source_session='one',map_version={'revision':'one'},
            stamp={'sec':int(now),'nanosec':int((now%1)*1e9)},alignment={'valid':True},regions=[
                dict(id='workshop',label='车间',polygon=[[-3,-2],[3,-2],[3,2],[-3,2]],dynamic=False),
                dict(id='hazard_fire1',label='fire_hazard',polygon=[[-1,-1],[1,-1],[1,1],[-1,1]],dynamic=True)],
            entities=[dict(id=k,label=label,pose={'position':[i-1,0,0]},visible=True,dynamic=True,
                      observed_at=now,ttl_s=1.) for i,(k,label) in enumerate([('fire1','fire'),('person1','person'),('box1','goods')])])
        ui.receive_scene(String(data=json.dumps(scene)));assert ui.objects.rowCount()==3
        assert len(ui.map_view.layers['regions'])==2 and len(ui.map_view.layers['entities'])==4
        ui.map_view.set_layer('entities',False);assert all(not i.isVisible() for i in ui.map_view.layers['entities'])
        scene['entities'][1]['pose']['position'][0]=2.;ui.receive_scene(String(data=json.dumps(scene)))
        assert all(not i.isVisible() for i in ui.map_view.layers['entities']);ui.map_view.set_layer('entities',True)
        navpath=NavPath();navpath.header.frame_id='map';p=PoseStamped();p.pose.position.x=1.;navpath.poses=[p];ui.receive_path(navpath)
        ui.changed();assert len(ui.map_view.layers['path'])==1 and ui.map_view.layers['entities']
        checks.append('three semantic classes, moving positions and independent persistent layer toggles')
        label_rects=[pin.label_rect().translated(QtCore.QPointF(ui.map_view.mapFromScene(pin.pos())))
                     for pin in ui.map_view.pins]
        assert not any(a.intersects(b) for i,a in enumerate(label_rects) for b in label_rects[i+1:])
        checks.append('nearby target labels avoid one another without moving measured positions')
        # The timer must expire live people/goods even if the source stops publishing.
        time.sleep(1.05);ui.refresh_semantics();assert ui.objects.rowCount()==1
        assert ui.objects.item(0,2).text()=='火源记录'
        assert len(ui.map_view.layers['entities'])==2
        checks.append('expired people/goods disappear; fire retains an explicitly historical marker')
        scene['source_session']='two';scene['entities']=[];scene['regions']=[]
        ui.receive_scene(String(data=json.dumps(scene)));assert ui.objects.rowCount()==0
        assert not ui.map_view.layers['entities'] and not ui.map_view.layers['path']
        scene['alignment']['valid']=False;ui.receive_scene(String(data=json.dumps(scene)))
        assert ui.semantic_scene is None
        checks.append('source restart and invalid alignment clear semantic data and old paths')
        scene['alignment']['valid']=True;ui.receive_scene(String(data=json.dumps(scene)))
        grid.data[0]=100;ui.receive_map(grid);assert ui.semantic_scene is None
        checks.append('occupancy map replacement invalidates old overlays')
        ui.previous_ros=node.get_clock().now().nanoseconds*1e-9+10.;ui.refresh_pose()
        assert ui.camera_view.image.isNull() and ui.semantic_scene is None
        checks.append('ROS clock rollback flushes camera, paths and semantic data')
        # Layout works at the declared minimum, including camera and all task controls.
        ui.resize(1100,760);app.processEvents()
        assert ui.camera_view.height()>=165 and ui.start.isVisible() and ui.table.isVisible()
        assert ui.camera_view.width()>=240 and ui.map_view.height()>160
        checks.append('minimum window layout keeps camera, map and controls usable')
        print(json.dumps({'passed':True,'checks':checks},ensure_ascii=False,indent=2))
    finally:
        ui.close();node.destroy_node();rclpy.try_shutdown()

if __name__=='__main__':main()
