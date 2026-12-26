#!/usr/bin/env python3
"""Qt desktop console for the shared navigation client; never opens CAN hardware."""
import math
import json
import os
import re
import sys
import time
from pathlib import Path
import numpy as np
import yaml
from PyQt5 import QtCore, QtGui, QtWidgets as W
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener
from nav_msgs.msg import OccupancyGrid, Path as NavPath
from sensor_msgs.msg import Image
from std_msgs.msg import Bool,String
from std_srvs.srv import Trigger
from rm_interfaces.msg import Goal, NavigationStatus
from rm_interfaces.srv import ConfigurePatrol
from ament_index_python.packages import get_package_share_directory

# Supports ros2 run, installed copies, and importlib-based integration tests.
sys.path.insert(0, str(Path(__file__).resolve().parent))
from navigation_visuals import build_console_ui, SemanticPin, RegionLabel, polygon_item, interior_label, NAMES, COLORS
from factory_console import FactoryControls


class MapView(W.QGraphicsView):
    selected = QtCore.pyqtSignal(float, float)
    def __init__(self):
        super().__init__();self.setScene(W.QGraphicsScene(self))
        self.setRenderHint(QtGui.QPainter.Antialiasing)
        self.setDragMode(W.QGraphicsView.ScrollHandDrag)
        self.setBackgroundBrush(QtGui.QColor('#e8edef'))
        self.layers={name:[] for name in ('regions','entities','path','coverage')}
        self.layer_visibility={name:True for name in self.layers}
        self.region_signature=None
        self.region_labels=[];self.pins=[];self.auto_fit=True
        self.message=None;self.map_item = None;self.overlays=[];self.robot=None;self.has_map=False
    def wheelEvent(self,event):
        self.auto_fit=False
        self.setTransformationAnchor(W.QGraphicsView.AnchorUnderMouse)
        scale=1.15 if event.angleDelta().y()>0 else 1/1.15;self.scale(scale,scale)
    def scale(self,x,y):
        self.auto_fit=False;super().scale(x,y);self.arrange_labels()
    def resizeEvent(self,event):
        super().resizeEvent(event)
        if getattr(self,'has_map',False) and self.auto_fit:self.fit_map()
        elif hasattr(self,'pins'):self.arrange_labels()
    def scrollContentsBy(self,dx,dy):
        super().scrollContentsBy(dx,dy)
        if hasattr(self,'pins'):self.arrange_labels()
    def mouseDoubleClickEvent(self,event):
        if self.has_map:
            p=self.mapToScene(event.pos())
            if self.map_item.contains(self.map_item.mapFromScene(p)):self.selected.emit(p.x(),-p.y())
        super().mouseDoubleClickEvent(event)
    def show_map(self,msg):
        if msg.header.frame_id!='map' or msg.info.width==0:return
        self.message=msg
        a=np.asarray(msg.data,dtype=np.int16).reshape(msg.info.height,msg.info.width)
        shade=np.where(a<0,225,np.where(a>=65,67,249)).astype(np.uint8)
        rgb=np.repeat(np.flipud(shade)[:,:,None],3,axis=2).copy()
        image=QtGui.QImage(rgb.data,msg.info.width,msg.info.height,msg.info.width*3,QtGui.QImage.Format_RGB888).copy()
        if self.map_item is None:self.map_item=self.scene().addPixmap(QtGui.QPixmap.fromImage(image))
        else:self.map_item.setPixmap(QtGui.QPixmap.fromImage(image))
        q=msg.info.origin.orientation;yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        transform=QtGui.QTransform();transform.translate(msg.info.origin.position.x,-msg.info.origin.position.y)
        transform.rotate(-math.degrees(yaw));transform.scale(msg.info.resolution,msg.info.resolution)
        transform.translate(0,-msg.info.height);self.map_item.setTransform(transform)
        self.map_item.setZValue(-20)
        # Ignore-transform text has pixel dimensions; keep it from expanding
        # the scene by dozens of map metres and moving the map off centre.
        self.scene().setSceneRect(self.map_item.sceneBoundingRect().adjusted(-.8,-.8,.8,.8))
        if not self.has_map:self.has_map=True;self.fit_map()
    def value_at(self,x,y):
        if self.message is None:return None
        info=self.message.info;q=info.origin.orientation
        yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z));c,s=math.cos(yaw),math.sin(yaw)
        dx=x-info.origin.position.x;dy=y-info.origin.position.y
        col=math.floor((c*dx+s*dy)/info.resolution);row=math.floor((-s*dx+c*dy)/info.resolution)
        if not (0<=row<info.height and 0<=col<info.width):return -1
        return self.message.data[row*info.width+col]
    def fit_map(self):
        if self.map_item:
            self.auto_fit=True
            self.fitInView(self.map_item.sceneBoundingRect().adjusted(-.5,-.5,.5,.5),QtCore.Qt.KeepAspectRatio)
            self.arrange_labels()
    def show_points(self,points,connect=True):
        for item in self.overlays:self.scene().removeItem(item)
        self.overlays=[]
        pen=QtGui.QPen(QtGui.QColor('#6e8a9f'),.045,QtCore.Qt.DashLine)
        for i,(name,x,y,z) in enumerate(points):
            if i and connect:
                prev=points[i-1];self.overlays.append(self.scene().addLine(prev[1],-prev[2],x,-y,pen))
            dot=self.scene().addEllipse(x-.1,-y-.1,.2,.2,pen,QtGui.QBrush(QtGui.QColor('#577d97')))
            text=self.scene().addSimpleText(f'{i+1} {name}');text.setBrush(QtGui.QColor('#3b607b'));text.setFont(QtGui.QFont('DejaVu Sans',10));text.setFlag(W.QGraphicsItem.ItemIgnoresTransformations);text.setPos(x+.13,-y-.13)
            self.overlays.extend([dot,text])
            dot.setZValue(20);text.setZValue(20)
        self.arrange_labels()
    def show_robot(self,x,y,yaw):
        if self.robot:self.scene().removeItem(self.robot)
        polygon=QtGui.QPolygonF([QtCore.QPointF(.32,0),QtCore.QPointF(-.22,-.2),QtCore.QPointF(-.22,.2)])
        self.robot=self.scene().addPolygon(polygon,QtGui.QPen(QtGui.QColor('#1677ff'),.035),QtGui.QBrush(QtGui.QColor('#1677ff')))
        self.robot.setPos(x,-y);self.robot.setRotation(-math.degrees(yaw));self.robot.setZValue(30)

    def clear_layer(self,name):
        if name=='regions':self.region_labels=[]
        if name=='entities':self.pins=[]
        for item in self.layers[name]:self.scene().removeItem(item)
        self.layers[name]=[]

    def add_layer_item(self,name,item):
        self.scene().addItem(item);self.layers[name].append(item)
        item.setVisible(self.layer_visibility[name])

    def set_layer(self,name,visible):
        self.layer_visibility[name]=visible
        for item in self.layers[name]:item.setVisible(visible)
        self.arrange_labels()

    def arrange_labels(self):
        # Resolve labels in screen pixels without moving the measured map positions.
        occupied=[]
        for item in self.overlays:
            if item.flags() & W.QGraphicsItem.ItemIgnoresTransformations:
                pos=QtCore.QPointF(self.mapFromScene(item.pos()))
                occupied.append(item.boundingRect().translated(pos).adjusted(-2,-2,2,2))
        pin_positions=[QtCore.QPointF(self.mapFromScene(p.pos())) for p in self.pins]
        icon_rects=[QtCore.QRectF(p.x()-13,p.y()-13,26,26) for p in pin_positions]
        viewport=QtCore.QRectF(self.viewport().rect()).adjusted(3,3,-3,-3)
        for pin,pos in zip(self.pins,pin_positions):
            candidates=[]
            for x,y in [(16,-11),(16,-39),(16,17),(-96,-11),(-96,-39),(-96,17),(16,-67),(16,45)]:
                rect=QtCore.QRectF(pos.x()+x,pos.y()+y,80,22)
                cost=sum(rect.intersects(other) for other in occupied+icon_rects)*100
                cost+=0 if viewport.contains(rect) else 1000
                candidates.append((cost,x,y,rect))
            _,x,y,rect=min(candidates,key=lambda candidate:candidate[0])
            pin.set_label_offset(x,y)
            if self.layer_visibility['entities']:occupied.append(rect.adjusted(-3,-3,3,3))
        if self.layer_visibility['entities']:occupied.extend(icon_rects)
        for label in self.region_labels:
            pos=QtCore.QPointF(self.mapFromScene(label.pos()))
            rect=label.boundingRect().translated(pos).adjusted(-3,-3,3,3)
            visible=self.layer_visibility['regions'] and not any(rect.intersects(other) for other in occupied)
            label.setVisible(visible)
            if visible:occupied.append(rect)

    def drawForeground(self,painter,rect):
        super().drawForeground(painter,rect)
        if not self.has_map:return
        scale=abs(self.transform().m11())
        if scale<=0:return
        metres=min((1,2,5,10,20),key=lambda m:abs(m*scale-65))
        painter.save();painter.resetTransform()
        painter.setPen(QtGui.QPen(QtGui.QColor('#637987'),1))
        x,y=18,self.viewport().height()-19;length=metres*scale
        painter.drawLine(QtCore.QPointF(x,y),QtCore.QPointF(x+length,y))
        for end in (x,x+length):painter.drawLine(QtCore.QPointF(end,y-4),QtCore.QPointF(end,y+1))
        painter.drawText(QtCore.QPointF(x,y-7),f'{metres} m')
        painter.drawText(QtCore.QRect(self.viewport().width()-42,12,30,24),QtCore.Qt.AlignCenter,'北 ↑')
        painter.restore()

    def clear_semantics(self):
        self.clear_layer('regions');self.clear_layer('entities');self.region_signature=None
        self.entity_signature=None

    def show_regions(self,regions):
        signature=json.dumps(regions,sort_keys=True)
        if signature==self.region_signature:return
        self.region_signature=signature;self.clear_layer('regions')
        for region in regions:
            points=region.get('polygon',[])
            if len(points)<3:continue
            blocked=region.get('traversability')=='blocked'
            item=polygon_item(points,'#ba654e' if blocked else '#879da8')
            item.setZValue(-12);item.setToolTip(region.get('label',region['id']))
            self.add_layer_item('regions',item)
            name=region.get('label',region['id'])
            text=RegionLabel(name)
            text.setPos(interior_label(item.polygon()));text.setZValue(-11)
            self.add_layer_item('regions',text)
            self.region_labels.append(text)
        self.arrange_labels()

    def show_entities(self,entities,hazards):
        signature=json.dumps([entities,hazards],sort_keys=True)
        if getattr(self,'entity_signature',None)==signature:return
        self.entity_signature=signature;self.clear_layer('entities')
        for hazard in hazards:
            item=polygon_item(hazard['polygon'],'#ce5236',.055)
            item.setZValue(-4);item.setToolTip('火灾危险区 · MTS 保留记录')
            self.add_layer_item('entities',item)
        for e in entities:
            text=NAMES[e['kind']]+(' · 记录' if e['retained'] else ' · '+e['id'].split('_')[-1])
            pin=SemanticPin(e['kind'],text,e['retained']);pin.setPos(e['x'],-e['y'])
            pin.setToolTip(f"{NAMES[e['kind']]}  {e['id']}\n({e['x']:.2f}, {e['y']:.2f}) m\n"+
                (('历史火源，保留至解除' if e['kind']=='fire' else '物品记录，等待深度复查') if e['retained'] else '当前观测'))
            self.add_layer_item('entities',pin)
            self.pins.append(pin)
        self.arrange_labels()

    def show_path(self,points):
        self.clear_layer('path')
        if not points:return
        path=QtGui.QPainterPath(QtCore.QPointF(points[0][0],-points[0][1]))
        for x,y in points[1:]:path.lineTo(x,-y)
        item=W.QGraphicsPathItem(path);pen=QtGui.QPen(QtGui.QColor('#2d779d'),2)
        pen.setCosmetic(True);item.setPen(pen);item.setZValue(4)
        self.add_layer_item('path',item)

    def show_coverage(self,coverage,active_region=None):
        signature=json.dumps([coverage,active_region],sort_keys=True)
        if getattr(self,'coverage_signature',None)==signature:return
        self.coverage_signature=signature;self.clear_layer('coverage')
        paths={key:QtGui.QPainterPath() for key in ('seen','partial','pending')}
        for data in coverage.values():
            for cell in data.get('cells',[]):
                x,y=cell['position'];kind='seen' if cell.get('covered') else 'partial' if cell.get('observed_height_samples',0) else 'pending'
                paths[kind].addRect(QtCore.QRectF(x-.18,-y-.18,.36,.36))
        for kind,color in [('seen','#4eaa78'),('partial','#e6b84a'),('pending','#aab4be')]:
            item=W.QGraphicsPathItem(paths[kind]);item.setPen(QtGui.QPen(QtCore.Qt.NoPen))
            fill=QtGui.QColor(color);fill.setAlpha(125);item.setBrush(fill);item.setZValue(-8)
            item.setToolTip({'seen':'检查高度均已观测','partial':'部分检查高度已观测','pending':'待观察／遮挡；尚无覆盖证据'}[kind])
            self.add_layer_item('coverage',item)
        route=coverage.get(active_region,{}).get('planned_views',[])
        for index,view in enumerate(route):
            x,y=view['point'];yaw=view['yaw'];arrow=QtGui.QPainterPath(QtCore.QPointF(x,-y))
            arrow.lineTo(x+.55*math.cos(yaw),-y-.55*math.sin(yaw))
            arrow.addEllipse(QtCore.QRectF(x-.12,-y-.12,.24,.24))
            item=W.QGraphicsPathItem(arrow);pen=QtGui.QPen(QtGui.QColor('#8659a4'),2);pen.setCosmetic(True);item.setPen(pen);item.setZValue(8)
            item.setToolTip(f'观察点 {index+1}，朝向 {math.degrees(yaw):.0f}°；连接路线逐段检查')
            self.add_layer_item('coverage',item)


class NavigationConsole(W.QMainWindow):
    def __init__(self,node):
        super().__init__();self.node=node;self.last_status=0.;self.applied=False;self.busy=False;self.editor_revision=0;self.last_client_state=None
        self.setWindowTitle('巡检工作站');self.resize(1480,980);self.setMinimumSize(1100,760)
        self.semantic_scene=None;self.semantic_wall=0.;self.semantic_key=None
        self.pending_image=None;self.previous_ros=None;self.object_signature=None;self.map_signature=None
        self.detection_images={};self.detection_results={};self.last_detection_wall=0.;self.last_detection_key=None
        self.path_wall=0.
        self.buffer=Buffer();self.listener=TransformListener(self.buffer,node)
        self.clients={name:node.create_client(Trigger,'/navigation/client/'+name) for name in ['start','pause','stop']}
        self.configure=node.create_client(ConfigurePatrol,'/navigation/client/configure')
        self.decision=node.create_client(ConfigurePatrol,'/navigation/decision/configure')
        self.emergency=node.create_publisher(Bool,'/emergency_stop',10)
        self.map_sub=node.create_subscription(OccupancyGrid,'/map',self.receive_map,QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE))
        self.status_sub=node.create_subscription(NavigationStatus,'/navigation/client/status',self.receive_status,10)
        self.mts_status=None;self.mts_status_wall=0.;self.last_mts_note=None
        self.mts_sub=node.create_subscription(String,'/mts_navigation/status',self.receive_mts_status,10)
        self.spin_sub=node.create_subscription(Bool,'/spin_active',lambda m:self.spin_label.setText('受击自旋：执行中' if m.data else '受击自旋：未触发'),10)
        self.build_ui()
        self.factory=FactoryControls(self)
        self.camera_topic=node.declare_parameter('camera_topic','/camera/color/image_raw').value
        self.scene_topic=node.declare_parameter('semantic_scene_topic','/mts_map/scene').value
        self.camera_sub=node.create_subscription(Image,self.camera_topic,self.receive_image,
            QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT))
        self.detection_image_sub=node.create_subscription(Image,'/semantic_vision/detection_image',self.receive_detection_image,2)
        self.detection_sub=node.create_subscription(String,'/semantic_vision/observations',self.receive_detections,
            QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.scene_sub=node.create_subscription(String,self.scene_topic,self.receive_scene,
            QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.path_sub=node.create_subscription(NavPath,'/plan',self.receive_path,1)
        self.camera_timer=QtCore.QTimer(self);self.camera_timer.timeout.connect(self.refresh_camera);self.camera_timer.start(100)
        self.timer=QtCore.QTimer(self);self.timer.timeout.connect(self.tick);self.timer.start(20)
        self.status_timer=QtCore.QTimer(self);self.status_timer.timeout.connect(self.refresh_pose);self.status_timer.start(200)
        default=node.declare_parameter('patrol_file',str(Path(get_package_share_directory('nav_plan'))/'config/patrol/custom_room_test.yaml')).value
        navigation_mode=node.declare_parameter('navigation_mode','prior').value
        if navigation_mode=='explore':
            self.mode.setCurrentIndex(self.mode.findData('explore'));self.file.clear();self.note('无先验地图模式：等待 SLAM 地图，目标由探索器自动生成')
        elif Path(default).is_file():self.load_file(default)
        self.explore_sub=node.create_subscription(String,'/exploration/status',self.receive_exploration,10)
    def build_ui(self):
        build_console_ui(self, MapView)
    def note(self,text):self.log.append(time.strftime('%H:%M:%S')+'  '+text)
    def changed(self,*args):
        if hasattr(self,'factory') and self.factory.switching:return
        self.editor_revision+=1
        self.applied=False
        if hasattr(self,'factory'):self.factory.sync_mode()
        mode=self.mode.currentData();self.table.setEnabled(mode!='explore')
        self.loop.setEnabled(mode=='test');self.wait.setEnabled(mode=='test');self.health.setEnabled(mode=='formal')
        try:self.map_view.show_points([] if mode in ('explore','factory_patrol') else self.points())
        except ValueError:pass
    def points(self):
        if self.mode.currentData()=='factory_patrol':return self.factory.points()
        points=[];names=set()
        for row in range(self.table.rowCount()):
            cells=[self.table.item(row,c).text().strip() if self.table.item(row,c) else '' for c in range(4)]
            name=cells[0]
            if not re.fullmatch(r'[A-Za-z0-9_]+',name) or name in names:raise ValueError('点名必须唯一，使用字母、数字或下划线')
            try:xyz=[float(v) for v in cells[1:]]
            except ValueError:raise ValueError('坐标必须是数字')
            if not all(math.isfinite(v) for v in xyz):raise ValueError('坐标必须是有限数值')
            points.append((name,*xyz));names.add(name)
        return points
    def add_point(self,checked=False,values=None):
        if values is None and self.mode.currentData()=='factory_patrol':self.factory.add_region();return
        row=self.table.rowCount();self.table.insertRow(row)
        if values is None:
            existing={self.table.item(i,0).text() for i in range(row) if self.table.item(i,0)};index=row+1
            while f'p{index}' in existing:index+=1
            values=(f'p{index}',0.,0.,0.)
        for c,v in enumerate(values):self.table.setItem(row,c,W.QTableWidgetItem(str(v)))
        self.table.selectRow(row)
    def remove_point(self):
        row=self.table.currentRow()
        if row>=0:self.table.removeRow(row);self.changed()
    def move_point(self,delta):
        row=self.table.currentRow();other=row+delta
        if row<0 or not 0<=other<self.table.rowCount():return
        self.table.blockSignals(True)
        for col in range(4):
            a=self.table.takeItem(row,col);b=self.table.takeItem(other,col);self.table.setItem(row,col,b);self.table.setItem(other,col,a)
        self.table.blockSignals(False);self.table.selectRow(other);self.changed()
    def open_file(self):
        path,_=W.QFileDialog.getOpenFileName(self,'选择目标配置',self.file.text(),'YAML (*.yaml *.yml)')
        if path:self.load_file(path)
    def load_file(self,path):
        try:
            data=yaml.safe_load(Path(path).read_text())
            if 'factory_patrol' in data:
                config=data['factory_patrol'];ids=config['regions']
                if not isinstance(ids,list) or not ids or len(ids)>18 or len(ids)!=len(set(ids)):raise ValueError('巡检区域配置无效')
                if self.factory.map_id and config.get('map_id')!=self.factory.map_id:raise ValueError('巡检配置与当前厂房不匹配')
                self.mode.setCurrentIndex(self.mode.findData('factory_patrol'));self.factory.set_regions(ids)
                self.factory.saved_regions=ids[:];self.file.setText(str(Path(path).resolve()));self.changed()
                self.note('已读取区域巡检配置；尚未应用');return
            formal='nav_plan_node' in data and 'nav_to_pose_client' not in data
            params=data['nav_plan_node' if formal else 'nav_to_pose_client']['ros__parameters']
            if formal:
                points=[(name,*params['waypoints'][name]) for name in ['recovery','occupy','attack','defend']];self.health.setValue(float(params.get('health_threshold',.25)))
            else:
                patrol=params['patrol'];points=[(name,*patrol['points'][name]) for name in patrol['point_names']];self.loop.setChecked(bool(patrol.get('loop',True)));self.wait.setValue(float(patrol.get('wait_seconds',1.)))
            if not points or any(len(p)!=4 for p in points):raise ValueError('目标点必须包含 [x,y,z]')
            self.mode.setCurrentIndex(self.mode.findData('formal' if formal else 'test'))
            self.table.setRowCount(0)
            for point in points:self.add_point(values=point)
            self.points();self.mode.setCurrentIndex(self.mode.findData('formal' if formal else 'test'));self.file.setText(str(Path(path).resolve()));self.changed();self.note('已读取文件；尚未应用到机器人')
        except (OSError,KeyError,TypeError,ValueError,yaml.YAMLError) as exc:self.note('读取失败：'+str(exc))
    def save_file(self):
        try:
            points=self.points();mode=self.mode.currentData()
            if mode=='factory_patrol':
                if not points:raise ValueError('请添加巡检区域')
                data={'factory_patrol':{'map_id':self.factory.map_id,'regions':[p[0] for p in points]}}
                path,_=W.QFileDialog.getSaveFileName(self,'保存巡检区域配置','factory_patrol.yaml','YAML (*.yaml)')
                if path:Path(path).write_text(yaml.safe_dump(data,allow_unicode=True,sort_keys=False));self.file.setText(path);self.note('巡检区域配置已保存')
                return
            if mode in ('explore','explore_goal'):raise ValueError('探索任务使用在线目标，自动探索参数位于 exploration.yaml')
            if not points:raise ValueError('请添加目标点')
            if mode=='formal':data={'nav_plan_node':{'ros__parameters':{'health_threshold':self.health.value(),'waypoints':{n:[x,y,z] for n,x,y,z in points}}}}
            else:data={'nav_to_pose_client':{'ros__parameters':{'goal.frame_id':'map','patrol':{'loop':self.loop.isChecked(),'wait_seconds':self.wait.value(),'point_names':[p[0] for p in points],'points':{n:[x,y,z] for n,x,y,z in points}}}}}
            path,_=W.QFileDialog.getSaveFileName(self,'保存目标配置',self.file.text() or 'patrol.yaml','YAML (*.yaml)')
            if path:Path(path).write_text(yaml.safe_dump(data,sort_keys=False,allow_unicode=True));self.file.setText(path);self.note('配置已保存到 '+path)
        except (OSError,ValueError) as exc:self.note('保存失败：'+str(exc))
    def request(self,client,request,done):
        if self.busy:self.note('正在处理上一条请求');return
        if not client.service_is_ready():self.note('服务未连接，请先启动导航客户端');return
        self.busy=True;future=client.call_async(request)
        deadline=time.monotonic()+5
        def poll():
            if future.done():
                timer.stop();timer.deleteLater();self.busy=False
                try:done(future.result())
                except Exception as exc:self.note('请求失败：'+str(exc))
            elif time.monotonic()>deadline:
                timer.stop();timer.deleteLater();self.busy=False;future.cancel();self.note('请求超时，请检查连接和当前状态')
        timer=QtCore.QTimer(self);timer.timeout.connect(poll);timer.start(30)
    def apply_config(self,checked=False,on_applied=None):
        if self.mode.currentData()=='factory_patrol':self.factory.apply_config(on_applied);return
        if self.factory.owns_task():
            self.factory.stop_for_handoff(lambda:self.apply_config(checked,on_applied));return
        try:
            mode=self.mode.currentData();points=[] if mode=='explore' else self.points()
            if not points and mode!='explore':raise ValueError('请添加目标点')
            if mode in ('explore','explore_goal') and 'frontier_explorer' not in self.node.get_node_names():raise ValueError('请以 navigation_mode:=explore 启动导航；该选择不会在线更换地图链路')
            if mode=='explore':points=[]
            if mode=='formal' and {p[0] for p in points}!={'recovery','occupy','attack','defend'}:raise ValueError('正式决策使用补给/占领四类固定目标；任意数量的点请选择“多点导航 · 按列表执行”')
            if mode in ('manual','explore_goal'):
                row=self.table.currentRow()
                if row<0:raise ValueError('请选中一个手动目标')
                points=[points[row]]
                if mode=='manual' and self.map_view.value_at(points[0][1],points[0][2])==-1:
                    raise ValueError('目标尚未观测，请选择“探索到目标”逐段建图前往')
            req=ConfigurePatrol.Request();req.mode=mode;req.frame_id='map';req.loop=self.loop.isChecked();req.wait_seconds=self.wait.value();req.health_threshold=self.health.value()
            for name,x,y,z in points:
                p=Goal();p.goal_frame_id='map';p.goal_x=x;p.goal_y=y;p.goal_z=z;req.points.append(p);req.point_names.append(name)
            def apply_client(_=None):
                if _ is not None and not _.success:self.note(_.message);return
                self.request(self.configure,req,applied)
            revision=self.editor_revision
            def applied(res):
                self.applied=res.success and revision==self.editor_revision
                self.note(res.message if self.applied or not res.success else '配置已应用，但表格随后有修改，请重新点击开始或应用')
                if self.applied and on_applied is not None:on_applied()
            if mode=='formal':
                if not self.decision.service_is_ready():raise ValueError('正式决策未启动，请使用 navigation_mode:=prior patrol_mode:=formal 启动导航')
                # Pause the shared client before updating the decision source.
                self.request(self.clients['pause'],Trigger.Request(),lambda res:self.request(self.decision,req,apply_client) if res.success else self.note(res.message))
            else:apply_client()
        except ValueError as exc:self.note(str(exc))
    def control(self,name):
        patrol=self.mode.currentData()=='factory_patrol'
        if name=='start' and not patrol and self.factory.owns_task():
            self.factory.stop_for_handoff(lambda:self.control(name));return
        if name=='start' and not self.applied:
            self.note('正在应用当前目标并开始导航')
            self.apply_config(on_applied=lambda:self.control('start'));return
        client=self.factory.clients[name] if patrol or self.factory.owns_task() else self.clients[name]
        self.request(client,Trigger.Request(),lambda res:self.note(res.message))
    def set_emergency(self,value):
        self.emergency.publish(Bool(data=value));self.note('已发布急停' if value else '已解除急停；不会自动恢复，请点击开始')
    def receive_exploration(self,msg):
        try:
            d=json.loads(msg.data)
            labels={'waiting_client':'等待客户端','waiting_map':'等待 SLAM 地图','waiting_motion':'等待底盘仲裁','waiting_costmap':'等待 Nav2 全局代价地图（未激活或无更新）','waiting_pose':'等待定位',
                'pose_out_of_map':'定位超出地图','inactive':'未启用','paused':'已暂停',
                'waiting_destination':'等待探索目的地','destination_reached':'探索目的地已到达','destination_blocked':'目的地位于障碍中，请修改目标','replanning':'正在换探索目标','navigating':'探索中','no_reachable_frontiers':'当前没有可达的探索前沿'}
            self.explore_label.setText('自动探索：'+labels.get(d['state'],d['state'])+
                f" · 已到达 {d['completed']} 个目标 · 失败 {d['failed']} 个")
            if self.mode.currentData() in ('explore','explore_goal') and d.get('goal'):
                points=[('next',*d['goal'],0.)]
                if d.get('destination'):points.append(('destination',*d['destination'],0.))
                self.map_view.show_points(points,connect=False)
        except (ValueError,KeyError,TypeError):pass
    def receive_map(self,msg):
        if msg.header.frame_id!='map' or not msg.info.width:return
        info=msg.info
        signature=(info.width,info.height,info.resolution,str(info.origin),
                   hash(np.asarray(msg.data,dtype=np.int8).tobytes()))
        if self.map_signature is not None and signature!=self.map_signature:
            self.clear_semantics();self.map_view.clear_layer('path')
        self.map_signature=signature
        self.map_view.show_map(msg)

    def receive_image(self,msg):
        self.pending_image=(msg,time.monotonic())

    def receive_detection_image(self,msg):
        key=(msg.header.stamp.sec,msg.header.stamp.nanosec)
        self.detection_images[key]=(msg,time.monotonic())
        self.match_detection(key)
        while len(self.detection_images)>8:self.detection_images.pop(next(iter(self.detection_images)))

    def receive_detections(self,msg):
        try:
            data=json.loads(msg.data)
            if data.get('status')!='ok':return
            stamp=data['rgb_stamp'];key=(int(stamp['sec']),int(stamp['nanosec']))
            detections=data['detections_2d']
            if not isinstance(detections,list):return
            self.detection_results[key]=(detections,time.monotonic())
            self.match_detection(key)
            while len(self.detection_results)>8:self.detection_results.pop(next(iter(self.detection_results)))
        except (ValueError,TypeError,KeyError,OverflowError):return

    def match_detection(self,key):
        if key not in self.detection_images or key not in self.detection_results:return
        msg,received=self.detection_images.pop(key)
        detections,observed=self.detection_results.pop(key)
        now=time.monotonic()
        if now-received>1.5 or now-observed>1.5:return
        if self.last_detection_key is not None and key<=self.last_detection_key:return
        self.camera_view.accept(msg,now,detections)
        self.last_detection_wall=now;self.last_detection_key=key

    def refresh_camera(self):
        if self.pending_image is not None:
            msg,received=self.pending_image;self.pending_image=None
            if time.monotonic()-self.last_detection_wall>1.5:
                self.camera_view.accept(msg,received)
        self.camera_view.update()

    def clear_semantics(self):
        self.semantic_scene=None;self.semantic_key=None;self.object_signature=None
        self.map_view.clear_semantics();self.objects.setRowCount(0)
        self.semantic_label.setText('语义：等待 MTS 数据');self.semantic_label.setToolTip('')

    def receive_scene(self,msg):
        try:
            scene=json.loads(msg.data)
            if scene.get('frame_id')!='map':raise ValueError('语义坐标系不匹配')
            if not isinstance(scene.get('regions'),list) or not isinstance(scene.get('entities'),list):
                raise ValueError('语义数据格式不完整')
            if scene.get('alignment',{}).get('valid') is not True:
                self.clear_semantics();self.semantic_label.setText('语义：等待地图与感知就绪')
                self.semantic_label.setToolTip(scene.get('alignment',{}).get('reason',''));return
            key=(scene.get('map_id'),scene.get('source_session'),json.dumps(scene.get('map_version'),sort_keys=True))
            if key!=self.semantic_key:
                self.clear_semantics();self.map_view.clear_layer('path');self.semantic_key=key
            self.semantic_scene=scene;self.semantic_wall=time.monotonic()
            self.factory.update_scene(scene)
            self.map_view.show_regions([r for r in scene['regions'] if not r.get('dynamic')])
            self.refresh_semantics()
        except (ValueError,TypeError,KeyError,OverflowError):
            self.clear_semantics();self.semantic_label.setText('语义：数据不可用')

    def refresh_semantics(self):
        scene=self.semantic_scene
        if scene is None:return
        now=self.node.get_clock().now().nanoseconds*1e-9
        fresh=time.monotonic()-self.semantic_wall<2.
        stamp=scene.get('stamp',{});scene_age=now-stamp.get('sec',0)-stamp.get('nanosec',0)*1e-9
        fresh=fresh and -.1<=scene_age<2.
        live=[]
        for e in scene['entities']:
            if e.get('label') not in NAMES or not e.get('dynamic'):continue
            age=now-float(e.get('observed_at',-1e10))
            current=e.get('visible',False) and 0<=age<min(1.,float(e.get('ttl_s',1.)))
            stored=e.get('persistence_policy')=='observed_free_space' and e.get('label') in ('goods','drum','pallet','board')
            if fresh and (current or stored):
                x,y=e['pose']['position'][:2]
                if math.isfinite(x) and math.isfinite(y):
                    live.append(dict(id=e['id'],kind=e['label'],x=x,y=y,retained=not current,
                        prior=e.get('prior_geometry_present',False)))
        hazards=[r for r in scene['regions'] if r.get('label')=='fire_hazard' and r.get('dynamic')]
        for hazard in hazards:
            key=hazard['id'].removeprefix('hazard_')
            if not any(e['id']==key for e in live):
                poly=hazard['polygon'];x=sum(p[0] for p in poly)/len(poly);y=sum(p[1] for p in poly)/len(poly)
                live.append(dict(id=key,kind='fire',x=x,y=y,retained=True,prior=False))
        self.map_view.show_entities(live,hazards)
        counts={k:sum(e['kind']==k and not e['retained'] for e in live) for k in NAMES}
        retained_fire=sum(e['retained'] and e['kind']=='fire' for e in live)
        retained_goods=sum(e['retained'] and e['kind']!='fire' for e in live)
        self.semantic_label.setText(('语义在线' if fresh else '语义更新中断')+
            f"  ·  当前目标 {sum(counts.values())}"+
            (f'   物品记录 {retained_goods}' if retained_goods else '')+
            (f'   火源记录 {retained_fire}' if retained_fire else ''))
        self.semantic_label.setToolTip('分区为地图标注；目标来自相机感知。历史火源保留至 MTS 明确解除。')
        signature=tuple((e['id'],round(e['x'],2),round(e['y'],2),e['retained'],e['prior']) for e in live)
        if signature!=self.object_signature:
            self.object_signature=signature;self.objects.setRowCount(len(live))
            for row,e in enumerate(live):
                values=[NAMES[e['kind']]+' · '+e['id'].split('_')[-1],f"{e['x']:.2f}, {e['y']:.2f}",
                    ('火源记录' if e['kind']=='fire' else '记录 · 待复查') if e['retained'] else ('已有地图物体' if e['prior'] else '当前观测')]
                for col,value in enumerate(values):
                    item=W.QTableWidgetItem(value);item.setToolTip(e['id'])
                    if col==0:item.setForeground(QtGui.QColor(COLORS[e['kind']]))
                    self.objects.setItem(row,col,item)

    def receive_path(self,msg):
        if msg.header.frame_id!='map':return
        self.path_wall=time.monotonic()
        self.map_view.show_path([(p.pose.position.x,p.pose.position.y) for p in msg.poses])

    def receive_status(self,msg):
        self.last_status=time.monotonic()
        if self.mode.currentData()=='factory_patrol':self.factory.render_status();return
        labels={'waiting_mapping':'等待回环地图重建','waiting':'等待目标 / 停留','waiting_server':'等待 Nav2','waiting_motion':'等待底盘仲裁','waiting_localization':'等待定位','sending':'发送目标','executing':'导航中','complete':'已完成','failed':'导航失败','rejected':'目标被拒绝','paused':'已暂停','stopped':'已取消','ready':'配置就绪','emergency':'急停'}
        self.state_label.setText('任务状态：'+labels.get(msg.state,msg.state))
        self.state_label.setToolTip(msg.message)
        if (msg.state=='executing' and self.mts_status and time.monotonic()-self.mts_status_wall<2.
                and self.mts_status.get('goal') and
                math.hypot(self.mts_status['goal'][0]-msg.target.goal_x,self.mts_status['goal'][1]-msg.target.goal_y)<.01):
            self.show_mts_state()
        key=(msg.mode,msg.state,msg.point_name,msg.target.goal_x,msg.target.goal_y)
        if key!=self.last_client_state:
            self.last_client_state=key
            if msg.message:self.note(msg.message)
        distance=f'{msg.distance_remaining:.2f} m' if msg.distance_remaining>=0 else '—'
        p=msg.target;self.target_label.setText(f'当前目标：{msg.point_name or "决策目标"}  ({p.goal_x:.2f}, {p.goal_y:.2f})  ·  剩余 {distance}  ·  客户端模式 {msg.mode}')
    def show_mts_state(self):
        labels={'WAITING_DEPENDENCIES':'等待 MTS / 感知就绪','CHECKING_TOPOLOGY':'MTS 拓扑预检',
            'PLANNING':'风险地图规划','CHECKING_MTS_PATH':'MTS 路径校验','EXECUTING':'MTS 监护导航中',
            'REPLANNING':'障碍变化，重新规划','WAITING_OBSTACLE':'等待动态障碍让行',
            'AVOIDING_OBSTACLE':'近处净空有效，前方避障更新中',
            'FAILED':'MTS 导航未通过','CANCELED':'已取消','SUCCEEDED':'目标完成并停稳','IDLE':'MTS 就绪'}
        reason=self.mts_status.get('reason','')
        label=('定位配准异常，等待恢复' if 'localization registration unavailable' in reason
               else labels.get(self.mts_status['state'],self.mts_status['state']))
        self.state_label.setText('任务状态：'+label)
        self.state_label.setToolTip(reason)
    def receive_mts_status(self,msg):
        try:
            data=json.loads(msg.data);self.mts_status=data;self.mts_status_wall=time.monotonic()
            key=(data.get('task_id'),data.get('state'),data.get('reason'))
            if key!=self.last_mts_note:
                self.last_mts_note=key
                if data.get('task_id'):
                    reason=data.get('reason',data.get('state',''))
                    self.note('MTS：'+('定位配准持续失败，已撤销运动许可；等待定位恢复或重新定位' if 'localization registration unavailable' in reason else reason))
        except (ValueError,KeyError,TypeError):pass
    def tick(self):
        if rclpy.ok():
            deadline=time.monotonic()+.008
            for _ in range(200):
                rclpy.spin_once(self.node,timeout_sec=0.)
                if time.monotonic()>=deadline:break
    def refresh_pose(self):
        now=self.node.get_clock().now().nanoseconds*1e-9
        if self.previous_ros is not None and now<self.previous_ros-.01:
            self.clear_semantics();self.map_view.clear_layer('path');self.pending_image=None;self.camera_view.reset()
            self.detection_images.clear();self.detection_results.clear();self.last_detection_wall=0.;self.last_detection_key=None
        self.previous_ros=now
        self.refresh_semantics()
        if time.monotonic()-self.path_wall>3.:self.map_view.clear_layer('path')
        connected=time.monotonic()-self.last_status<2
        self.connected.setText('● 客户端已连接' if connected else '● 客户端未连接');self.connected.setStyleSheet('color:#afd9c4;' if connected else 'color:#e0b89d;')
        for button in [self.apply,self.start,self.pause,self.stop]:button.setEnabled(connected and not self.busy)
        if self.mode.currentData()=='factory_patrol':
            factory_ready=time.monotonic()-self.factory.status_wall<2.
            for button in [self.apply,self.start,self.pause,self.stop]:button.setEnabled(connected and factory_ready and not self.busy)
            if not factory_ready:self.state_label.setText('任务状态：等待厂房巡检代理')
        self.agent_propose.setEnabled(bool(self.factory.request_pub.get_subscription_count()))
        try:
            t=self.buffer.lookup_transform('map','base_link',Time());p=t.transform.translation;q=t.transform.rotation
            age=self.node.get_clock().now().nanoseconds*1e-9-t.header.stamp.sec-t.header.stamp.nanosec*1e-9
            if not -.05<=age<.5:raise ValueError('定位数据过期')
            yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
            self.pose_label.setText(f'车体坐标：{p.x:.2f}, {p.y:.2f} m');self.map_view.show_robot(p.x,p.y,yaw)
        except Exception:
            self.pose_label.setText('车体坐标：定位未就绪')
            if self.map_view.robot:self.map_view.robot.setVisible(False)
    def map_selected(self,x,y):
        mode=self.mode.currentData()
        if mode=='factory_patrol':
            for rid,region in self.factory.regions.items():
                polygon=QtGui.QPolygonF([QtCore.QPointF(*point) for point in region['polygon']])
                if polygon.containsPoint(QtCore.QPointF(x,y),QtCore.Qt.OddEvenFill):self.factory.add_region(rid);return
            self.note('标点未落在当前厂房区域内');return
        if mode in ('explore','explore_goal','manual'):
            unknown=self.map_view.value_at(x,y)==-1
            if unknown and 'frontier_explorer' in self.node.get_node_names():
                self.mode.setCurrentIndex(self.mode.findData('explore_goal'))
                self.note('未知目的地：点击开始后探索可达前沿，逐段建图靠近目标')
            elif mode=='explore':
                self.mode.setCurrentIndex(self.mode.findData('manual'))
                self.note('已切换为手动目标；点击开始执行标点，在线建图继续。切回自动探索并点击开始可恢复探索')
        row=self.table.currentRow()
        if row<0:self.add_point();row=self.table.currentRow()
        for col,v in [(1,x),(2,y),(3,0.)]:self.table.setItem(row,col,W.QTableWidgetItem(f'{v:.3f}'))
        self.note(f'地图标点：x={x:.3f}, y={y:.3f} m；尚未发送')
    def closeEvent(self,event):
        self.timer.stop();self.status_timer.stop();self.camera_timer.stop();event.accept()


def main():
    rclpy.init();app=W.QApplication(sys.argv);node=Node('nav_client_ui')
    window=NavigationConsole(node);window.show()
    quit_timer=QtCore.QTimer();quit_timer.timeout.connect(lambda:app.quit() if not rclpy.ok() else None);quit_timer.start(100)
    try:app.exec_()
    finally:window.close();node.destroy_node();rclpy.shutdown() if rclpy.ok() else None

if __name__=='__main__':main()
