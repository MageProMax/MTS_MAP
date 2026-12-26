"""Read-only navigation knowledge node: never sends goals or velocity commands."""
import json
import math
import os
from pathlib import Path
import tempfile
import time
import uuid
import threading

import numpy as np
import rclpy
from rclpy._rclpy_pybind11 import RCLError
from rclpy.executors import ExternalShutdownException,MultiThreadedExecutor
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.clock import Clock,ClockType
from rclpy.node import Node
from rclpy.qos import QoSProfile,DurabilityPolicy
from geometry_msgs.msg import Point
from nav_msgs.msg import OccupancyGrid
from std_msgs.msg import String
from std_srvs.srv import Trigger
from visualization_msgs.msg import Marker,MarkerArray

from .bundle import build,load_bundle
from .metric import finite
from .online import OnlineSemantics,StaleObservation


class MTSNode(Node):
    def __init__(self):
        super().__init__('mts_map')
        self.bundle=self.declare_parameter('bundle','').value
        self.map_yaml=self.declare_parameter('map_yaml','').value
        self.pcd=self.declare_parameter('pcd_map','').value
        self.annotations=self.declare_parameter('annotations','').value
        self.enable_online=bool(self.declare_parameter('enable_online_semantics',False).value)
        self.incident_object_policy=self.declare_parameter('incident_object_policy','hard').value
        self.model_lock=threading.RLock()
        self.radius=self.declare_parameter('robot_radius_m',.45).value
        self.spacing=self.declare_parameter('node_spacing_m',1.5).value
        self.state_path=Path(self.declare_parameter('state_path',os.path.expanduser('~/.ros/rm_mts_map/closures.json')).value)
        self.instance=uuid.uuid4().hex
        self.model=None
        self.map_seen=False
        self.map_valid=False
        self.latched=False
        self.reason='waiting for the registered /map'
        self.previous_ros=None
        self.graph_version=None
        self.last_map=None
        self.load()
        qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.scene=self.create_publisher(String,'/mts_map/scene',qos)
        self.status=self.create_publisher(String,'/mts_map/status',qos)
        self.graph=self.create_publisher(String,'/mts_map/graph',qos)
        self.markers=self.create_publisher(MarkerArray,'/mts_map/markers',qos)
        self.online_markers=self.create_publisher(MarkerArray,'/mts_map/online_markers',qos)
        self.result=self.create_publisher(String,'/mts_map/result',10)
        self.updated=self.create_publisher(String,'/mts_map/update_result',10)
        self.create_subscription(OccupancyGrid,'/map',self.on_map,qos)
        self.query_group=MutuallyExclusiveCallbackGroup()
        self.create_subscription(String,'/mts_map/query',self.query,10,callback_group=self.query_group)
        if self.enable_online:
            self.create_subscription(String,'/semantic_vision/observations',self.on_vision,1)
        self.create_subscription(String,'/mts_map/update',self.update,10)
        self.create_service(Trigger,'/mts_map/reload',self.reload)
        self.create_timer(.2,self.tick,clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.get_logger().info(f'MTS {self.model.map_id}: {len(self.model.nodes)} nodes, '
            f'{len(self.model.graph["edges"])} edges; waiting for matching /map; no motion output')

    def load(self):
        model,_=load_bundle(self.bundle) if self.bundle else build(
            self.map_yaml,self.pcd,self.annotations,self.radius,self.spacing)
        if self.state_path.is_file():
            state=json.loads(self.state_path.read_text())
            if state.get('schema_version')!='1.0' or state.get('identity')!={
                k:model.version[k] for k in ('map_uuid','metric_revision','semantic_revision')}:
                raise ValueError('persisted gate state belongs to a different map/annotation version')
            closed=state.get('closed')
            if not isinstance(closed,list) or len(closed)!=len(set(closed)) or any(p not in model.closure_masks for p in closed):
                raise ValueError('invalid persisted portal state')
            model.closed=set(closed);model._update(rebuild=True)
        self.model=model
        self.online=OnlineSemantics(model,self.instance,self.incident_object_policy) if self.enable_online else None
        self.dynamic_graph_version=None
        self.cache_edges()

    def cache_edges(self):
        model=self.model
        self.edge_cells={}
        for edge in model.graph['edges']:
            cells=np.array([model.grid.cell(p) for p in edge['path']],dtype=int)
            self.edge_cells[edge['id']]=(cells[:,0],cells[:,1])

    def on_vision(self,msg):
        try:
            self.online.ingest(self.decode(msg),self.now())
        except StaleObservation as exc:
            # Reject this packet without extending the old frame's stamp or
            # receipt time. Existing fresh evidence remains usable only until
            # its original freshness deadline; a stalled producer still stops.
            self.online.last_rejected_frame=dict(reason=str(exc),rejected_at=self.now())
            self.online.rejected_frame_count+=1
        except (ValueError,KeyError,TypeError,OverflowError) as exc:
            self.online.error=str(exc)

    def persist(self):
        self.state_path.parent.mkdir(parents=True,exist_ok=True)
        state=dict(schema_version='1.0',identity={k:self.model.version[k]
            for k in ('map_uuid','metric_revision','semantic_revision')},closed=sorted(self.model.closed))
        filename=None
        try:
            with tempfile.NamedTemporaryFile('w',dir=self.state_path.parent,prefix='.mts-state-',delete=False) as output:
                filename=output.name;json.dump(state,output,allow_nan=False);output.flush();os.fsync(output.fileno())
            os.replace(filename,self.state_path)
        finally:
            if filename and Path(filename).exists():Path(filename).unlink()

    def now(self):
        return self.get_clock().now().nanoseconds/1e9

    def ready(self):
        return (self.map_seen and self.map_valid and not self.latched and
                self.count_publishers('/map')==1 and self.count_publishers('/mts_map/scene')==1 and
                (not self.online or self.online.ready(self.now())))

    def readiness_reason(self):
        if self.count_publishers('/map')!=1:return 'exactly one /map publisher is required'
        if self.count_publishers('/mts_map/scene')!=1:return 'exactly one MTS scene publisher is required'
        if self.online and not self.online.ready(self.now()):return 'online perception unavailable: '+(self.online.error or 'RGB-D stream stale')
        return self.reason

    def on_map(self,msg):
        self.last_map=msg
        self.map_seen=True
        try:
            if msg.header.frame_id!='map':raise ValueError('map frame differs from registered annotations')
            info=msg.info;grid=self.model.grid;q=info.origin.orientation
            if not all(math.isfinite(v) for v in (q.x,q.y,q.z,q.w,info.origin.position.x,info.origin.position.y)) or abs(q.x)+abs(q.y)>1e-6 or abs(q.z*q.z+q.w*q.w-1)>1e-5:
                raise ValueError('invalid map origin orientation')
            angle=math.atan2(2*q.w*q.z,1-2*q.z*q.z)
            if (info.width,info.height)!=(grid.width,grid.height) or abs(info.resolution-grid.resolution)>1e-7 or abs(info.origin.position.x-grid.origin[0])>1e-6 or abs(info.origin.position.y-grid.origin[1])>1e-6 or abs(math.atan2(math.sin(angle-grid.origin[2]),math.cos(angle-grid.origin[2])))>1e-6:
                raise ValueError('live map geometry differs from annotation binding')
            data=np.asarray(msg.data,dtype=np.int16)
            if data.size!=grid.data.size or not np.array_equal(data.reshape(grid.data.shape),grid.data):
                raise ValueError('live occupancy map changed; old topology/semantic binding invalid')
            self.map_valid=True
            if not self.latched:self.reason='registered metric map matches; static semantic knowledge valid'
        except (ValueError,TypeError) as exc:
            self.latched=True;self.map_valid=False;self.reason=str(exc)
            self.tick()

    def reload(self,request,response):
        try:
            with self.model_lock:self.load()
            self.latched=False;self.map_seen=False;self.map_valid=False;self.graph_version=None
            self.reason='reloaded; waiting for a new matching map message'
            if self.last_map is not None:
                self.on_map(self.last_map)
            response.success=True;response.message=self.reason
        except Exception as exc:
            self.latched=True;self.reason='reload failed: '+str(exc)
            response.success=False;response.message=self.reason
        self.tick()
        return response

    @staticmethod
    def decode(message):
        if len(message.data)>2_000_000:raise ValueError('MTS request too large')
        request=json.loads(message.data)
        if not isinstance(request,dict):raise ValueError('request must be a JSON object')
        rid=request.get('request_id','')
        if not isinstance(rid,str) or len(rid)>160:raise ValueError('invalid request_id')
        return request

    def query(self,msg):
        request={}
        try:
            request=self.decode(msg)
            if not self.ready():raise ValueError('MTS unavailable: '+self.readiness_reason())
            if request.get('operation')=='online_entities':
                answer=dict(records=self.online.active(self.now()) if self.online else [])
            elif request.get('operation')=='entities' and self.online:
                records=self.model.semantic['entities']+self.online.active(self.now())
                target=request.get('target')
                if target:
                    records=[r for r in records if target.casefold() in
                        [v.casefold() for v in [r['id'],r['label']]+r.get('aliases',[])]]
                    if len(records)!=1:raise ValueError('target absent or ambiguous; use a unique ID')
                answer=dict(records=records)
            else:
                blocked=self.online.blocked_mask(self.now()) if self.online else None
                with self.model_lock:
                    try:answer=self.model.query(request,blocked)
                    except ValueError:
                        if blocked is not None and request.get('operation') in ('route','validate_path'):
                            try:self.model.query(request)
                            except ValueError:raise
                            answer=dict(ok=False,error='current path/connectivity blocked by observed dynamic obstacle',error_code='DYNAMIC_BLOCKED')
                        else:raise
                if answer.get('error_code'):
                    answer.update(request_id=request.get('request_id',''),map_id=self.model.map_id,
                        map_version=self.model.version,source_session=self.instance,dynamic_revision=self.online.revision(self.now()))
                    self.result.publish(String(data=json.dumps(answer)));return
            answer.update(ok=True)
        except (ValueError,KeyError,TypeError,OverflowError) as exc:
            answer=dict(ok=False,error=str(exc))
        answer.update(request_id=request.get('request_id',''),map_id=self.model.map_id,
            map_version=self.model.version,source_session=self.instance)
        if self.online:answer['dynamic_revision']=self.online.revision(self.now())
        self.result.publish(String(data=json.dumps(answer,ensure_ascii=False,allow_nan=False)))

    def update(self,msg):
        request={}
        try:
            request=self.decode(msg)
            if request.get('operation')=='clear_hazard':
                if set(request)!={'request_id','expected_version','operation','track_id','confirmed_extinguished'} or request['confirmed_extinguished'] is not True:
                    raise ValueError('hazard clearance requires explicit extinguished confirmation and exact version')
                if not self.online:raise ValueError('online semantics disabled')
                self.model.check_version(request['expected_version'])
                self.online.clear_hazard(request['track_id'])
                self.updated.publish(String(data=json.dumps(dict(ok=True,request_id=request['request_id'],map_version=self.model.version))))
                return
            if set(request)!={'request_id','expected_version','portal_id','blocked'}:
                raise ValueError('portal update requires exactly request_id,expected_version,portal_id,blocked')
            if not self.ready():raise ValueError('MTS unavailable: '+self.readiness_reason())
            with self.model_lock:
                self.model.close_portal(request['portal_id'],request['blocked'],request['expected_version'])
                self.cache_edges()
            try:self.persist()
            except OSError:
                self.latched=True;self.reason='portal persistence failed; map locked'
                raise ValueError(self.reason) from None
            self.graph_version=None
            answer=dict(ok=True)
        except (ValueError,KeyError,TypeError,OSError) as exc:
            answer=dict(ok=False,error=str(exc))
        answer.update(request_id=request.get('request_id',''),map_id=self.model.map_id,map_version=self.model.version)
        self.updated.publish(String(data=json.dumps(answer,ensure_ascii=False,allow_nan=False)))
        self.tick()

    def marker_array(self):
        result=MarkerArray()
        clear=Marker();clear.action=Marker.DELETEALL;result.markers.append(clear)
        def marker(index,kind,color):
            m=Marker();m.header.frame_id='map';m.header.stamp=self.get_clock().now().to_msg()
            m.ns='mts_map';m.id=index;m.type=kind;m.action=Marker.ADD;m.pose.orientation.w=1.
            m.color.r,m.color.g,m.color.b,m.color.a=color
            return m
        edges=marker(1,Marker.LINE_LIST,(.15,.5,.95,.65));edges.scale.x=.025
        for edge in self.model.active_edges:
            for a,b in zip(edge['path'],edge['path'][1:]):
                for x,y in (a,b):edges.points.append(Point(x=x,y=y,z=.07))
        result.markers.append(edges)
        nodes=marker(2,Marker.SPHERE_LIST,(.1,.3,.9,1.));nodes.scale.x=nodes.scale.y=nodes.scale.z=.1
        nodes.points=[Point(x=n['position'][0],y=n['position'][1],z=.1) for n in self.model.nodes.values()]
        result.markers.append(nodes)
        for i,record in enumerate(self.model.records.values(),3):
            m=marker(i,Marker.LINE_STRIP,(1.,.15,.1,1.) if record['id'] in self.model.closed else (.1,.8,.3,.9))
            m.scale.x=.055
            polygon=record.get('polygon')
            if polygon:
                for x,y in polygon+[polygon[0]]:m.points.append(Point(x=x,y=y,z=.12))
            else:
                x,y=record['position'][:2];radius=record['radius']
                for step in range(33):
                    angle=step*2*math.pi/32
                    m.points.append(Point(x=x+radius*math.cos(angle),y=y+radius*math.sin(angle),z=.12))
            result.markers.append(m)
            nid={**self.model.graph['region_nodes'],**self.model.graph['portal_nodes'],**self.model.graph['entity_nodes']}.get(record['id'])
            if nid:
                label=marker(1000+i,Marker.TEXT_VIEW_FACING,(.1,.2,.8,1.));label.scale.z=.22
                label.pose.position.x,label.pose.position.y=self.model.nodes[nid]['position']
                label.pose.position.z=.4
                label.text=record.get('display_name',record['id'])
                result.markers.append(label)
        return result

    def tick(self):
        now=self.now()
        if self.previous_ros is not None and now<self.previous_ros-.01:
            self.latched=True;self.reason='ROS time moved backwards; reload and revalidate the map'
        self.previous_ros=now
        ready=self.ready()
        reason=self.readiness_reason()
        snapshot=self.model.snapshot(now,ready,reason)
        snapshot['source_session']=self.instance
        dynamic_revision=self.online.revision(now) if self.online else ''
        if self.online:
            regions,entities=self.online.scene_records(now)
            snapshot['source']='mts_map_online_semantic_knowledge'
            snapshot['regions'].extend(regions);snapshot['entities'].extend(entities)
            snapshot.update(dynamic_revision=dynamic_revision,perception_ready=self.online.ready(now),
                            cleared_objects=list(self.online.cleared),portal_observations=self.online.portals.active(now))
        self.scene.publish(String(data=json.dumps(snapshot,ensure_ascii=False,allow_nan=False)))
        self.status.publish(String(data=json.dumps(dict(ready=ready,reason=reason,map_id=self.model.map_id,
            map_version=self.model.version,source_session=self.instance,stamp=now,
            nodes=len(self.model.nodes),edges=len(self.model.active_edges),
            closed_portals=sorted(self.model.closed),latched=self.latched,
            online_semantics_enabled=self.enable_online,dynamic_revision=dynamic_revision,
            portal_observations=self.online.portals.active(now) if self.online else [],
            rejected_visual_frames=self.online.rejected_frame_count if self.online else 0,
            online_entities=[dict(id=r['id'],label=r['label'],position=r['pose']['position'],
                observed_at=r['observed_at'],prior_geometry_present=r['prior_geometry_present']) for r in self.online.active(now)] if self.online else []),ensure_ascii=False,allow_nan=False)))
        signature=(self.model.version['revision'],ready)
        if self.graph_version!=signature:
            if ready:
                self.markers.publish(self.marker_array())
            else:
                clear=Marker();clear.action=Marker.DELETEALL
                self.markers.publish(MarkerArray(markers=[clear]))
            self.graph_version=signature
        dynamic_signature=(*signature,dynamic_revision)
        if self.dynamic_graph_version!=dynamic_signature:
            graph=self.model.graph_snapshot();graph.update(ready=ready,dynamic_revision=dynamic_revision)
            if self.online:
                blocked=self.online.blocked_mask(now)
                for edge in graph['edges']:
                    cells=self.edge_cells.get(edge['id'])
                    if cells and blocked[cells].any():edge['available']=False;edge['dynamic_blocked']=True
                graph['online_entities']=self.online.active(now)
                self.publish_online_markers(now)
            self.graph.publish(String(data=json.dumps(graph,ensure_ascii=False,allow_nan=False)))
            self.dynamic_graph_version=dynamic_signature

    def publish_online_markers(self,now):
        clear=Marker();clear.action=Marker.DELETEALL;markers=[clear]
        for i,record in enumerate(self.online.active(now)):
            x,y=record['pose']['position'][:2];kind=record['label']
            m=Marker();m.header.frame_id='map';m.header.stamp=self.get_clock().now().to_msg()
            m.ns='mts_online';m.id=i*2;m.type=Marker.CYLINDER;m.action=Marker.ADD
            m.pose.orientation.w=1.;m.pose.position.x=x;m.pose.position.y=y;m.pose.position.z=.08
            m.scale.x=m.scale.y=2*record['radius'];m.scale.z=.12
            m.color.r=1. if kind=='fire' else .2;m.color.g=.1 if kind=='fire' else .6;m.color.b=.1 if kind=='fire' else 1.;m.color.a=.45
            markers.append(m)
            text=Marker();text.header=m.header;text.ns=m.ns;text.id=i*2+1;text.type=Marker.TEXT_VIEW_FACING;text.action=Marker.ADD
            text.pose.orientation.w=1.;text.pose.position.x=x;text.pose.position.y=y;text.pose.position.z=.6
            text.scale.z=.25;text.color.r=text.color.g=text.color.b=text.color.a=1.
            text.text={'fire':'Observed fire hazard','person':'Person','goods':'Goods',
                       'drum':'Drum','pallet':'Pallet','board':'Board'}[kind]
            markers.append(text)
        self.online_markers.publish(MarkerArray(markers=markers))


def main(args=None):
    rclpy.init(args=args)
    node=None
    try:
        node=MTSNode();executor=MultiThreadedExecutor(num_threads=3);executor.add_node(node);executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RCLError:
        if rclpy.ok():
            raise
    finally:
        if node:node.destroy_node()
        rclpy.try_shutdown()
