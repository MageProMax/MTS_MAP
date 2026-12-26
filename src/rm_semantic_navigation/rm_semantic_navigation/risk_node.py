"""Fresh aligned scene -> risk grid. Re-publication never renews entity TTL."""
import copy
import json
import time
from pathlib import Path
import numpy as np
from scipy import ndimage
import rclpy
from rclpy._rclpy_pybind11 import RCLError
from rclpy.executors import ExternalShutdownException
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from nav_msgs.msg import OccupancyGrid
from std_msgs.msg import String
from rm_semantic_memory.store import SemanticStore
from .risk import rasterize
from .grounding import alignment_margin
from .node import yaw


class SemanticRisk(Node):
    def __init__(self):
        super().__init__('semantic_risk')
        self.map_id = self.declare_parameter('map_id','custom_room_v1').value
        topic = self.declare_parameter('scene_topic','/semantic_sim/ground_truth').value
        self.padding=float(self.declare_parameter('padding_m',.25).value)
        self.soft_margin=float(self.declare_parameter('soft_margin_m',0.).value)
        if not 0<=self.padding<=2.:raise ValueError('invalid semantic padding')
        if not 0<=self.soft_margin<=2.:raise ValueError('invalid soft risk margin')
        bundle=self.declare_parameter('mts_bundle','').value
        self.mts_grid=None;self.mts_version=None
        if bundle:
            # Read only the verified metric component, not the expensive
            # topology reconstruction. This is the same center-space safety
            # contract used by MTS, applied after Nav2 geometric inflation.
            from rm_mts_map.metric import MetricGrid,file_hash
            from rm_mts_map.model import polygon_mask
            folder=Path(bundle);manifest=json.loads((folder/'manifest.json').read_text())
            if file_hash(folder/'metric.npz')!=manifest['files']['metric.npz']:raise ValueError('MTS metric integrity error')
            with np.load(folder/'metric.npz',allow_pickle=False) as raw:
                self.mts_grid=MetricGrid(raw['data'],float(raw['resolution']),raw['origin'].tolist())
            self.mts_version=manifest['map_version']
            if self.mts_grid.revision!=self.mts_version['metric_revision']:raise ValueError('MTS metric version mismatch')
            envelope=manifest['robot_radius_m']+manifest['annotation_uncertainty_m']
            if file_hash(folder/'semantic.json')!=manifest['files']['semantic.json']:raise ValueError('MTS semantic integrity error')
            semantic=json.loads((folder/'semantic.json').read_text())
            mask=self.mts_grid.safe_mask(envelope)
            for region in semantic['regions']:
                if region['traversability'] in ('avoid','blocked') or region['risk']>=.7:
                    mask &= ~polygon_mask(self.mts_grid,region['polygon'],envelope)
            self.center_forbidden=(~mask).astype(np.int8)*100
        # Retained incident objects must not silently disappear after the
        # original short camera TTL or the ordinary interactive query limit.
        self.store = SemanticStore(':memory:',max_query_limit=512)
        self.grid = None
        self.scene_wall = 0.
        self.scene_error = ''
        self.last_ros = self.now()
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.output = self.create_publisher(OccupancyGrid,'/semantic_risk/grid',qos)
        self.status = self.create_publisher(String,'/semantic_risk/status',qos)
        self.create_subscription(OccupancyGrid,'/map',self.on_map,qos)
        self.create_subscription(String,topic,self.on_scene,qos)
        self.create_timer(.2,self.tick,clock=Clock(clock_type=ClockType.STEADY_TIME))

    def now(self):
        return self.get_clock().now().nanoseconds/1e9

    def on_map(self,msg):
        q = msg.info.origin.orientation
        if msg.header.frame_id != 'map' or abs(q.x)+abs(q.y) > 1e-5 or abs(q.z*q.z+q.w*q.w-1) > 1e-3:
            self.grid = None
            return
        if self.grid and self.grid.info != msg.info:
            self.store.new_session(); self.scene_wall = 0.; self.scene_error = ''
        self.grid = msg

    def on_scene(self,msg):
        try:
            if len(msg.data)>2000000:
                raise ValueError('oversized scene')
            scene = json.loads(msg.data)
            if scene['map_id'] != self.map_id:
                raise ValueError('scene map mismatch')
            if self.mts_grid:
                if scene.get('source')!='mts_map_online_semantic_knowledge' or any(
                    scene.get('map_version',{}).get(k)!=self.mts_version[k] for k in ('map_uuid','metric_revision','semantic_revision')):
                    raise ValueError('MTS center-space mask/source version mismatch')
            self.store.ingest(scene,self.now())
            alignment_margin(scene['alignment'])
            # /clock may lag this scene by one callback. Keep a bounded recent
            # window so querying now can use the preceding fresh snapshot,
            # without consuming a future observation or renewing its TTL.
            self.store.retain_recent(32)
            self.scene_wall = time.monotonic()
            self.scene_error = ''
        except (ValueError,KeyError,TypeError) as exc:
            self.scene_wall = 0.
            self.scene_error = 'semantic scene rejected: '+str(exc)

    def tick(self):
        now = self.now()
        if now < self.last_ros-.01:
            self.store.new_session(); self.scene_wall = 0.; self.scene_error = ''
        self.last_ros = now
        ready, reason, rows = False, 'waiting for map and aligned scene', []
        try:
            if not self.grid:
                raise ValueError('map unavailable')
            if self.mts_grid:
                info=self.grid.info;origin=info.origin.position;registered=self.mts_grid
                if ((info.height,info.width)!=registered.data.shape or abs(info.resolution-registered.resolution)>1e-7
                    or abs(origin.x-registered.origin[0])+abs(origin.y-registered.origin[1])>1e-6
                    or not np.array_equal(np.asarray(self.grid.data).reshape(registered.data.shape),registered.data)):
                    raise ValueError('live map differs from MTS center-space mask')
            if time.monotonic()-self.scene_wall > 2.:
                raise ValueError(self.scene_error or 'fresh semantic scene unavailable')
            result = self.store.query(dict(map_id=self.map_id,limit=512,risk_min=.000001),now)
            if result['status'] not in ('ok','no_match') or len(result['results']) >= 512:
                raise ValueError('semantic scene stale or truncated')
            rows = result['results']
            msg = OccupancyGrid()
            msg.header.frame_id = 'map'; msg.header.stamp = self.get_clock().now().to_msg()
            msg.info = copy.deepcopy(self.grid.info)
            p = msg.info.origin.position
            msg.data = rasterize(rows,msg.info.width,msg.info.height,msg.info.resolution,
                                 (p.x,p.y),yaw(msg.info.origin.orientation),padding=self.padding)
            if self.mts_grid:
                msg.data=np.maximum(np.asarray(msg.data,dtype=np.int8).reshape(self.center_forbidden.shape),self.center_forbidden).ravel().tolist()
            if self.soft_margin:
                values=np.asarray(msg.data,dtype=np.int8).reshape(msg.info.height,msg.info.width)
                distance=ndimage.distance_transform_edt(values<100)*msg.info.resolution
                soft=np.rint(98*np.clip(1.-distance/self.soft_margin,0.,1.)).astype(np.int8)
                # A soft clearance preference never creates another lethal
                # band. The hard center-space envelope stays exactly bound
                # to MTS; small observation jitter need not invalidate paths.
                msg.data=np.maximum(values,soft).ravel().tolist()
            self.output.publish(msg)
            ready, reason = True, 'fresh scene; expired records excluded'
        except (ValueError,TypeError,KeyError) as exc:
            reason = str(exc)
        self.status.publish(String(data=json.dumps(dict(ready=ready,reason=reason,stamp=now,
            active_records=len(rows),map_id=self.map_id,mts_center_mask=self.mts_grid is not None,
            soft_margin_m=self.soft_margin))))

    def destroy_node(self):
        self.store.close()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = SemanticRisk()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RCLError:
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
