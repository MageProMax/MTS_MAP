"""Image detectors with registered RGB-D, never simulator entities."""
import json
import uuid
import time
from collections import deque
import cv2
import numpy as np
import message_filters
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Image, CameraInfo
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

from .core import decode_image, project_bbox, registered_camera, stamp_seconds, transform_point
from .detectors import YoloDetector, ALIASES, allowed_detection
from .factory_detector import FactoryDetector
from .surface_evidence import STORED_CLASSES, sample_surfaces, clearance_evidence
from .inspection import conservative_depth


class RGBDObserver(Node):
    def __init__(self):
        super().__init__('rgbd_observer')
        self.map_id = self.declare_parameter('map_id', 'custom_room_v1').value
        labels = self.declare_parameter('allowed_labels', list(ALIASES)).value
        if not isinstance(labels, (list, tuple)) or not labels or any(not isinstance(x, str) for x in labels):
            raise ValueError('allowed_labels must be a nonempty list of class names')
        self.allowed_labels = set(labels)
        backend = self.declare_parameter('detector', 'hog').value
        model_path = self.declare_parameter('model_path', '').value
        device = self.declare_parameter('device', 'cpu').value
        confidence = float(self.declare_parameter('confidence', .35).value)
        self.yolo = None
        self.factory = None
        if backend == 'yolo':
            self.yolo = YoloDetector(model_path, device, confidence)
        elif backend == 'factory_rgbd':
            self.factory = FactoryDetector()
        elif backend != 'hog':
            raise ValueError('detector must be hog, yolo or factory_rgbd')
        detector = self.yolo or self.factory
        self.detector_name = detector.name if detector else 'opencv_hog_person'
        self.score_type = detector.score_type if detector else 'uncalibrated_svm_margin'
        self.score_threshold = float(self.declare_parameter('hog_score_threshold', .8).value)
        if not np.isfinite(self.score_threshold) or self.score_threshold < 0:
            raise ValueError('hog_score_threshold must be nonnegative and finite')
        self.hog = cv2.HOGDescriptor()
        self.hog.setSVMDetector(cv2.HOGDescriptor_getDefaultPeopleDetector())
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.output = self.create_publisher(String, '/semantic_vision/observations', qos)
        # Publish the exact RGB frame used for inference.  A display must not
        # attach delayed detections to the latest, different camera frame.
        self.display_frame = self.create_publisher(Image, '/semantic_vision/detection_image', 2)
        self.status = self.create_publisher(String, '/semantic_vision/status', qos)
        self.calibration={}
        self.memory_records=[];self.mts_session=None
        self.create_subscription(String,'/mts_map/scene',self.receive_memory,qos)
        self.input_counts={'rgb':0,'depth':0,'pairs':0};self.input_stamps={}
        self.create_subscription(CameraInfo,'/camera/color/camera_info',
            lambda m:self.calibration.update(color=m),qos_profile_sensor_data)
        self.create_subscription(CameraInfo,'/camera/depth/camera_info',
            lambda m:self.calibration.update(depth=m),qos_profile_sensor_data)
        self.subscribers = [message_filters.Subscriber(self, Image, topic, qos_profile=qos_profile_sensor_data)
            for topic in ('/camera/color/image_raw','/camera/depth/image_raw')]
        for key,subscriber in zip(('rgb','depth'),self.subscribers):
            subscriber.registerCallback(lambda m,k=key:self.count_input(k,m))
        self.sync = message_filters.ApproximateTimeSynchronizer(self.subscribers, queue_size=12, slop=.03)
        self.sync.registerCallback(self.receive)
        self.latest, self.processed_stamp = None, None
        self.pending=deque(maxlen=8)
        self.session, self.frames = uuid.uuid4().hex, 0
        self.last_now = self.now()
        self.create_timer(float(self.declare_parameter('process_period_s',.5).value), self.process)

    def now(self):
        return self.get_clock().now().nanoseconds/1e9

    def receive_memory(self,msg):
        try:
            if len(msg.data)>2_000_000:return
            scene=json.loads(msg.data)
            if (scene.get('map_id')!=self.map_id or scene.get('source')!='mts_map_online_semantic_knowledge'
                    or not scene.get('alignment',{}).get('valid')):
                self.memory_records=[];return
            self.mts_session=scene.get('source_session')
            self.memory_records=[r for r in scene.get('entities',[]) if r.get('label') in STORED_CLASSES][:384]
        except (ValueError,TypeError):self.memory_records=[]

    def count_input(self,key,message):
        self.input_counts[key]+=1
        self.input_stamps[key]=stamp_seconds(message.header.stamp)

    def receive(self, *messages):
        self.input_counts['pairs']+=1
        if len(messages)==4:
            frame=messages  # Existing fixture/standalone API.
        elif 'color' in self.calibration and 'depth' in self.calibration:
            frame=(*messages,self.calibration['color'],self.calibration['depth'])
        else:return
        self.latest=frame
        self.pending.append(frame)

    def publish(self, stamp, entities, state, reason='', **extra):
        scene = dict(schema_version='1.0', map_id=self.map_id, frame_id='map',
                     source='rgbd_visual_observation', source_session=self.session,
                     detector=self.detector_name, status=state, reason=reason,
                     stamp=dict(sec=stamp.sec, nanosec=stamp.nanosec), entities=entities)
        scene.update(extra)
        if self.yolo:
            scene['model_sha256'] = self.yolo.sha256
        self.output.publish(String(data=json.dumps(scene, ensure_ascii=False, allow_nan=False)))
        status = dict(state=state, reason=reason, frames_processed=self.frames,
                      entities=len(entities), map_id=self.map_id, detector=self.detector_name,
                      input_counts=dict(self.input_counts),input_latest_stamp=dict(self.input_stamps),
                      clearance_candidates=len(extra.get('clearance_evidence',[])),
                      **{k: v for k, v in extra.items() if k not in ('detections_2d','clearance_evidence','visibility_camera','survey_depth')})
        self.status.publish(String(data=json.dumps(status, ensure_ascii=False, allow_nan=False)))

    def process(self):
        now = self.now()
        if now < self.last_now:
            self.latest, self.processed_stamp = None, None
            self.pending.clear()
            self.session = uuid.uuid4().hex
        self.last_now = now
        if self.latest is None:
            self.publish(self.get_clock().now().to_msg(), [], 'unavailable', 'waiting for synchronized RGB-D and camera_info')
            return
        # Prefer the newest acquisition for which observation-time TF is
        # already available. A newer camera frame must not starve an older
        # valid pair while LIO is one cycle behind the camera.
        frame=None;transform=None;reason='RGB-D missing or stale'
        for candidate in reversed(self.pending):
            observed=stamp_seconds(candidate[1].header.stamp)
            if not 0<=now-observed<.8 or (self.processed_stamp is not None and observed<=self.processed_stamp):
                continue
            try:
                transform=self.tf.lookup_transform('map',candidate[1].header.frame_id,
                                                    Time.from_msg(candidate[1].header.stamp))
                frame=candidate;break
            except Exception as exc:reason=str(exc)
        if frame is None:
            if self.processed_stamp is None or not 0<=now-self.processed_stamp<.9:
                self.publish(self.get_clock().now().to_msg(), [], 'unavailable', reason)
            return
        rgb,depth_msg,color_info,depth_info=frame
        stamp=depth_msg.header.stamp;observed=stamp_seconds(stamp)
        while self.pending and stamp_seconds(self.pending[0][1].header.stamp)<=observed:
            self.pending.popleft()
        try:
            started=time.perf_counter()
            k=registered_camera(rgb,depth_msg,color_info,depth_info)
            if rgb.encoding not in ('rgb8','bgr8') or depth_msg.encoding not in ('32FC1','16UC1'):
                raise ValueError('RGB and depth topic encodings are incompatible')
            if not 64<=rgb.width<=1280 or not 128<=rgb.height<=960:
                raise ValueError('unsupported input resolution (64..1280 by 128..960)')
            bgr, depth = decode_image(rgb), decode_image(depth_msg)
            inference_started = time.perf_counter()
            if self.factory:
                detections = self.factory.detect(bgr)
            elif self.yolo:
                detections = self.yolo.detect(bgr)
            else:
                boxes, scores = self.hog.detectMultiScale(bgr, winStride=(8, 8), padding=(8, 8), scale=1.05)
                detections = [dict(label='person', class_id=0, score=float(np.asarray(score).reshape(-1)[0]),
                                   bbox_xywh=[float(v) for v in box]) for box, score in zip(boxes, scores)
                              if float(np.asarray(score).reshape(-1)[0]) >= self.score_threshold][:32]
            inference_ms = (time.perf_counter()-inference_started)*1000
            self.frames += 1
            self.processed_stamp = observed
            entities, rejected, rejected_class, rejection_reasons = [], 0, 0, []
            t, q = transform.transform.translation, transform.transform.rotation
            for index, detection in enumerate(detections):
                bbox, score, label = detection['bbox_xywh'], detection['score'], detection['label']
                if not allowed_detection(detection, self.allowed_labels):
                    rejected_class += 1
                    continue
                if not np.isfinite(score):
                    continue
                try:
                    point, spread = project_bbox(depth, detection.get('depth_bbox_xywh',bbox), k)
                    position = transform_point(point, [t.x, t.y, t.z], [q.x, q.y, q.z, q.w])
                    metric_width=bbox[2]*point[2]/k[0,0]
                    metric_height=bbox[3]*point[2]/k[1,1]
                    if label=='goods' and not (.18<=metric_width<=1.8 and .16<=metric_height<=1.8):
                        raise ValueError('package dimensions inconsistent with scattered cargo')
                    if label=='person' and not (.25<=metric_width<=1.4 and .8<=metric_height<=2.8):
                        raise ValueError('worker dimensions inconsistent with human model')
                    visible_surface_position=list(position)
                    center_offset=0.
                    if (self.factory or self.yolo) and label in ({'person'}|STORED_CLASSES):
                        # Depth observes the front surface. Centering a full
                        # obstacle disk there double-counts its near half and
                        # can trap an otherwise clear robot beside a carton.
                        # Keep the measured surface as evidence; the center
                        # offset is an explicit shape estimate, not a new depth
                        # measurement or a simulator object coordinate.
                        center_offset=.15 if label=='person' else .04 if label=='board' else min(.4,metric_width*.5)
                        dx,dy=position[0]-t.x,position[1]-t.y
                        distance=np.hypot(dx,dy)
                        if distance>.05:
                            position[0]+=center_offset*dx/distance
                            position[1]+=center_offset*dy/distance
                    if label=='fire' and detection.get('base_pixel'):
                        u,v=detection['base_pixel']
                        ray=[(u-k[0,2])/k[0,0],(v-k[1,2])/k[1,1],1.]
                        endpoint=transform_point(ray,[0.,0.,0.],[q.x,q.y,q.z,q.w])
                        if endpoint[2]>=-.02:raise ValueError('flame base ray does not intersect ground')
                        scale=-t.z/endpoint[2]
                        if not .15<scale<10.:raise ValueError('flame ground intersection out of range')
                        position=[t.x+scale*endpoint[0],t.y+scale*endpoint[1],0.]
                except ValueError as exc:
                    rejected += 1
                    rejection_reasons.append(dict(label=label,reason=str(exc)))
                    continue
                surfaces=sample_surfaces(depth,detection.get('depth_bbox_xywh',bbox),k,
                    [t.x,t.y,t.z],[q.x,q.y,q.z,q.w]) if label in STORED_CLASSES else []
                entities.append(dict(id=f'visual:{self.session}:{stamp.sec}:{stamp.nanosec}:{index}',
                    label=label, aliases=ALIASES.get(label, []), dynamic=True, visible=True,
                    class_id=detection['class_id'], model_sha256=self.yolo.sha256 if self.yolo else None,
                    motion_state='unknown_single_frame', detection_index=index,
                    source='rgbd_visual_observation', detector=self.detector_name,
                    detector_score=score, score_type=self.score_type,
                    bbox_xywh=bbox, optical_frame=depth_msg.header.frame_id,
                    observed_at=observed, ttl_s=1., risk=1. if label=='fire' else .85 if label=='person' else .7,
                    risk_source='configured_class_prior_not_measured',
                    radius={'fire':2.,'pallet':.8,'board':.8}.get(label,.4), radius_source='configured_class_margin_not_measured',
                    surface_samples_map=surfaces,
                    depth_iqr_m=spread, optical_position=point,
                    pose={'position': position, 'orientation': [0., 0., 0., 1.]},
                    orientation_known=False, position_kind=('ground_intersection_of_flame_base' if label=='fire' and detection.get('base_pixel') else
                        'estimated_body_center_from_visible_surface' if (self.factory or self.yolo) and label in ({'person'}|STORED_CLASSES) else 'visible_surface_not_body_center'),
                    visible_surface_position=visible_surface_position,
                    center_offset_m=center_offset,center_offset_source=('configured_thin_board_margin' if label=='board' else 'image_width_shape_estimate_not_directly_measured') if center_offset else None,
                    transform_at_observation={'translation': [t.x, t.y, t.z],
                                              'quaternion_xyzw': [q.x, q.y, q.z, q.w]}))
            if self.now()-observed >= 1.:
                raise ValueError('inference result exceeded observation TTL')
            camera=dict(intrinsics=k.tolist(),translation=[t.x,t.y,t.z],quaternion_xyzw=[q.x,q.y,q.z,q.w],
                        width=rgb.width,height=rgb.height,observed_at=observed)
            clearing=clearance_evidence(depth,k,[t.x,t.y,t.z],[q.x,q.y,q.z,q.w],
                                       self.memory_records,self.mts_session,observed)
            if self.display_frame.get_subscription_count():
                self.display_frame.publish(rgb)
            self.publish(stamp, entities, 'ok', raw_detections=len(detections), rejected_depth=rejected,
                         visibility_camera=camera,clearance_evidence=clearing,
                         survey_depth=conservative_depth(depth),
                         detections_2d=detections, image_width=rgb.width, image_height=rgb.height,
                         rgb_stamp=dict(sec=rgb.header.stamp.sec, nanosec=rgb.header.stamp.nanosec),
                         optical_frame=depth_msg.header.frame_id, inference_ms=inference_ms,
                         rejected_class=rejected_class, allowed_labels=sorted(self.allowed_labels),
                         rejection_reasons=rejection_reasons,
                         processing_ms=(time.perf_counter()-started)*1000,
                         observation_age_ros_s=self.now()-observed)
        except Exception as exc:
            # No stale observation may masquerade as a successful empty detection frame.
            self.publish(self.get_clock().now().to_msg(), [], 'unavailable', str(exc))


def main(args=None):
    rclpy.init(args=args)
    node = RGBDObserver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
