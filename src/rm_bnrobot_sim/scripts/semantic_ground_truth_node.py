#!/usr/bin/python3

"""Publish simulation-only semantic ground truth and RViz markers.

This node deliberately does not make navigation decisions.  It provides a
stable input contract for later perception, semantic-map and costmap tests.
"""

import json
import math
from pathlib import Path

import rclpy
from gazebo_msgs.msg import ModelStates
from geometry_msgs.msg import Point
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray
from tf2_ros import Buffer, TransformListener, TransformException
import yaml
from alignment_monitor import StationaryCalibration, consistency


class SemanticGroundTruthNode(Node):
    """Publish configured regions and Gazebo model poses as semantic facts."""

    def __init__(self):
        super().__init__('semantic_ground_truth')

        self.declare_parameter('scene_file', '')
        self.declare_parameter('publish_rate_hz', 2.0)

        scene_file = Path(str(self.get_parameter('scene_file').value))
        if not scene_file.is_file():
            raise RuntimeError(f'semantic scene file does not exist: {scene_file}')

        with scene_file.open('r', encoding='utf-8') as stream:
            self.scene = yaml.safe_load(stream) or {}

        self.frame_id = str(self.scene.get('frame_id', 'map'))
        self.map_id = str(self.scene.get('map_id', 'unknown'))
        self.regions = list(self.scene.get('regions', []))
        self.dynamic_regions = list(self.scene.get('dynamic_regions', []))
        self.entity_specs = list(self.scene.get('tracked_entities', []))
        self.model_poses = {}
        self.model_twists = {}
        self.model_stamp = None
        self.source_frame = str(self.scene.get('source_frame', 'gazebo_world'))
        self.robot_model = str(self.scene.get('robot_model', 'bngu_sentinel'))
        self.robot_frame = str(self.scene.get('robot_frame', 'base_link'))
        self.alignment_samples = max(3, int(self.scene.get('alignment_samples', 10)))
        self.alignment_max_spread = float(self.scene.get('alignment_max_spread_m', 0.30))
        self.calibration = StationaryCalibration(
            min_samples=self.alignment_samples,
            duration_s=float(self.scene.get('alignment_settle_duration_s', 15.)),
            max_spread_m=min(self.alignment_max_spread,
                float(self.scene.get('alignment_settle_max_spread_m', .08))),
            max_yaw_rad=math.radians(2),
            max_gap_s=max(1.5, 2./max(.1,float(self.scene.get('publish_rate_hz', 2.)))))
        self.world_to_map = None
        self.alignment_quality = {}
        self.alignment_fault = False
        self.alignment_status = {}
        self.last_time_ns = None
        self.last_warning_ns = None
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        latched_qos = QoSProfile(depth=1)
        latched_qos.reliability = ReliabilityPolicy.RELIABLE
        latched_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self.truth_pub = self.create_publisher(
            String, '/semantic_sim/ground_truth', latched_qos)
        self.alignment_pub = self.create_publisher(String, '/semantic_sim/alignment_status', latched_qos)
        self.marker_pub = self.create_publisher(
            MarkerArray, '/semantic_sim/markers', latched_qos)
        self.model_sub = self.create_subscription(
            ModelStates, '/gazebo/model_states', self.model_states_callback, 10)

        configured_rate = float(self.get_parameter('publish_rate_hz').value)
        scene_rate = float(self.scene.get('publish_rate_hz', configured_rate))
        rate_hz = max(0.1, scene_rate)
        self.timer = self.create_timer(1.0 / rate_hz, self.publish_scene)

        self.get_logger().info(
            f'Loaded semantic simulation scene {self.map_id}: '
            f'{len(self.regions)} static regions, '
            f'{len(self.dynamic_regions)} dynamic regions, '
            f'{len(self.entity_specs)} tracked entities')

    def model_states_callback(self, msg: ModelStates):
        self.model_poses = dict(zip(msg.name, msg.pose))
        self.model_twists = dict(zip(msg.name, msg.twist))
        self.model_stamp = self.get_clock().now()

    @staticmethod
    def yaw(q):
        return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                          1.0 - 2.0 * (q.y * q.y + q.z * q.z))

    @staticmethod
    def transform_xy(point, transform):
        tx, ty, yaw = transform
        c, s = math.cos(yaw), math.sin(yaw)
        x, y = float(point[0]), float(point[1])
        return [tx + c * x - s * y, ty + s * x + c * y]

    def alignment_ready(self, now):
        if self.alignment_fault:
            return False
        pose = self.model_poses.get(self.robot_model)
        twist = self.model_twists.get(self.robot_model)
        if pose is None or twist is None or self.model_stamp is None:
            self.calibration.clear()
            self.alignment_status = {'valid':False,'reason':'robot model state unavailable'}
            return False
        age = (now - self.model_stamp).nanoseconds / 1e9
        if age < 0 or age > 0.5:
            self.calibration.clear()
            self.alignment_status = {'valid':False,'reason':'robot model state stale','age_s':age}
            return False
        try:
            tf = self.tf_buffer.lookup_transform(
                self.frame_id, self.robot_frame, rclpy.time.Time())
        except TransformException:
            self.calibration.clear()
            self.alignment_status = {'valid':False,'reason':'map robot TF unavailable'}
            return False
        tf_ns = tf.header.stamp.sec * 1000000000 + tf.header.stamp.nanosec
        if not 0 <= now.nanoseconds - tf_ns <= 1000000000:
            self.calibration.clear()
            self.alignment_status = {'valid':False,'reason':'map robot TF stale','age_s':(now.nanoseconds-tf_ns)/1e9}
            return False
        if self.world_to_map is not None:
            self.alignment_status = consistency(self.world_to_map,
                (pose.position.x,pose.position.y,self.yaw(pose.orientation)),
                (tf.transform.translation.x,tf.transform.translation.y,self.yaw(tf.transform.rotation)))
            if not self.alignment_status['valid']:
                self.alignment_fault = True  # Explicit restart/recalibration; never realign during motion.
                self.alignment_status.update(reason='live alignment residual exceeds limits; restart required',
                    fault_stamp=now.nanoseconds/1e9,calibrated_transform=list(self.world_to_map),
                    calibration_quality=dict(self.alignment_quality))
            return self.alignment_status['valid']
        if math.hypot(twist.linear.x, twist.linear.y) > 0.03 or abs(twist.angular.z) > 0.03:
            self.calibration.clear()
            self.alignment_status = {'valid':False,'reason':'robot not stationary',
                'planar_speed_m_s':math.hypot(twist.linear.x,twist.linear.y),'yaw_speed_rad_s':abs(twist.angular.z)}
            return False
        angle = self.yaw(tf.transform.rotation) - self.yaw(pose.orientation)
        rotated = self.transform_xy([pose.position.x, pose.position.y], (0, 0, angle))
        candidate = (tf.transform.translation.x - rotated[0],
                     tf.transform.translation.y - rotated[1], angle)
        transform, status = self.calibration.observe(now.nanoseconds/1e9, candidate)
        self.alignment_status = status
        if transform is None:
            return False
        tx, ty, yaw = transform
        self.world_to_map = (tx, ty, yaw)
        self.alignment_status = {'valid': True, 'method': 'stationary_robot_pose_calibration'}
        self.alignment_quality = {
            **{k:v for k,v in status.items() if k != 'valid'},
            'calibrated_at': {
                'sec': now.to_msg().sec, 'nanosec': now.to_msg().nanosec},
        }
        self.get_logger().info(
            f'Semantic alignment ready: world->map x={tx:.3f}, y={ty:.3f}, '
            f'yaw={yaw:.4f}, spread={status["max_translation_deviation_m"]:.3f} m, '
            f'stable window={status["stationary_duration_s"]:.1f} s')
        return True

    def dynamic_polygon(self, spec, now_s):
        trajectory = spec.get('trajectory', {})
        start = trajectory.get('start', spec.get('center', [0.0, 0.0]))
        end = trajectory.get('end', start)
        period_s = max(0.1, float(trajectory.get('period_s', 20.0)))
        phase = 0.5 - 0.5 * math.cos(2.0 * math.pi * (now_s % period_s) / period_s)
        center_x = float(start[0]) + (float(end[0]) - float(start[0])) * phase
        center_y = float(start[1]) + (float(end[1]) - float(start[1])) * phase
        size = spec.get('size', [1.0, 1.0])
        half_x = float(size[0]) * 0.5
        half_y = float(size[1]) * 0.5
        return [
            [center_x - half_x, center_y - half_y],
            [center_x + half_x, center_y - half_y],
            [center_x + half_x, center_y + half_y],
            [center_x - half_x, center_y + half_y],
        ]

    def resolved_scene(self):
        now = self.get_clock().now()
        now_s = now.nanoseconds / 1e9
        regions = []

        for region in self.regions:
            resolved = dict(region)
            resolved['polygon'] = [self.transform_xy(p, self.world_to_map)
                                   for p in region.get('polygon', [])]
            resolved['dynamic'] = False
            regions.append(resolved)

        for region in self.dynamic_regions:
            resolved = {key: value for key, value in region.items()
                        if key != 'trajectory'}
            resolved['polygon'] = [self.transform_xy(p, self.world_to_map)
                                   for p in self.dynamic_polygon(region, now_s)]
            if 'center' in resolved:
                resolved['center'] = self.transform_xy(resolved['center'], self.world_to_map)
            resolved['source'] = 'virtual_simulation_region'
            resolved['dynamic'] = True
            regions.append(resolved)

        entities = []
        for spec in self.entity_specs:
            resolved = {key: value for key, value in spec.items()
                        if key != 'model_name'}
            model_name = str(spec.get('model_name', ''))
            pose = self.model_poses.get(model_name)
            resolved['model_name'] = model_name
            fresh = self.model_stamp is not None and 0 <= (now - self.model_stamp).nanoseconds <= 500000000
            resolved['visible'] = pose is not None and fresh
            resolved['source'] = 'gazebo_ground_truth'
            if resolved['visible']:
                xy = self.transform_xy([pose.position.x, pose.position.y], self.world_to_map)
                # Left-multiply the model quaternion by the planar map rotation.
                s, c = math.sin(self.world_to_map[2] / 2), math.cos(self.world_to_map[2] / 2)
                q = pose.orientation
                resolved['pose'] = {
                    'position': [xy[0], xy[1], pose.position.z],
                    'orientation': [
                        c * q.x - s * q.y,
                        c * q.y + s * q.x,
                        c * q.z + s * q.w,
                        c * q.w - s * q.z,
                    ],
                }
            entities.append(resolved)

        stamp = now.to_msg()
        return {
            'schema_version': '1.0',
            'map_id': self.map_id,
            'frame_id': self.frame_id,
            'source': 'simulation_ground_truth',
            'alignment': {
                'valid': True,
                'source_frame': self.source_frame,
                'target_frame': self.frame_id,
                'translation_xy': list(self.world_to_map[:2]),
                'yaw': self.world_to_map[2],
                'method': 'stationary_robot_pose_calibration',
                'quality': self.alignment_quality,
            },
            'stamp': {'sec': stamp.sec, 'nanosec': stamp.nanosec},
            'regions': regions,
            'entities': entities,
        }

    @staticmethod
    def risk_color(marker, risk, alpha):
        risk = min(1.0, max(0.0, float(risk)))
        marker.color.r = risk
        marker.color.g = 1.0 - risk
        marker.color.b = 0.15
        marker.color.a = alpha

    def region_markers(self, region, marker_id, stamp):
        markers = []
        polygon = region.get('polygon', [])
        if len(polygon) < 3:
            return markers

        outline = Marker()
        outline.header.frame_id = self.frame_id
        outline.header.stamp = stamp
        outline.ns = 'semantic_regions'
        outline.id = marker_id
        outline.type = Marker.LINE_STRIP
        outline.action = Marker.ADD
        outline.pose.orientation.w = 1.0
        outline.scale.x = 0.08
        self.risk_color(outline, region.get('risk', 0.0), 0.9)
        for vertex in polygon + [polygon[0]]:
            point = Point()
            point.x = float(vertex[0])
            point.y = float(vertex[1])
            point.z = 0.06
            outline.points.append(point)
        markers.append(outline)

        label = Marker()
        label.header = outline.header
        label.ns = 'semantic_region_labels'
        label.id = marker_id
        label.type = Marker.TEXT_VIEW_FACING
        label.action = Marker.ADD
        label.pose.orientation.w = 1.0
        label.pose.position.x = sum(float(p[0]) for p in polygon) / len(polygon)
        label.pose.position.y = sum(float(p[1]) for p in polygon) / len(polygon)
        label.pose.position.z = 0.35
        label.scale.z = 0.28
        label.color.r = 1.0
        label.color.g = 1.0
        label.color.b = 1.0
        label.color.a = 1.0
        label.text = f"{region.get('label', 'region')} [{region.get('id', marker_id)}]"
        markers.append(label)
        return markers

    def entity_markers(self, entity, marker_id, stamp):
        if not entity.get('visible', False):
            return []

        position = entity['pose']['position']
        marker = Marker()
        marker.header.frame_id = self.frame_id
        marker.header.stamp = stamp
        marker.ns = 'semantic_entities'
        marker.id = marker_id
        marker.type = Marker.CYLINDER
        marker.action = Marker.ADD
        marker.pose.position.x = float(position[0])
        marker.pose.position.y = float(position[1])
        marker.pose.position.z = max(0.05, float(position[2]))
        marker.pose.orientation.w = 1.0
        diameter = 2.0 * float(entity.get('radius', 0.3))
        marker.scale.x = diameter
        marker.scale.y = diameter
        marker.scale.z = 0.15
        self.risk_color(marker, entity.get('risk', 0.5), 0.65)
        return [marker]

    def publish_scene(self):
        now = self.get_clock().now()
        if self.last_time_ns is not None and now.nanoseconds < self.last_time_ns:
            self.world_to_map = None
            self.alignment_quality = {}
            self.alignment_fault = False
            self.alignment_status = {}
            self.calibration.clear()
            self.model_stamp = None
            self.last_warning_ns = None
            self.tf_buffer.clear()
        self.last_time_ns = now.nanoseconds
        ready = self.alignment_ready(now)
        self.alignment_pub.publish(String(data=json.dumps(dict(self.alignment_status,
            valid=ready, latched_fault=self.alignment_fault, map_id=self.map_id, stamp=now.nanoseconds/1e9))))
        if not ready:
            # Notify consumers immediately, rather than silently renewing old alignment.
            invalid = dict(map_id=self.map_id,frame_id=self.frame_id,
                stamp={'sec':now.to_msg().sec,'nanosec':now.to_msg().nanosec},
                alignment=dict(self.alignment_status, valid=False,
                    latched_fault=self.alignment_fault),regions=[],entities=[])
            self.truth_pub.publish(String(data=json.dumps(invalid)))
            if self.last_warning_ns is None or now.nanoseconds - self.last_warning_ns > 5000000000:
                if self.alignment_fault:
                    self.get_logger().error(
                        'Semantic alignment fault is latched: '
                        f'{self.alignment_status.get("reason", "pose consistency lost")}; '
                        f'position residual={self.alignment_status.get("position_residual_m", 0.):.3f} m. '
                        'Waiting will not recalibrate it; verify localization before restarting the simulation.')
                else:
                    self.get_logger().info(
                        'Waiting for fresh Gazebo model states and stable map->base_link: '
                        f'{self.alignment_status.get("reason", "initializing")}. '
                        'Keep the robot stationary for semantic alignment.')
                self.last_warning_ns = now.nanoseconds
            return
        scene = self.resolved_scene()

        truth = String()
        truth.data = json.dumps(scene, ensure_ascii=False, separators=(',', ':'))
        self.truth_pub.publish(truth)

        stamp = self.get_clock().now().to_msg()
        marker_array = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        marker_array.markers.append(clear)

        marker_id = 0
        for region in scene['regions']:
            marker_array.markers.extend(
                self.region_markers(region, marker_id, stamp))
            marker_id += 1
        for entity in scene['entities']:
            marker_array.markers.extend(
                self.entity_markers(entity, marker_id, stamp))
            marker_id += 1
        self.marker_pub.publish(marker_array)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = SemanticGroundTruthNode()
        rclpy.spin(node)
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
