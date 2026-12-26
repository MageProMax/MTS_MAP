#!/usr/bin/python3
"""Synthetic RGB-D/TF test, with explicit detector stub for positive geometry.

Blank-image branch uses real HOG. Stub branches do NOT measure detection quality.
"""
import json
import time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import TransformStamped
from std_msgs.msg import String
from tf2_ros import StaticTransformBroadcaster
from rm_visual_perception.node import RGBDObserver
from rm_visual_perception.bridge import VisualSceneBridge
from rm_semantic_memory.node import MemoryNode


class FixedBoxDetector:
    """Deliberate test double: never used by the production launch."""
    def detectMultiScale(self, image, **kwargs):
        assert image.shape == (256, 128, 3)
        return np.array([[32, 64, 64, 128]]), np.array([2.])


class ExcludedClassDetector:
    sha256 = 'test-double-not-a-real-weight'

    def detect(self, image):
        return [dict(label='airplane', class_id=4, score=.9, bbox_xywh=[32, 64, 64, 128])]


class Fixture(Node):
    def __init__(self):
        super().__init__('visual_fixture')
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.truth = self.create_publisher(String, '/semantic_sim/ground_truth', qos)
        self.rgb = self.create_publisher(Image, '/camera/color/image_raw', qos_profile_sensor_data)
        self.depth = self.create_publisher(Image, '/camera/depth/image_raw', qos_profile_sensor_data)
        self.cinfo = self.create_publisher(CameraInfo, '/camera/color/camera_info', qos_profile_sensor_data)
        self.dinfo = self.create_publisher(CameraInfo, '/camera/depth/camera_info', qos_profile_sensor_data)
        self.query = self.create_publisher(String, '/semantic_memory/query', 10)
        self.responses, self.observations, self.scenes = [], [], []
        self.create_subscription(String, '/semantic_memory/result',
                                 lambda m:self.responses.append(json.loads(m.data)), 10)
        self.create_subscription(String, '/semantic_vision/observations',
                                 lambda m:self.observations.append(json.loads(m.data)), qos)
        self.create_subscription(String, '/semantic_scene/current',
                                 lambda m:self.scenes.append(json.loads(m.data)), qos)
        self.broadcaster = StaticTransformBroadcaster(self)
        tf = TransformStamped()
        tf.header.frame_id, tf.child_frame_id = 'map', 'camera_optical_link'
        tf.header.stamp = self.get_clock().now().to_msg()
        tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = 1., 2., 3.
        tf.transform.rotation.w = 1.
        self.broadcaster.sendTransform(tf)
        self.emit_images, self.valid_depth, self.frame = True, True, 'camera_optical_link'
        self.create_timer(.1, self.publish)

    def publish(self):
        stamp = self.get_clock().now().to_msg()
        self.truth.publish(String(data=json.dumps(dict(map_id='custom_room_v1', frame_id='map',
            stamp=dict(sec=stamp.sec, nanosec=stamp.nanosec), alignment={'valid': True},
            regions=[dict(id='work', label='workspace', aliases=['工作区'], risk=.1,
                traversability='normal', polygon=[[0, 0], [5, 0], [5, 5], [0, 5]]),
                dict(id='virtual_crowd', dynamic=True, risk=.9, polygon=[[0, 0], [1, 0], [1, 1]])],
            entities=[dict(id='truth_box', visible=True, risk=.7, pose={'position': [0, 0, 0]})]))))
        if not self.emit_images:
            return
        rgb, depth, info = Image(), Image(), CameraInfo()
        for msg in (rgb, depth, info):
            msg.header.stamp, msg.header.frame_id = stamp, self.frame
            msg.width, msg.height = 128, 256
        rgb.encoding, rgb.step = 'rgb8', 128*3
        rgb.data = np.zeros((256, 128, 3), dtype=np.uint8).tobytes()
        depth.encoding, depth.step = '32FC1', 128*4
        depth.data = np.full((256, 128), 2. if self.valid_depth else 0., dtype=np.float32).tobytes()
        info.k = [100., 0., 64., 0., 100., 128., 0., 0., 1.]
        info.d = [0.]*5
        self.rgb.publish(rgb); self.depth.publish(depth)
        self.cinfo.publish(info); self.dinfo.publish(info)


def main():
    rclpy.init(args=['--ros-args', '-p', 'db_path:=":memory:"', '-p', 'scene_topic:=/semantic_scene/current'])
    fixture, observer, bridge, memory = Fixture(), RGBDObserver(), VisualSceneBridge(), MemoryNode()
    executor = SingleThreadedExecutor()
    for node in (fixture, observer, bridge, memory):
        executor.add_node(node)

    def wait(predicate, seconds=8.):
        deadline = time.monotonic()+seconds
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=.02)
            if predicate(): return
        raise AssertionError('timeout; observations='+str(fixture.observations[-1:])+' memory_error='+str(memory.last_error))

    def query(rid, kind='entity'):
        fixture.query.publish(String(data=json.dumps(dict(request_id=rid, map_id='custom_room_v1', kind=kind))))
        wait(lambda:any(r['request_id'] == rid for r in fixture.responses))
        return next(r for r in fixture.responses if r['request_id'] == rid)

    try:
        wait(lambda:observer.frames > 1 and memory.received > 3)
        assert fixture.observations[-1]['status'] == 'ok'
        assert query('blank')['results'] == []
        assert [r['fact']['id'] for r in query('regions', 'region')['results']] == ['work']
        print('PASS real HOG blank frame, no simulator entity/crowd leakage', flush=True)

        observer.hog = FixedBoxDetector()
        wait(lambda:fixture.scenes and bool(fixture.scenes[-1]['entities']))
        wait(lambda:memory.received > 8)
        rows = query('positive')['results']
        assert len(rows) == 1, rows
        np.testing.assert_allclose(rows[0]['fact']['pose']['position'], [1., 2., 5.])
        assert rows[0]['source'] == 'rgbd_visual_observation'
        assert rows[0]['valid_until'] == rows[0]['observed_at']+1.
        print('PASS injected detection -> depth -> timestamped TF -> scene -> ROS memory query', flush=True)

        observer.yolo = ExcludedClassDetector()
        wait(lambda: fixture.observations[-1].get('rejected_class') == 1)
        frame = fixture.observations[-1]
        assert frame['entities'] == [] and frame['detections_2d'][0]['label'] == 'airplane'
        received = memory.received
        wait(lambda: memory.received > received+3)
        assert query('excluded_class')['results'] == []
        print('PASS excluded class remains in raw evaluation output but cannot enter semantic memory', flush=True)
        observer.yolo = None
        wait(lambda: bool(fixture.observations[-1]['entities']))

        fixture.valid_depth = False
        wait(lambda:fixture.observations[-1]['status'] == 'ok' and not fixture.observations[-1]['entities'])
        wait(lambda:not fixture.scenes[-1]['entities'])
        # Wait for latest composed frame to be ingested, not a previous positive snapshot.
        received = memory.received
        wait(lambda:memory.received > received+2)
        assert query('invalid_depth')['results'] == []
        print('PASS invalid depth removes observations, no truth fallback', flush=True)

        fixture.valid_depth, fixture.frame = True, 'missing_optical_tf'
        wait(lambda:fixture.observations[-1]['status'] == 'unavailable')
        print('PASS missing observation-time TF fails closed', flush=True)

        fixture.frame = 'camera_optical_link'
        wait(lambda:bool(fixture.observations[-1]['entities']))
        fixture.emit_images = False
        wait(lambda:fixture.observations[-1]['status'] == 'unavailable')
        received = memory.received
        wait(lambda:memory.received > received+3)
        assert query('dropout')['results'] == []
        assert query('manual_survives', 'region')['results']
        print('PASS image dropout expires entities, retains explicitly manual regions', flush=True)
        print('ALL VISUAL ROS FIXTURE CHECKS PASSED (positive detector is a test double)', flush=True)
    finally:
        executor.shutdown()
        for node in (memory, bridge, observer, fixture): node.destroy_node()
        memory.store.close()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
