#!/usr/bin/env python3
"""Capture synchronized RGB-D/TF for offline annotation, without detector labels."""
import argparse
import json
import time
from pathlib import Path
import cv2
import numpy as np
import rclpy
import message_filters
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, CameraInfo
from tf2_ros import Buffer, TransformListener
from rm_visual_perception.core import decode_image, registered_camera


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output-dir', required=True)
    args = parser.parse_args()
    folder = Path(args.output_dir)
    folder.mkdir(parents=True, exist_ok=False)
    rclpy.init()
    node = Node('visual_annotation_capture')
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    subscribers = [message_filters.Subscriber(node, typ, topic, qos_profile=qos_profile_sensor_data)
        for typ, topic in ((Image, '/camera/color/image_raw'), (Image, '/camera/depth/image_raw'),
                          (CameraInfo, '/camera/color/camera_info'), (CameraInfo, '/camera/depth/camera_info'))]
    sync = message_filters.ApproximateTimeSynchronizer(subscribers, 8, .03)
    frames = []
    sync.registerCallback(lambda *msgs: frames.append(msgs))
    deadline = time.monotonic()+15
    try:
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.05)
            if not frames:
                continue
            rgb, depth, color_info, depth_info = frames[-1]
            frames.clear()
            try:
                k = registered_camera(rgb, depth, color_info, depth_info)
                tf = buffer.lookup_transform('map', depth.header.frame_id, Time.from_msg(depth.header.stamp))
            except Exception:
                continue
            t, q = tf.transform.translation, tf.transform.rotation
            if not cv2.imwrite(str(folder/'rgb.png'), decode_image(rgb)):
                raise RuntimeError('failed to save RGB image')
            np.save(folder/'depth.npy', decode_image(depth), allow_pickle=False)
            data = dict(annotation_status='REQUIRES_HUMAN_ANNOTATION', frames=[dict(
                image='rgb.png', depth_npy='depth.npy',
                image_stamp=dict(sec=depth.header.stamp.sec, nanosec=depth.header.stamp.nanosec),
                intrinsics=k.tolist(), optical_to_map={'translation': [t.x, t.y, t.z],
                'quaternion_xyzw': [q.x, q.y, q.z, q.w]}, annotations=[])])
            with open(folder/'manifest.json', 'x') as stream:
                json.dump(data, stream, indent=2)
            print(folder/'manifest.json')
            return
        raise TimeoutError('no synchronized frame and observation-time map TF')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
