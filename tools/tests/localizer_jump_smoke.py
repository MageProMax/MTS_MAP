#!/usr/bin/env python3
"""Isolated synthetic ROS integration test; requires sourced workspace and ros2_env.
Run with an unused ROS_DOMAIN_ID. Starts only localizer, never robot control.
"""
import os
import random
import signal
import struct
import subprocess
import tempfile
import time
from pathlib import Path

import rclpy
from interface.srv import Relocalize
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2, PointField
from tf2_msgs.msg import TFMessage


def main():
    if not os.environ.get('ROS_DOMAIN_ID'):
        raise RuntimeError('Set an unused ROS_DOMAIN_ID for isolation')
    random.seed(41)
    points = [(x + random.uniform(-0.06, 0.06),
               y + random.uniform(-0.06, 0.06),
               z + random.uniform(-0.06, 0.06))
              for x, y, z in [(0, 0, 0), (3, 0, 1), (0, 4, 2), (3, 4, 0)]
              for _ in range(150)]
    with tempfile.TemporaryDirectory(prefix='localizer_jump_') as tmp:
        pcd = Path(tmp) / 'map.pcd'
        pcd.write_text('VERSION .7\nFIELDS x y z intensity\nSIZE 4 4 4 4\n'
                       'TYPE F F F F\nCOUNT 1 1 1 1\n'
                       f'WIDTH {len(points)}\nHEIGHT 1\nPOINTS {len(points)}\nDATA ascii\n'
                       + ''.join(f'{x} {y} {z} 1\n' for x, y, z in points))
        log_path = Path(tmp) / 'localizer.log'
        with log_path.open('w') as log:
            process = subprocess.Popen([
                'ros2', 'run', 'localizer', 'localizer_node', '--ros-args',
                '-r', '__ns:=/jump_test', '-p', 'auto_relocalize:=true',
                '-p', f'map_path:={pcd}', '-p', 'cloud_topic:=/jump_test/cloud',
                '-p', 'odom_topic:=/jump_test/odom',
                '-p', 'registration_method:='+os.environ.get('LOCALIZER_TEST_BACKEND','gicp'),
                '-p', 'accumulation_seconds:=0.0', '-p', 'accumulation_voxel:=0.01',
                '-p', 'rough_max_iteration:=50', '-p', 'refine_max_iteration:=50',
                '-p', 'rough_scan_resolution:=0.02', '-p', 'rough_map_resolution:=0.02',
                '-p', 'refine_scan_resolution:=0.01', '-p', 'refine_map_resolution:=0.01'],
                stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            rclpy.init()
            node = rclpy.create_node('jump_test_driver')
            clouds = node.create_publisher(PointCloud2, '/jump_test/cloud', 10)
            odoms = node.create_publisher(Odometry, '/jump_test/odom', 10)
            transforms = []
            node.create_subscription(TFMessage, '/tf', lambda msg: transforms.extend(
                t for t in msg.transforms if t.header.frame_id == 'map'
                and t.child_frame_id == 'odom'), 100)

            def feed(shift, odom_x=0.0, seconds=2.0):
                transforms.clear()
                end = time.monotonic() + seconds
                while time.monotonic() < end:
                    assert process.poll() is None, log_path.read_text()
                    stamp = node.get_clock().now().to_msg()
                    cloud = PointCloud2()
                    cloud.header.stamp, cloud.header.frame_id = stamp, 'base_link'
                    cloud.height, cloud.width = 1, len(points)
                    cloud.fields = [PointField(name=name, offset=i * 4,
                                               datatype=PointField.FLOAT32, count=1)
                                    for i, name in enumerate(('x', 'y', 'z', 'intensity'))]
                    cloud.point_step, cloud.row_step = 16, len(points) * 16
                    cloud.is_dense = True
                    cloud.data = b''.join(struct.pack('<ffff', x-shift, y, z, 1.)
                                          for x, y, z in points)
                    odom = Odometry()
                    odom.header.stamp, odom.header.frame_id = stamp, 'odom'
                    odom.child_frame_id = 'base_link'
                    odom.pose.pose.orientation.w = 1.
                    odom.pose.pose.position.x = odom_x
                    clouds.publish(cloud)
                    odoms.publish(odom)
                    rclpy.spin_once(node, timeout_sec=0.05)
                    time.sleep(0.03)
                assert transforms, 'No map->odom received'
                return transforms[-1].transform.translation.x

            try:
                initial = feed(0., seconds=4.)
                assert abs(initial) < 0.03, initial
                held = feed(0.45)
                assert abs(held) < 0.03, held
                assert 'Rejected ICP correction' in log_path.read_text(), log_path.read_text()
                # True robot motion agrees with odometry and must stay accepted.
                moving = feed(0.6, odom_x=0.6)
                assert abs(moving) < 0.03, moving
                client = node.create_client(Relocalize, '/jump_test/relocalize')
                assert client.wait_for_service(timeout_sec=3.)
                request = Relocalize.Request()
                request.pcd_path = str(pcd)
                request.x = 0.45
                future = client.call_async(request)
                rclpy.spin_until_future_complete(node, future, timeout_sec=4.)
                assert future.done() and future.result().success
                relocated = feed(0.45)
                assert abs(relocated-0.45) < 0.03, relocated
                print(f'PASS initial={initial:.4f}, rejected_jump={held:.4f}, '
                      f'normal_motion_offset={moving:.4f}, manual_relocalization={relocated:.4f}')
            finally:
                node.destroy_node()
                rclpy.shutdown()
                os.killpg(process.pid, signal.SIGINT)
                try:
                    process.wait(timeout=5.)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait()
                print(log_path.read_text())


if __name__ == '__main__':
    main()
