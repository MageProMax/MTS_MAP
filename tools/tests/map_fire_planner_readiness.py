#!/usr/bin/env python3
"""Isolated real Nav2 planner check: no MTS publisher, old versus no-MTS config.

Run after sourcing the workspace, with an unused ROS_DOMAIN_ID. Publishes a
synthetic scan and static TF only in that domain; never drives a robot.
"""
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time

import numpy as np
from PIL import Image
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from geometry_msgs.msg import TransformStamped
from lifecycle_msgs.srv import ChangeState
from nav_msgs.msg import OccupancyGrid
from nav2_msgs.action import ComputePathToPose
from sensor_msgs.msg import LaserScan
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Header
from tf2_ros import StaticTransformBroadcaster

ROOT = Path(__file__).resolve().parents[2]
MAPS = ROOT / 'src/rm_bnrobot_nav/maps/map_fire'
OUT = ROOT / 'artifacts/map_fire_validation/planner_readiness'


def run_case(config, name, expect_path):
    OUT.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = rclpy.create_node('map_fire_planner_fixture')
    log = (OUT / (name + '.log')).open('w')
    proc = subprocess.Popen([
        '/opt/ros/humble/lib/nav2_planner/planner_server',
        '--ros-args', '--params-file', str(config)],
        stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    try:
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        maps = node.create_publisher(OccupancyGrid, '/map', qos)
        scan_pub = node.create_publisher(LaserScan, '/scan', 10)
        cloud_pub = node.create_publisher(PointCloud2, '/fastlio2/body_cloud', 10)
        tf = StaticTransformBroadcaster(node)
        transform = TransformStamped()
        transform.header.frame_id = 'map'; transform.child_frame_id = 'nav_base_link'
        transform.transform.translation.x = -.8; transform.transform.translation.y = -17.4
        transform.transform.rotation.w = 1.
        tf.sendTransform(transform)
        sensor = TransformStamped()
        sensor.header.frame_id = 'nav_base_link'; sensor.child_frame_id = 'livox_frame'
        sensor.transform.translation.z = .33; sensor.transform.rotation.w = 1.
        tf.sendTransform([transform, sensor])
        raster = np.asarray(Image.open(MAPS / 'map.pgm'))[::-1]
        grid = OccupancyGrid(); grid.header.frame_id = 'map'
        grid.info.resolution = .05; grid.info.width = grid.info.height = 800
        grid.info.origin.position.x = grid.info.origin.position.y = -20.
        grid.info.origin.orientation.w = 1.
        grid.data = np.where(raster == 0, 100, 0).astype(np.int8).ravel().tolist()
        maps.publish(grid)
        scan = LaserScan(); scan.header.frame_id = 'nav_base_link'
        scan.angle_min = -math.pi; scan.angle_max = math.pi
        scan.angle_increment = math.pi / 180.; scan.range_min = .3; scan.range_max = 10.
        scan.scan_time = .1; scan.ranges = [float('inf')] * 361
        def publish_scan():
            scan.header.stamp = node.get_clock().now().to_msg(); scan_pub.publish(scan)
            cloud_pub.publish(create_cloud_xyz32(
                Header(stamp=scan.header.stamp, frame_id='nav_base_link'), [[3., 0., .4]]))
        timer = node.create_timer(.05, publish_scan)
        def wait(future, seconds):
            end = time.monotonic() + seconds
            while not future.done() and time.monotonic() < end:
                assert proc.poll() is None, 'planner exited'
                rclpy.spin_once(node, timeout_sec=.05)
            return future.done()
        lifecycle = node.create_client(ChangeState, '/planner_server/change_state')
        assert lifecycle.wait_for_service(timeout_sec=15)
        for transition in [1, 3]:
            request = ChangeState.Request(); request.transition.id = transition
            future = lifecycle.call_async(request)
            assert wait(future, 15) and future.result().success, 'lifecycle failed'
        client = ActionClient(node, ComputePathToPose, '/compute_path_to_pose')
        assert client.wait_for_server(timeout_sec=5)
        goal = ComputePathToPose.Goal(); goal.planner_id = 'GridBased'
        goal.goal.header.frame_id = 'map'; goal.goal.pose.position.x = -.8
        goal.goal.pose.position.y = -16.4; goal.goal.pose.orientation.w = 1.
        future = client.send_goal_async(goal)
        assert wait(future, 5) and future.result().accepted
        result = future.result().get_result_async()
        completed = wait(result, 8 if expect_path else 3)
        report = {'completed': completed, 'semantic_grid_publishers': node.count_publishers('/semantic_risk/grid')}
        if completed:
            report.update(status=result.result().status,
                          path_poses=len(result.result().result.path.poses))
        assert report['semantic_grid_publishers'] == 0
        if expect_path:
            assert completed and report['status'] == 4 and report['path_poses'] > 1, report
        else:
            assert not completed, report
        return report
    finally:
        if proc.poll() is None: os.killpg(proc.pid, signal.SIGINT)
        try: proc.wait(timeout=3)
        except subprocess.TimeoutExpired: os.killpg(proc.pid, signal.SIGKILL); proc.wait()
        node.destroy_node(); rclpy.shutdown(); log.close()


if __name__ == '__main__':
    assert os.environ.get('ROS_DOMAIN_ID'), 'Set an unused ROS_DOMAIN_ID'
    results = {
        'old_risk_layer_enabled': run_case(ROOT / 'src/rm_bringup/real_bringup/config/real_nav2_params_3d.yaml', 'old', False),
        'new_no_mts': run_case(MAPS / 'nav2_params_no_mts.yaml', 'no_mts', True),
    }
    (OUT / 'result.json').write_text(json.dumps(results, indent=2) + '\n')
    print(json.dumps(results, indent=2))
