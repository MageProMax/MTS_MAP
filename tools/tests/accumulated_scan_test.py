#!/usr/bin/env python3
"""ROS message + projection regression for the actual accumulated scan node."""
import sys,math
from pathlib import Path
from types import SimpleNamespace
import numpy as np
import rclpy
from rclpy.time import Time
from geometry_msgs.msg import TransformStamped
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Header
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'src/rm_bringup/real_bringup/scripts'))
from accumulated_scan import AccumulatedScan,project
rclpy.init();node=AccumulatedScan()
try:
    # Missing bins stay invalid; nearer surface wins, high/low returns excluded.
    ranges=project(np.array([[2,0,.2],[3,0,.2],[1,0,2.],[1,0,-.1]]),math.pi/180,.1,.7)
    assert np.count_nonzero(np.isfinite(ranges))==1
    assert abs(np.nanmin(ranges)-2)<1e-6
    # Moving sensor observes the same world wall. Historical clouds must end
    # at x=3-current_x, not multiple ghost walls in the new base frame.
    output=[];node.pub=SimpleNamespace(publish=output.append)
    node.history=.6;node.period=.1
    start=node.get_clock().now().nanoseconds*1e-9-.4
    translations={}
    class Buffer:
        def lookup_transform(self,target,source,stamp):
            transform=TransformStamped();transform.transform.rotation.w=1.
            transform.transform.translation.x=translations[stamp.nanoseconds]
            return transform
    node.buffer=Buffer()
    for i in range(11):
        stamp=Time(seconds=start+i*.05).to_msg();x=i*.03
        translations[Time.from_msg(stamp).nanoseconds]=x
        cloud=create_cloud_xyz32(Header(stamp=stamp,frame_id='base_link'),[[3-x,y,.3] for y in np.linspace(-2,2,100)])
        node.pending.append(cloud)
        # The fake clock follows acquisition time (no ROS network required).
        node.get_clock=lambda i=i:SimpleNamespace(now=lambda:Time(seconds=start+i*.05+.01))
        node.tick()
    assert output
    scan=output[-1];valid=np.isfinite(scan.ranges);angles=scan.angle_min+np.arange(len(scan.ranges))*scan.angle_increment
    xwall=np.asarray(scan.ranges)[valid]*np.cos(angles[valid]);assert np.max(abs(xwall-(3-translations[Time.from_msg(scan.header.stamp).nanoseconds])))<.04
    assert scan.header.frame_id=='base_link'
    print('PASS structured PointCloud2 decoding, unknown bins, height filter, nearest obstacle and motion-compensated wall')
finally:
    node.destroy_node();rclpy.shutdown()
