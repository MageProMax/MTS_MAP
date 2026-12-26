#!/usr/bin/python3
"""Real TF receiver regression: a busy task callback must not age its TF buffer."""
import json
import threading
import time
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster
from rm_semantic_navigation.node import SemanticNavigation
from rm_semantic_navigation.grounding import Grid


def main():
    rclpy.init(args=['--ros-args','-p','require_motion_guard:=false',
                    '-p','require_risk_layer:=false','-p','require_alignment_quality:=false'])
    fixture=Node('tf_busy_callback_fixture');nav=SemanticNavigation();broadcaster=TransformBroadcaster(fixture)
    fixture_executor=SingleThreadedExecutor();fixture_executor.add_node(fixture)
    nav_executor=SingleThreadedExecutor();nav_executor.add_node(nav);result={}
    def publish():
        msg=TransformStamped();msg.header.frame_id='map';msg.child_frame_id='base_link'
        msg.header.stamp=fixture.get_clock().now().to_msg();msg.transform.rotation.w=1.
        broadcaster.sendTransform(msg)
    fixture.create_timer(.03,publish)
    thread=threading.Thread(target=fixture_executor.spin);thread.start()
    nav.grid=Grid(40,40,.1,(-2.,-2.),0.,[0]*1600)
    def busy():
        timer.cancel()
        # Stand-in for bounded CPU work in an otherwise serial task callback.
        time.sleep(1.5)
        nav.grid_wall=time.monotonic();nav.grid_stamp=nav.now()
        try:
            result['pose']=nav.sensors()
            result['state']='PASSED'
        except Exception as exc:result.update(state='FAILED',reason=str(exc))
    timer=nav.create_timer(1.,busy)
    try:
        deadline=time.monotonic()+8.
        while not result and time.monotonic()<deadline:nav_executor.spin_once(timeout_sec=.05)
        assert result.get('state')=='PASSED',result
        root=Path(__file__).resolve().parents[3]
        (root/'artifacts/remap_20261010/tf_receiver_validation.json').write_text(json.dumps(dict(
            **result,blocked_callback_wall_s=1.5,tf_freshness_limit_s=1.,scope='real TF; synthetic pose; no navigation'),indent=2)+'\n')
        print('PASS fresh TF received during 1.5s serial task callback; 1.0s freshness limit unchanged')
    finally:
        fixture_executor.shutdown();thread.join();nav_executor.shutdown()
        nav.destroy_node();fixture.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()
