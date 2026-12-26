#!/usr/bin/python3
"""Real semantic publisher with synthetic fresh model/TF data; no Gazebo or cloud."""
import json
import sys
import tempfile
import time
from pathlib import Path
import yaml
import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import QoSProfile,DurabilityPolicy
from gazebo_msgs.msg import ModelStates
from geometry_msgs.msg import Pose,Twist,TransformStamped
from std_msgs.msg import String
from tf2_ros import TransformBroadcaster
from semantic_ground_truth_node import SemanticGroundTruthNode


def main():
    root=Path(__file__).resolve().parents[3]
    with tempfile.TemporaryDirectory() as folder:
        scene=yaml.safe_load((root/'src/rm_bnrobot_sim/config/semantic_scene.yaml').read_text())
        scene.update(alignment_samples=3,publish_rate_hz=10.,alignment_settle_duration_s=.2)
        config=Path(folder)/'scene.yaml';config.write_text(yaml.safe_dump(scene))
        rclpy.init(args=['--ros-args','-p','scene_file:='+str(config)])
        fixture=Node('alignment_fixture');semantic=SemanticGroundTruthNode()
        publisher=fixture.create_publisher(ModelStates,'/gazebo/model_states',10)
        tf=TransformBroadcaster(fixture);emit_tf=[True];x=[1.]
        qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        statuses=[];snapshots=[]
        fixture.create_subscription(String,'/semantic_sim/alignment_status',lambda m:statuses.append(json.loads(m.data)),qos)
        fixture.create_subscription(String,'/semantic_sim/ground_truth',lambda m:snapshots.append(json.loads(m.data)),qos)
        def tick():
            pose=Pose();pose.orientation.w=1.
            state=ModelStates();state.name=['bngu_sentinel'];state.pose=[pose];state.twist=[Twist()];publisher.publish(state)
            if emit_tf[0]:
                transform=TransformStamped();transform.header.frame_id='map';transform.child_frame_id='base_link'
                transform.header.stamp=fixture.get_clock().now().to_msg()
                transform.transform.translation.x=x[0];transform.transform.translation.y=2.;transform.transform.rotation.w=1.;tf.sendTransform(transform)
        fixture.create_timer(.05,tick)
        executor=SingleThreadedExecutor();executor.add_node(fixture);executor.add_node(semantic)
        def wait(predicate,timeout=8.):
            deadline=time.monotonic()+timeout
            while time.monotonic()<deadline:
                executor.spin_once(timeout_sec=.02)
                if predicate():return
            raise AssertionError('alignment fixture timeout '+str(statuses[-3:]))
        try:
            wait(lambda:statuses and statuses[-1]['valid'])
            assert semantic.alignment_quality['sample_count']>=3
            assert semantic.alignment_quality['stationary_duration_s']>=.2-1e-9
            emit_tf[0]=False;wait(lambda:statuses and not statuses[-1]['valid'])
            assert not statuses[-1]['latched_fault']
            emit_tf[0]=True;wait(lambda:statuses[-1]['valid'])
            x[0]=2.;wait(lambda:statuses[-1].get('latched_fault'))
            assert not statuses[-1]['valid']
            wait(lambda:snapshots and not snapshots[-1]['alignment']['valid'])
            x[0]=1.;deadline=time.monotonic()+.5
            while time.monotonic()<deadline:executor.spin_once(timeout_sec=.02)
            assert statuses[-1]['latched_fault'] and not statuses[-1]['valid']
            (root/'artifacts/p0_p1/alignment_monitor_validation.json').write_text(json.dumps(dict(
                scope='real_semantic_publisher_synthetic_pose',stationary_calibration=True,
                stale_tf_invalid=True,fresh_tf_recovers=True,jump_latched=True,invalid_scene_published=True,
                independent_landmark_accuracy=None),indent=2)+'\n')
            print('PASS live alignment calibration, stale TF, fresh recovery, jump latch and immediate invalid scene',flush=True)
        finally:
            semantic.destroy_node();fixture.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()
