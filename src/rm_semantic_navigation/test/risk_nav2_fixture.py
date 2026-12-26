#!/usr/bin/python3
"""Real Nav2 plugin/planner contrast over synthetic map; no Gazebo/model call."""
import json
import math
import subprocess
import time
from pathlib import Path
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile,DurabilityPolicy
from geometry_msgs.msg import PoseStamped,TransformStamped
from nav_msgs.msg import OccupancyGrid
from nav2_msgs.action import ComputePathToPose
from lifecycle_msgs.srv import ChangeState
from lifecycle_msgs.msg import Transition
from std_msgs.msg import String
from tf2_ros import TransformBroadcaster
from rm_semantic_navigation.risk_node import SemanticRisk


class Fixture(Node):
    def __init__(self):
        super().__init__('risk_nav2_fixture')
        qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.maps=self.create_publisher(OccupancyGrid,'/map',qos)
        self.scenes=self.create_publisher(String,'/semantic_sim/ground_truth',qos)
        self.tf=TransformBroadcaster(self)
        self.costmap=None;self.risk=False;self.expired=False;self.emit=True;self.observed=0.
        self.create_subscription(OccupancyGrid,'/global_costmap/costmap',self.on_map,qos)
        self.create_timer(.05,self.tick)
        self.planner=ActionClient(self,ComputePathToPose,'/compute_path_to_pose')
        self.lifecycle=self.create_client(ChangeState,'/planner_server/change_state')
    def on_map(self,msg):self.costmap=msg
    def tick(self):
        now=self.get_clock().now().to_msg();seconds=now.sec+now.nanosec/1e9
        tf=TransformStamped();tf.header.frame_id='map';tf.child_frame_id='base_link';tf.header.stamp=now
        tf.transform.translation.x=1.;tf.transform.translation.y=4.;tf.transform.rotation.w=1.;self.tf.sendTransform(tf)
        grid=OccupancyGrid();grid.header.frame_id='map';grid.header.stamp=now
        grid.info.width=100;grid.info.height=80;grid.info.resolution=.1;grid.info.origin.orientation.w=1.
        grid.data=[0]*8000;grid.data[5*100+5]=100;grid.data[5*100+95]=-1;self.maps.publish(grid)
        if self.emit:
            regions=[]
            if self.risk:
                regions=[dict(id='crowd',risk=.85,traversability='avoid',dynamic=True,
                    polygon=[[4,3],[6,3],[6,5],[4,5]], observed_at=self.observed if self.expired else seconds,ttl_s=.8)]
            self.scenes.publish(String(data=json.dumps(dict(map_id='custom_room_v1',frame_id='map',
                stamp={'sec':now.sec,'nanosec':now.nanosec},alignment={'valid':True},regions=regions,entities=[]))))


def main():
    rclpy.init()
    fixture,risk=Fixture(),SemanticRisk()
    executor=SingleThreadedExecutor();executor.add_node(fixture);executor.add_node(risk)
    root=Path(__file__).resolve().parents[3]
    log=(root/'artifacts/p0_p1/risk_nav2_server.log').open('w')
    process=subprocess.Popen(['/opt/ros/humble/lib/nav2_planner/planner_server','--ros-args','--params-file',str(Path(__file__).with_name('risk_nav2_params.yaml'))],stdout=log,stderr=subprocess.STDOUT)
    def wait(predicate,timeout=15.):
        deadline=time.monotonic()+timeout
        while time.monotonic()<deadline:
            executor.spin_once(timeout_sec=.02)
            if predicate():return
            if process.poll() is not None:raise AssertionError('planner server exited; inspect risk_nav2_server.log')
        raise AssertionError('timed out waiting for risk/Nav2 state')
    def pause(seconds):
        start=time.monotonic();wait(lambda:time.monotonic()-start>=seconds,seconds+2)
    def pose(x,y):
        p=PoseStamped();p.header.frame_id='map';p.header.stamp=fixture.get_clock().now().to_msg()
        p.pose.position.x=x;p.pose.position.y=y;p.pose.orientation.w=1.;return p
    def plan():
        goal=ComputePathToPose.Goal();goal.start=pose(1.,4.);goal.goal=pose(9.,4.);goal.use_start=True;goal.planner_id='GridBased'
        future=fixture.planner.send_goal_async(goal);wait(future.done)
        handle=future.result();assert handle.accepted
        future=handle.get_result_async();wait(future.done)
        result=future.result();assert result.status==4
        points=[(p.pose.position.x,p.pose.position.y) for p in result.result.path.poses]
        return dict(points=points,length_m=sum(math.dist(a,b) for a,b in zip(points,points[1:])))
    try:
        wait(lambda:fixture.lifecycle.service_is_ready())
        for transition in (Transition.TRANSITION_CONFIGURE,Transition.TRANSITION_ACTIVATE):
            request=ChangeState.Request();request.transition.id=transition
            future=fixture.lifecycle.call_async(request);wait(future.done);assert future.result().success
        wait(lambda:fixture.costmap is not None and fixture.planner.server_is_ready());pause(1.)
        baseline=plan()
        fixture.risk=True;pause(1.2);risky=plan()
        assert risky['length_m']>baseline['length_m']+.3,(baseline['length_m'],risky['length_m'])
        assert any(y<2.8 or y>5.2 for x,y in risky['points'] if 4<x<6)
        # Keep publishing the record while its original observation expires.
        fixture.observed=fixture.get_clock().now().nanoseconds/1e9;fixture.expired=True;pause(1.4)
        restored=plan();assert abs(restored['length_m']-baseline['length_m'])<.2
        assert fixture.costmap.data[5*100+5]==100
        assert fixture.costmap.data[5*100+95]==-1
        fixture.emit=False;pause(2.6)
        assert time.monotonic()-risk.scene_wall>2.
        report=dict(scope='real_nav2_synthetic_scene_no_motion',baseline=baseline,risk=risky,expired=restored,
                    unknown_preserved=True,obstacle_preserved=True,producer_loss_detected=True)
        (root/'artifacts/p0_p1/risk_nav2_contrast.json').write_text(json.dumps(report,indent=2)+'\n')
        print('PASS real Nav2 risk detour, TTL restoration, geometric/unknown preservation and producer loss',flush=True)
    finally:
        process.terminate()
        try:process.wait(timeout=5)
        except subprocess.TimeoutExpired:process.kill();process.wait()
        log.close();fixture.destroy_node();risk.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()
