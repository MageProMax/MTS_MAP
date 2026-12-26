#!/usr/bin/python3
"""ROS action contract tests with explicit planner/MTS/guard test doubles.

This verifies gateway ordering and failure handling, not perception quality
or real robot motion. See map_fire_online_e2e.py for full Gazebo validation.
"""
import json
import math
import threading
import time
from pathlib import Path
import rclpy
from rclpy.action import ActionClient,ActionServer,CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile,DurabilityPolicy
from geometry_msgs.msg import TransformStamped,PoseStamped
from nav2_msgs.action import NavigateToPose,ComputePathToPose
from std_msgs.msg import String,Bool,Float64
from nav_msgs.msg import OccupancyGrid
from interface.srv import Relocalize,IsValid
from tf2_ros import TransformBroadcaster
from rm_mts_map.navigation_gateway import MTSNavigationGateway


class Fixture(Node):
    def __init__(self):
        super().__init__('gateway_contract_fixture');self.group=ReentrantCallbackGroup()
        qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.outputs={k:self.create_publisher(String,t,qos) for k,t in {
            'mts':'/mts_map/status','risk':'/semantic_risk/status','guard':'/motion_guard/status'}.items()}
        self.result=self.create_publisher(String,'/mts_map/result',10)
        self.version={'revision':'v1'};self.ready=True;self.blocked=False;self.far_block=False;self.hold=False
        self.lease=False;self.status={};self.operations=[];self.backend_goals=0;self.cancels=0
        self.yaw=0.;self.epoch=0;self.registration_good=False;self.recover_calls=0;self.recovery_cancel_calls=0
        self.recover_finishes=True;self.latched=False
        self.registration_pub=self.create_publisher(String,'/localizer/registration_status',10)
        self.grid_pub=self.create_publisher(OccupancyGrid,'/global_costmap/costmap',qos)
        self.create_subscription(Float64,'/navigation/perception_heading',lambda m:setattr(self,'yaw',m.data),10,callback_group=self.group)
        self.create_service(Relocalize,'/localizer/recover',self.recover,callback_group=self.group)
        self.create_service(IsValid,'/localizer/cancel_recovery',self.cancel_recover,callback_group=self.group)
        self.create_subscription(Bool,'/semantic_navigation/motion_lease',lambda m:setattr(self,'lease',m.data),10,callback_group=self.group)
        self.create_subscription(String,'/mts_navigation/status',lambda m:setattr(self,'status',json.loads(m.data)),qos,callback_group=self.group)
        self.create_subscription(String,'/mts_map/query',self.query,10,callback_group=self.group)
        self.tf=TransformBroadcaster(self)
        self.create_timer(.05,self.tick,callback_group=self.group)
        self.planner=ActionServer(self,ComputePathToPose,'/compute_path_to_pose',self.plan,callback_group=self.group)
        self.backend=ActionServer(self,NavigateToPose,'/navigate_to_pose',self.navigate,
            cancel_callback=lambda _:CancelResponse.ACCEPT,callback_group=self.group)
        self.client=ActionClient(self,NavigateToPose,'/mts/navigate_to_pose',callback_group=self.group)
        self.inspector=ActionClient(self,NavigateToPose,'/mts/inspect_pose',callback_group=self.group)

    def recover(self,request,response):
        assert not self.lease,'recovery service called before stopping'
        self.recover_calls+=1
        if self.recover_finishes:self.epoch+=1;self.registration_good=True
        response.success=True;return response

    def cancel_recover(self,request,response):
        self.recovery_cancel_calls+=1;response.valid=True;return response

    def tick(self):
        data={'mts':dict(ready=self.ready,online_semantics_enabled=True,map_id='map_fire_factory_v2',
            map_version=self.version,source_session='fixture',dynamic_revision='far' if self.far_block else '1',online_entities=[]),
            'risk':dict(ready=self.ready,map_id='map_fire_factory_v2'),
            'guard':dict(unique_owner=True,latched=self.latched,manual_mode=False,stopped=not self.lease)}
        for key,msg in data.items():self.outputs[key].publish(String(data=json.dumps(msg)))
        grid=OccupancyGrid();grid.header.frame_id='map';grid.info.width=grid.info.height=20
        grid.info.resolution=.5;grid.info.origin.orientation.w=1.;grid.data=[0]*400;self.grid_pub.publish(grid)
        if self.registration_good:self.registration_pub.publish(String(data=json.dumps(dict(accepted=True,recovery_epoch=self.epoch))))
        for parent,child,x,y in [('map','base_link',1.,1.),('odom','map',0.,0.)]:
            t=TransformStamped();t.header.frame_id=parent;t.child_frame_id=child;t.header.stamp=self.get_clock().now().to_msg()
            t.transform.translation.x=x;t.transform.translation.y=y
            yaw=self.yaw if child=='base_link' else 0.
            t.transform.rotation.z=math.sin(yaw/2);t.transform.rotation.w=math.cos(yaw/2);self.tf.sendTransform(t)

    def query(self,msg):
        q=json.loads(msg.data);self.operations.append(q['operation'])
        blocked=self.blocked or (self.far_block and q['operation']=='validate_path' and q['path'][-1][0]>3.5)
        answer=dict(request_id=q['request_id'],map_version=self.version,source_session='fixture',
            ok=not blocked,node_ids=['fixture_anchor'],edge_ids=[],length_m=1.)
        if blocked:answer.update(error_code='DYNAMIC_BLOCKED',error='test double dynamic obstacle')
        self.result.publish(String(data=json.dumps(answer)))

    def plan(self,handle):
        result=ComputePathToPose.Result();result.path.header.frame_id='map'
        start=PoseStamped();start.pose.position.x=start.pose.position.y=1.;start.pose.orientation.w=1.
        result.path.poses=[start,handle.request.goal];handle.succeed();return result

    def navigate(self,handle):
        self.backend_goals+=1;started=time.monotonic()
        while self.hold or time.monotonic()-started<.7:
            if handle.is_cancel_requested:
                self.cancels+=1;handle.canceled();return NavigateToPose.Result()
            time.sleep(.03)
        handle.succeed();return NavigateToPose.Result()


def main():
    rclpy.init();gateway=MTSNavigationGateway();fixture=Fixture();executor=MultiThreadedExecutor(num_threads=12)
    executor.add_node(gateway);executor.add_node(fixture)
    thread=threading.Thread(target=executor.spin,daemon=True);thread.start()
    def until(predicate,timeout=12.):
        end=time.monotonic()+timeout
        while not predicate():
            assert time.monotonic()<end,'timeout '+str(fixture.status)
            time.sleep(.03)
    def value(future):until(future.done);return future.result()
    def goal(x=2.):
        g=NavigateToPose.Goal();g.pose.header.frame_id='map';g.pose.pose.position.x=x;g.pose.pose.position.y=1.;g.pose.pose.orientation.w=1.
        h=value(fixture.client.send_goal_async(g));assert h.accepted;return h
    report={}
    try:
        until(lambda:gateway.dependencies()[0])
        h=goal();assert value(h.get_result_async()).status==4
        assert fixture.operations[:2]==['route','validate_path'];assert not fixture.lease
        report['preflight_order_and_success_stop']=True
        fixture.blocked=True;count=fixture.backend_goals;h=goal()
        until(lambda:fixture.status.get('state')=='WAITING_OBSTACLE')
        assert fixture.backend_goals==count and not fixture.lease
        fixture.blocked=False;assert value(h.get_result_async()).status==4
        report['dynamic_block_wait_and_resume']=True
        fixture.hold=True;h=goal(5.);until(lambda:fixture.lease)
        count=fixture.cancels;fixture.far_block=True
        until(lambda:fixture.status.get('state')=='AVOIDING_OBSTACLE')
        assert fixture.lease and fixture.cancels==count
        fixture.far_block=False
        until(lambda:fixture.status.get('state')=='EXECUTING')
        fixture.hold=False;assert value(h.get_result_async()).status==4
        report['distant_obstacle_grace_requires_valid_near_path']=True
        fixture.hold=True;h=goal();until(lambda:fixture.lease)
        fixture.ready=False;until(lambda:not fixture.lease);until(lambda:fixture.cancels>0)
        fixture.ready=True;fixture.hold=False;assert value(h.get_result_async()).status==4
        report['perception_loss_stops_then_revalidates']=True
        fixture.hold=True;h=goal();until(lambda:fixture.lease)
        fixture.version={'revision':'v2'};assert value(h.get_result_async()).status==6
        until(lambda:not fixture.lease);report['map_version_change_aborts']=True
        h=goal();until(lambda:fixture.lease);value(h.cancel_goal_async())
        assert value(h.get_result_async()).status==5
        until(lambda:not fixture.lease);report['cancel_stops']=True
        old=goal();until(lambda:fixture.lease)
        new=goal();fixture.hold=False
        assert value(new.get_result_async()).status==4
        assert value(old.get_result_async()).status in (5,6)
        until(lambda:not fixture.lease);report['preempted_goal_cannot_replace_new_goal']=True
        registration=fixture.create_publisher(String,'/localizer/registration_status',10)
        gateway.require_registration=True;gateway.registration_timeout=1.
        until(lambda:not gateway.dependencies()[0])
        assert 'localization registration' in gateway.dependencies()[1]
        good=fixture.create_timer(.1,lambda:registration.publish(String(data='{"accepted":true}')),callback_group=fixture.group)
        until(lambda:gateway.dependencies()[0]);fixture.hold=True;h=goal();until(lambda:fixture.lease)
        count=fixture.cancels;fixture.destroy_timer(good)
        bad=fixture.create_timer(.1,lambda:registration.publish(String(data='{"accepted":false}')),callback_group=fixture.group)
        until(lambda:not fixture.lease);until(lambda:fixture.cancels>count)
        fixture.destroy_timer(bad)
        good=fixture.create_timer(.1,lambda:registration.publish(String(data='{"accepted":true}')),callback_group=fixture.group)
        fixture.hold=False;assert value(h.get_result_async()).status==4
        fixture.destroy_timer(good);report['registration_failure_stops_and_recovers']=True
        gateway.require_registration=False;gateway.inspection_seconds=.4
        g=NavigateToPose.Goal();g.pose.header.frame_id='map';g.pose.pose.position.x=g.pose.pose.position.y=1.
        g.pose.pose.orientation.z=math.sin(.7);g.pose.pose.orientation.w=math.cos(.7)
        before=fixture.backend_goals
        h=value(fixture.inspector.send_goal_async(g));assert h.accepted
        assert value(h.get_result_async()).status==4
        assert fixture.backend_goals==before and not fixture.lease and abs(fixture.yaw-1.4)<.01
        report['inspection_heading_and_confirmed_stop_without_nav2_goal']=True
        fixture.blocked=True;h=value(fixture.inspector.send_goal_async(g));assert h.accepted
        assert value(h.get_result_async()).status==6 and not fixture.lease
        fixture.blocked=False;report['inspection_rejects_mts_blocked_envelope']=True
        gateway.enable_recovery=True;gateway.require_registration=True;fixture.registration_good=True
        until(lambda:gateway.dependencies()[0]);fixture.hold=True;h=goal();until(lambda:fixture.lease)
        fixture.registration_good=False
        until(lambda:fixture.recover_calls>0,15.)
        until(lambda:fixture.lease,15.);fixture.hold=False
        assert value(h.get_result_async()).status==4
        assert fixture.epoch>0 and not fixture.lease
        report['bounded_recovery_stops_checks_new_epoch_and_resumes_original_goal']=True
        fixture.hold=True;fixture.recover_finishes=False
        h=goal();until(lambda:fixture.lease);calls=fixture.recover_calls;fixture.registration_good=False
        until(lambda:fixture.recover_calls>calls,15.);value(h.cancel_goal_async())
        assert value(h.get_result_async()).status==5
        until(lambda:fixture.recovery_cancel_calls>0)
        count=fixture.backend_goals;fixture.registration_good=True;time.sleep(.8)
        assert not fixture.lease and fixture.backend_goals==count
        report['cancel_during_relocalization_clears_pending_recovery_without_resuming']=True
        h=goal();until(lambda:fixture.lease);calls=fixture.recover_calls;fixture.registration_good=False
        until(lambda:fixture.recover_calls>calls,15.);fixture.latched=True
        assert value(h.get_result_async()).status==6
        count=fixture.backend_goals;fixture.latched=False;fixture.registration_good=True;time.sleep(.8)
        assert not fixture.lease and fixture.backend_goals==count
        report['emergency_during_relocalization_does_not_resume_after_release']=True
        print('PASS '+json.dumps(report),flush=True)
    finally:
        fixture.hold=False;fixture.ready=False
        executor.shutdown(timeout_sec=3.);thread.join(timeout=3.)
        fixture.destroy_node();gateway.destroy_node();rclpy.try_shutdown()
        path=Path('artifacts/mts_online/gateway_contract.json');path.parent.mkdir(parents=True,exist_ok=True)
        path.write_text(json.dumps(report,indent=2)+'\n')


if __name__=='__main__':main()
