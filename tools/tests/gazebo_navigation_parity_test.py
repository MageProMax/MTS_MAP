#!/usr/bin/env python3
"""Real Gazebo + simulated Livox/IMU + shared LIO/ICP/MPPI/spin chain test."""
import json
import math
import os
import signal
import subprocess
import time
from pathlib import Path

import rclpy
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from nav2_msgs.action import NavigateToPose
from rm_interfaces.msg import OwnPara
from std_msgs.msg import Bool, UInt8MultiArray, String
from sensor_msgs.msg import LaserScan
from livox_ros_driver2.msg import CustomMsg
from lifecycle_msgs.srv import GetState
from rcl_interfaces.srv import GetParameters
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer,TransformListener
from rclpy.time import Time

ROOT=Path(__file__).resolve().parents[2]


def main():
    assert os.environ.get('ROS_DOMAIN_ID') and os.environ.get('GAZEBO_MASTER_URI'),'Use an isolated ROS domain and Gazebo port'
    directory=Path(os.environ.get('NAV_TEST_OUTPUT',str(ROOT/'log/sim_real_parity_20261014')));directory.mkdir(parents=True,exist_ok=True)
    result={'acceptance_failures':[],'goals':[],'received':{},'tf_edges':{},'spinning_distance_m':0.,'spin_duration_sim_s':0.,'wall_start':time.monotonic(),'sim_start':None}
    path=directory/'gazebo_nodes.log'
    with path.open('w') as log:
        process=subprocess.Popen(['ros2','launch','sim_bringup','sim_nav_3d_total.launch.py','enable_motion_guard:=false','enable_semantic_ground_truth:=false','use_nav_plan:=true','gui:=false','use_rviz:=false',
            'localizer_backend:='+os.environ.get('LOCALIZER_TEST_BACKEND','gicp'),
            'localizer_accumulation_seconds:='+os.environ.get('LOCALIZER_TEST_ACCUMULATION','0.5')],stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
        rclpy.init();node=rclpy.create_node('gazebo_parity_test',parameter_overrides=[rclpy.parameter.Parameter('use_sim_time',value=True)])
        buffer=Buffer();listener=TransformListener(buffer,node)
        last_truth=None;spin=False;spin_start=None;hp_value=400
        def counted(key):result['received'][key]=result['received'].get(key,0)+1
        def truth(m):
            nonlocal last_truth
            counted('gazebo_odom')
            if result['sim_start'] is None:result['sim_start']=node.get_clock().now().nanoseconds*1e-9
            result['sim_end']=node.get_clock().now().nanoseconds*1e-9
            p=m.pose.pose.position;now=node.get_clock().now().nanoseconds*1e-9
            if last_truth and spin:result['spinning_distance_m']+=math.hypot(p.x-last_truth[0],p.y-last_truth[1])
            last_truth=(p.x,p.y,now)
            result['gazebo_final_xy']=[p.x,p.y]
        def spinning(m):
            nonlocal spin,spin_start
            now=node.get_clock().now().nanoseconds*1e-9
            if m.data and not spin:spin_start=now
            if spin and not m.data and spin_start is not None:
                result['spin_duration_sim_s']=max(result['spin_duration_sim_s'],now-spin_start)
            spin=m.data
        def lidar(m):
            counted('livox_custom');result['lidar_frame']=m.header.frame_id
            result['lidar_snapshot_offsets']=all(p.offset_time==0 for p in m.points)
        def tf(m):
            for t in m.transforms:
                edge=t.header.frame_id+' -> '+t.child_frame_id
                result['tf_edges'][edge]=result['tf_edges'].get(edge,0)+1
        registrations=[]
        node.create_subscription(String,'/localizer/registration_status',lambda m:registrations.append(json.loads(m.data)),100)
        subscriptions=[node.create_subscription(Odometry,'/odom',truth,qos_profile_sensor_data),
                       node.create_subscription(Odometry,'/fastlio2/lio_odom',lambda m:counted('lio_odom'),qos_profile_sensor_data),
                       node.create_subscription(Odometry,'/navigation/odom',lambda m:counted('navigation_odom'),qos_profile_sensor_data),
                       node.create_subscription(Bool,'/spin_active',spinning,1),
                       node.create_subscription(CustomMsg,'/livox/lidar',lidar,qos_profile_sensor_data),
                       node.create_subscription(LaserScan,'/scan',lambda m:counted('scan'),qos_profile_sensor_data),
                       node.create_subscription(UInt8MultiArray,'/can_twist/command_frame',lambda m:counted('command_frame'),1),
                       node.create_subscription(TFMessage,'/tf',tf,100)]
        health=node.create_publisher(OwnPara,'/own_para',10)
        def pump(seconds):
            end=time.monotonic()+seconds
            while time.monotonic()<end:
                rclpy.spin_once(node,timeout_sec=.005)
                for _ in range(5):rclpy.spin_once(node,timeout_sec=0.)
                assert process.poll() is None,'Gazebo launch exited'
        def state(name):
            client=node.create_client(GetState,'/'+name+'/get_state')
            if not client.wait_for_service(timeout_sec=.1):return ''
            future=client.call_async(GetState.Request());until=time.monotonic()+2
            while not future.done() and time.monotonic()<until:pump(.02)
            label=future.result().current_state.label if future.done() and future.result() else ''
            node.destroy_client(client);return label
        def hp(value):
            m=OwnPara();m.maximum_hp=400;m.current_hp=value;m.hp_deduction_reason=0;health.publish(m)
        try:
            deadline=time.monotonic()+200
            while time.monotonic()<deadline:
                pump(1.)
                if result['received'].get('command_frame') and state('bt_navigator')=='active':break
            else:raise AssertionError('Navigation chain failed to become ready within 200 wall seconds')
            result['lifecycle']={n:state(n) for n in ['controller_server','planner_server','bt_navigator','map_server','velocity_smoother']}
            assert all(v=='active' for v in result['lifecycle'].values()),result['lifecycle']
            check=node.create_client(GetParameters,'/can_twist_node/get_parameters');assert check.wait_for_service(timeout_sec=2)
            request=GetParameters.Request();request.names=['dry_run','use_sim_time','spin_speed','spin_duration','require_spin_permission'];future=check.call_async(request)
            while not future.done():pump(.02)
            values=future.result().values;result['arbiter']={'dry_run':values[0].bool_value,'use_sim_time':values[1].bool_value,'spin_speed':values[2].double_value,'spin_duration':values[3].double_value,'require_spin_permission':values[4].bool_value}
            assert result['arbiter']['dry_run'] and result['arbiter']['use_sim_time']
            hp(400);pump(.5)
            client=ActionClient(node,NavigateToPose,'/navigate_to_pose');assert client.wait_for_server(timeout_sec=2)
            for gx,gy in [(1.04,-1.85),(-1.96,-1.85)]:
                goal=NavigateToPose.Goal();goal.pose.header.frame_id='map';goal.pose.header.stamp=node.get_clock().now().to_msg();goal.pose.pose.position.x=gx;goal.pose.pose.position.y=gy;goal.pose.pose.orientation.w=1.
                future=client.send_goal_async(goal)
                while not future.done():pump(.02)
                handle=future.result();assert handle.accepted
                outcome=handle.get_result_async();pump(.3);hp_value-=1;hp(hp_value)
                until=time.monotonic()+180
                while not outcome.done() and time.monotonic()<until:pump(.05)
                assert outcome.done(),'Navigation goal timed out'
                status=outcome.result().status
                pose=buffer.lookup_transform('map','base_link',Time())
                xy=[pose.transform.translation.x,pose.transform.translation.y]
                error=math.hypot(xy[0]-gx,xy[1]-gy)
                truth_xy=result.get('gazebo_final_xy');truth_error=math.hypot(truth_xy[0]-gx,truth_xy[1]-gy)
                result['goals'].append({'goal':[gx,gy],'status':status,'localized_xy':xy,'map_error_m':error,
                                        'truth_xy':truth_xy,'truth_error_m':truth_error,
                                        'localization_error_m':math.hypot(xy[0]-truth_xy[0],xy[1]-truth_xy[1])})
                (directory/'gazebo_result.json').write_text(json.dumps(result,indent=2))
                if status!=4 or error>=.35 or truth_error>=.35:
                    result['acceptance_failures'].append(result['goals'][-1])
                # Finish one full spin in simulated time before triggering the next.
                until=time.monotonic()+120
                while spin and time.monotonic()<until:pump(.05)
                assert not spin,'Spin never expired'
            assert result['spinning_distance_m']>1.,'Did not move while spinning'
            assert 9.0<result['spin_duration_sim_s']<11.0,result['spin_duration_sim_s']
            assert result['lidar_frame']=='livox_frame' and result['lidar_snapshot_offsets']
            for edge in ['map -> odom','odom -> base_link','base_link -> nav_base_link']:assert edge in result['tf_edges'],edge
            result['observed_lidar_hz_sim']=result['received']['livox_custom']/max(.01,result['sim_end']-result['sim_start'])
            if registrations:
                durations=sorted(r['duration_ms'] for r in registrations)
                result['registration']={'backend':registrations[-1]['backend'],'samples':len(registrations),
                    'accepted':sum(r['accepted'] for r in registrations), 'max_frames':max(r['frames'] for r in registrations),
                    'duration_p95_ms':durations[int(.95*(len(durations)-1))], 'duration_max_ms':max(durations)}
                (directory/'registration_samples.json').write_text(json.dumps(registrations,indent=2))
            print(json.dumps(result,indent=2))
            assert not result['acceptance_failures'],result['acceptance_failures']
            print('PASS Gazebo shared navigation chain, two goals with hits, physical spin/movement and simulated-time duration')
        finally:
            (directory/'gazebo_result.json').write_text(json.dumps(result,indent=2))
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
                try:process.wait(timeout=12)
                except subprocess.TimeoutExpired:os.killpg(process.pid,signal.SIGKILL);process.wait()
            node.destroy_node()
            if rclpy.ok():rclpy.shutdown()

if __name__=='__main__':main()
