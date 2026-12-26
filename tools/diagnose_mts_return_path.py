#!/usr/bin/python3
"""Replay recorded return endpoints through a real planner; never move a robot."""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import time

import rclpy
import yaml
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import QoSProfile, DurabilityPolicy
from geometry_msgs.msg import PoseStamped, TransformStamped
from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState
from nav2_msgs.action import ComputePathToPose
from nav_msgs.msg import OccupancyGrid, Path as RosPath
from std_msgs.msg import String
from tf2_ros import TransformBroadcaster
from rm_mts_map.bundle import build
from rm_mts_map.nav_profile import navigation_profile
from rm_semantic_navigation.grounding import Grid, path_score
from rm_semantic_navigation.risk_node import SemanticRisk

ROOT=Path(__file__).resolve().parents[1]


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',required=True)
    parser.add_argument('--planner',choices=('navfn','smac'),default='navfn')
    parser.add_argument('--visualize',action='store_true')
    parser.add_argument('--gazebo',action='store_true',help='include real lidar/costmap at the recorded storage pose')
    parser.add_argument('--gazebo-port',type=int,default=11604)
    args=parser.parse_args()
    if not os.environ.get('ROS_DOMAIN_ID'):parser.error('isolated ROS_DOMAIN_ID required')
    folder=Path(args.output).resolve();folder.mkdir(parents=True,exist_ok=False)
    saved=json.loads((ROOT/'artifacts/mts_navigation_20261026/repeat_10_02/result.json').read_text())
    model,_=build(ROOT/'src/rm_bnrobot_nav/maps/room.yaml',ROOT/'src/rm_bnrobot_nav/maps/pcd/simmap_normal.pcd',ROOT/'src/rm_mts_map/config/custom_room.yaml')
    profile,_=navigation_profile(yaml.safe_load((ROOT/'src/rm_bringup/real_bringup/config/real_nav2_params_3d.yaml').read_text()),model)
    costmap=profile['global_costmap']['global_costmap']['ros__parameters']
    if not args.gazebo:
        costmap.update(use_sim_time=False,robot_base_frame='base_link',update_frequency=10.,publish_frequency=10.,
                       always_send_full_costmap=True,plugins=['static_layer','semantic_risk_layer','inflation_layer'])
    planner=profile['planner_server']['ros__parameters'];planner['use_sim_time']=args.gazebo
    if args.planner=='smac':
        planner['GridBased'].update(plugin='nav2_smac_planner/SmacPlanner2D',tolerance=.05,
            downsample_costmap=False,allow_unknown=False,max_iterations=1000000,max_on_approach_iterations=1000,
            max_planning_time=2.,cost_travel_multiplier=2.,use_final_approach_orientation=False,
            smoother=dict(max_iterations=1000,w_smooth=.3,w_data=.2,tolerance=1e-10,do_refinement=True))
    (folder/'params.yaml').write_text(yaml.safe_dump(profile))
    rclpy.init(args=['--ros-args','-p','use_sim_time:='+str(args.gazebo).lower(),'-p','scene_topic:=/mts_map/scene'])
    node=rclpy.create_node('return_path_replay');risk=SemanticRisk();executor=SingleThreadedExecutor()
    executor.add_node(node);executor.add_node(risk)
    qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
    scene=node.create_publisher(String,'/mts_map/scene',qos)
    path_pub=node.create_publisher(RosPath,'/semantic_navigation/preview_path',qos)
    broadcaster=TransformBroadcaster(node);latest={}
    start=saved['missions'][-1]['end']
    def tick():
        now=node.get_clock().now();tf=TransformStamped();tf.header.frame_id='map';tf.child_frame_id='base_link';tf.header.stamp=now.to_msg()
        tf.transform.translation.x=start['x'];tf.transform.translation.y=start['y'];tf.transform.rotation.w=1.
        if not args.gazebo:broadcaster.sendTransform(tf)
        scene.publish(String(data=json.dumps(model.snapshot(now.nanoseconds/1e9))))
    node.create_timer(.1,tick)
    node.create_subscription(OccupancyGrid,'/global_costmap/costmap',lambda m:latest.update(grid=m),qos)
    node.create_subscription(String,'/semantic_risk/status',lambda m:latest.update(risk=json.loads(m.data)),qos)
    action=ActionClient(node,ComputePathToPose,'/compute_path_to_pose')
    children=[];logs=[];report=dict(planner=args.planner,scope='recorded_endpoints_static_map_real_planner_no_motion',cases=[])
    def wait(predicate,seconds=20.):
        end=time.monotonic()+seconds
        while time.monotonic()<end:
            executor.spin_once(timeout_sec=.02)
            if predicate():return
            if any(p.poll() is not None for p in children):raise RuntimeError('child exited')
        raise TimeoutError('planner replay timed out')
    def pose(x,y):
        p=PoseStamped();p.header.frame_id='map';p.header.stamp=node.get_clock().now().to_msg()
        p.pose.position.x=x;p.pose.position.y=y;p.pose.orientation.w=1.;return p
    try:
        commands=[('map',['/opt/ros/humble/lib/nav2_map_server/map_server','--ros-args','-p','yaml_filename:='+str(ROOT/'src/rm_bnrobot_nav/maps/room.yaml')]),
            ('planner',['/opt/ros/humble/lib/nav2_planner/planner_server','--ros-args','--params-file',str(folder/'params.yaml')])]
        if args.gazebo:
            commands=[('base',['ros2','launch','rm_task_agent','mts_system.launch.py',
                'param_file:='+str(folder/'params.yaml'),'initial_pose_x:='+str(start['x']),
                'initial_pose_y:='+str(start['y']),'initial_pose_yaw:='+str(start['yaw']),
                'gui:='+str(args.visualize).lower(),'use_rviz:='+str(args.visualize).lower(),
                'env_file:='+str(folder/'empty.env'),'state_path:='+str(folder/'closures.json'),
                'semantic_db_path:='+str(folder/'memory.sqlite3'),'task_db_path:='+str(folder/'tasks.sqlite3')])]
            (folder/'empty.env').write_text('');(folder/'empty.env').chmod(0o600)
            # The shipped stack owns the risk scene in this mode.
            node.destroy_timer(next(iter(node.timers)))
            node.destroy_publisher(scene)
            executor.remove_node(risk);risk.destroy_node();risk=None
        elif args.visualize:commands.append(('rviz',['rviz2','-d',str(ROOT/'src/rm_bringup/real_bringup/rviz/nav_final.rviz'),'--ros-args','-p','use_sim_time:=false']))
        env=dict(os.environ,GAZEBO_MASTER_URI=f'http://127.0.0.1:{args.gazebo_port}',GAZEBO_MODEL_DATABASE_URI='',GAZEBO_LOG_PATH=str(folder/'gazebo'))
        for name,command in commands:
            log=(folder/(name+'.log')).open('w');logs.append(log)
            children.append(subprocess.Popen(['/usr/bin/env','--default-signal=INT,TERM',*command],env=env,stdout=log,stderr=subprocess.STDOUT,start_new_session=True))
        for name in (() if args.gazebo else ('map_server','planner_server')):
            client=node.create_client(ChangeState,'/'+name+'/change_state');wait(client.service_is_ready)
            for transition in (Transition.TRANSITION_CONFIGURE,Transition.TRANSITION_ACTIVATE):
                request=ChangeState.Request();request.transition.id=transition
                future=client.call_async(request);wait(future.done);assert future.result().success
        wait(lambda:'grid' in latest and latest.get('risk',{}).get('ready') and action.server_is_ready(),180.)
        end=time.monotonic()+1.;wait(lambda:time.monotonic()>=end)
        for index,mission in enumerate(saved['missions']):
            target=mission['start'];goal=ComputePathToPose.Goal();goal.start=pose(start['x'],start['y']);goal.goal=pose(target['x'],target['y']);goal.use_start=True;goal.planner_id='GridBased'
            future=action.send_goal_async(goal);wait(future.done);handle=future.result();assert handle.accepted
            future=handle.get_result_async();wait(future.done);response=future.result()
            path=response.result.path;points=[(p.pose.position.x,p.pose.position.y) for p in path.poses]
            record=dict(index=index+1,start=start,goal=target,status=response.status,points=points)
            g=latest['grid'];grid=Grid(g.info.width,g.info.height,g.info.resolution,(g.info.origin.position.x,g.info.origin.position.y),0,list(g.data),inflated=True)
            try:record.update(safe=True,quality=path_score(points,grid))
            except ValueError as exc:record.update(safe=False,error=str(exc))
            try:record['mts']=model.query(dict(operation='validate_path',path=points)) if points else dict(valid=False)
            except ValueError as exc:record['mts']=dict(valid=False,error=str(exc))
            report['cases'].append(record);path_pub.publish(path)
            print(json.dumps({k:v for k,v in record.items() if k not in ('points','mts')},ensure_ascii=False),flush=True)
            (folder/f'costmap_{index+1}.json').write_text(json.dumps(dict(width=grid.width,height=grid.height,resolution=grid.resolution,origin=[grid.ox,grid.oy],data=list(grid.data))))
        report['all_safe']=all(r['safe'] and r['mts']['valid'] for r in report['cases'])
    finally:
        for child in children:
            if child.poll() is None:child.send_signal(signal.SIGINT)
        for child in children:
            try:child.wait(timeout=10.)
            except subprocess.TimeoutExpired:os.killpg(child.pid,signal.SIGKILL);child.wait()
        for log in logs:log.close()
        (folder/'result.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
        if risk:executor.remove_node(risk);risk.destroy_node()
        node.destroy_node();executor.shutdown();rclpy.try_shutdown()


if __name__=='__main__':main()
