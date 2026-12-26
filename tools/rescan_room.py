#!/usr/bin/python3
"""Fresh LiDAR acquisition in an isolated Gazebo, with PGO and observed reference.

Survey motion uses SDF clearance and live Gazebo feedback only in simulation.
SDF geometry is never copied into the produced navigation maps.
"""
import argparse
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile,DurabilityPolicy
from gazebo_msgs.msg import ModelStates
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from std_srvs.srv import Trigger,SetBool
from livox_ros_driver2.msg import CustomMsg
from interface.srv import SaveMaps
from tf2_ros import Buffer,TransformListener
from rclpy.time import Time
from survey_geometry import SurveyGrid
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'src/rm_bnrobot_function/src'))
from observed_map import rotation


def write_pcd(path,points):
    points=np.asarray(points,dtype='<f4')
    header=f'# .PCD v0.7\nVERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH {len(points)}\nHEIGHT 1\nPOINTS {len(points)}\nDATA binary\n'
    with path.open('xb') as out:out.write(header.encode());out.write(points.tobytes())


def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--output',required=True)
    options=parser.parse_args()
    if os.environ.get('ROS_DOMAIN_ID')!='79':parser.error('isolated rescan requires ROS_DOMAIN_ID=79')
    output=Path(options.output).resolve()
    if output.exists():parser.error('output must be a fresh directory')
    output.mkdir(parents=True);pgo=output/'pgo';pgo.mkdir();reference=output/'observed_reference';(reference/'patches').mkdir(parents=True)
    grid=SurveyGrid(ROOT/'src/rm_bnrobot_sim/world/custom_room.world');targets,route=grid.route((-1.96,-1.85))
    # 0.65 m planning clearance reserves 0.10 m for tracking; live checking
    # still uses 0.55 m plus half-cell diagonal, above the 0.412 m body radius.
    tracking_grid=SurveyGrid(ROOT/'src/rm_bnrobot_sim/world/custom_room.world',clearance=.55)
    if not targets or not route:raise RuntimeError('empty survey route')
    (output/'survey_route.json').write_text(json.dumps(dict(targets=targets,waypoints=route,clearance_m=.65),indent=2)+'\n')
    rclpy.init();node=Node('isolated_room_rescan',parameter_overrides=[Parameter('use_sim_time',Parameter.Type.BOOL,True)])
    tf=Buffer();listener=TransformListener(tf,node)
    world={};guard={};world_history=[];odom_history=[];frames=[];last_frame=[None];model_wall=[0.];lidar_wall=[0.]
    command=node.create_publisher(Twist,'/cmd_vel_manual',10)
    manual=node.create_client(SetBool,'/motion_guard/manual_mode');estop=node.create_client(Trigger,'/motion_guard/estop')
    save=node.create_client(SaveMaps,'/pgo/save_maps')
    qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(String,'/motion_guard/status',lambda m:guard.update(json.loads(m.data)),qos)
    def models(msg):
        if 'bngu_sentinel' not in msg.name:return
        i=msg.name.index('bngu_sentinel');p=msg.pose[i];q=p.orientation
        stamp=node.get_clock().now().nanoseconds/1e9;model_wall[0]=time.monotonic()
        world.update(stamp=stamp,xyz=[p.position.x,p.position.y,p.position.z],q=[q.w,q.x,q.y,q.z],
            yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z)))
        world_history.append(dict(world))
    node.create_subscription(ModelStates,'/gazebo/model_states',models,20)
    def odom(msg):
        p=msg.pose.pose.position;q=msg.pose.pose.orientation
        odom_history.append(dict(stamp=msg.header.stamp.sec+msg.header.stamp.nanosec/1e9,xyz=[p.x,p.y,p.z],q=[q.w,q.x,q.y,q.z]))
    node.create_subscription(Odometry,'/fastlio2/lio_odom',odom,20)
    def lidar(msg):
        lidar_wall[0]=time.monotonic()
        if not world:return
        stamp=msg.header.stamp.sec+msg.header.stamp.nanosec/1e9
        if abs(world['stamp']-stamp)>.10:return
        previous=last_frame[0]
        if previous and (stamp-previous['stamp']<.5 or (math.dist(world['xyz'][:2],previous['xyz'][:2])<.25 and
                abs(math.atan2(math.sin(world['yaw']-previous['yaw']),math.cos(world['yaw']-previous['yaw'])))<.12)):
            return
        try:transform=tf.lookup_transform('base_link',msg.header.frame_id,Time())
        except Exception:return
        pts=np.asarray([[p.x,p.y,p.z] for p in msg.points],dtype=float)
        ranges=np.linalg.norm(pts,axis=1);pts=pts[np.isfinite(pts).all(axis=1)&(ranges>.3)&(ranges<15.)]
        if len(pts)<100:return
        q=transform.transform.rotation;t=transform.transform.translation
        body=pts@rotation([q.w,q.x,q.y,q.z]).T+[t.x,t.y,t.z]
        filename=str(len(frames))+'.pcd';write_pcd(reference/'patches'/filename,body)
        item=dict(world,stamp=stamp,patch=filename,matched_pose_age_s=world['stamp']-stamp)
        frames.append(item);last_frame[0]=item
    node.create_subscription(CustomMsg,'/livox/lidar',lidar,10)
    env=dict(os.environ,GAZEBO_MASTER_URI='http://127.0.0.1:11362',GAZEBO_MODEL_DATABASE_URI='',GAZEBO_LOG_PATH=str(output/'gazebo'),
        GAZEBO_PLUGIN_PATH=str(ROOT/'install/ros2_livox_simulation/lib')+':'+os.environ.get('GAZEBO_PLUGIN_PATH',''))
    for k in ('DISPLAY','XAUTHORITY','WAYLAND_DISPLAY','XDG_RUNTIME_DIR'):env.pop(k,None)
    log=(output/'mapping.log').open('w')
    child=subprocess.Popen(['ros2','launch','sim_bringup','sim_mapping_3d.launch.py','gui:=false','use_rviz:=false'],env=env,
        stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
    report=dict(state='STARTING',source='actual_simulated_lidar',pgo_source='FAST-LIO + PGO',
        reference_source='actual LiDAR returns registered by Gazebo ground-truth poses; not SLAM accuracy',map_switched=False)
    def spin(duration=.03):
        rclpy.spin_once(node,timeout_sec=duration)
        if child.poll() is not None:raise RuntimeError('mapping child exited; inspect mapping.log')
    def wait(predicate,timeout):
        deadline=time.monotonic()+timeout
        while time.monotonic()<deadline:
            spin()
            if predicate():return
        raise TimeoutError('survey timed out '+json.dumps(guard))
    def stop():command.publish(Twist())
    def drive(vx,vy,wz):
        if time.monotonic()-model_wall[0]>.3 or time.monotonic()-lidar_wall[0]>.4:
            stop();raise RuntimeError('survey sensor stream stale')
        if not guard.get('manual_mode') or guard.get('latched') or not tracking_grid.safe(world['xyz'][:2]):
            stop();raise RuntimeError('survey guard or geometric clearance rejected motion')
        msg=Twist();msg.linear.x=vx;msg.linear.y=vy;msg.angular.z=wz;command.publish(msg)
    try:
        wait(lambda:world and guard.get('stopped') and manual.service_is_ready() and save.service_is_ready() and len(odom_history)>30 and len(frames)>0,90.)
        f=manual.call_async(SetBool.Request(data=True));wait(f.done,5.)
        if not f.result().success:raise RuntimeError('manual ownership refused')
        wait(lambda:guard.get('manual_mode') and guard.get('unique_owner'),5.)
        # Stationary startup data and a fresh LiDAR stream precede movement.
        deadline=time.monotonic()+10
        while time.monotonic()<deadline:stop();spin(.03)
        total=sum(math.dist(a,b) for a,b in zip([(-1.96,-1.85)]+route,route))
        print(f'SURVEY {len(targets)} coverage targets, {len(route)} waypoints, {total:.1f}m',flush=True)
        for i,goal in enumerate(route):
            deadline=time.monotonic()+30
            while True:
                spin(.02);dx,dy=np.asarray(goal)-world['xyz'][:2];distance=math.hypot(dx,dy)
                if distance<.06:break
                if time.monotonic()>deadline:raise TimeoutError('waypoint failed '+str(i))
                speed=.30;yaw=world['yaw'];wx,wy=speed*dx/distance,speed*dy/distance
                drive(math.cos(yaw)*wx+math.sin(yaw)*wy,-math.sin(yaw)*wx+math.cos(yaw)*wy,.08)
            if i%10==0 or i==len(route)-1:print(f'WAYPOINT {i+1}/{len(route)} world={world["xyz"][:2]} reference_frames={len(frames)}',flush=True)
        stop();deadline=time.monotonic()+8
        while time.monotonic()<deadline:stop();spin(.03)
        wait(lambda:guard.get('stopped'),5.)
        f=save.call_async(SaveMaps.Request(file_path=str(pgo),save_patches=True));wait(f.done,60.)
        if not f.result().success:raise RuntimeError('PGO save failed: '+f.result().message)
        from observed_map import read_pcd
        all_points=[]
        with (reference/'poses.txt').open('x') as poses,(reference/'timestamps.txt').open('x') as timestamps:
            for frame in frames:
                poses.write(frame['patch']+' '+' '.join(map(str,frame['xyz']+frame['q']))+'\n')
                timestamps.write(frame['patch']+' '+str(frame['stamp'])+'\n')
                pts=read_pcd(reference/'patches'/frame['patch']);all_points.append(pts@rotation(frame['q']).T+frame['xyz'])
        merged=np.concatenate(all_points);_,indices=np.unique(np.floor(merged/.04).astype(np.int32),axis=0,return_index=True)
        write_pcd(reference/'map.pcd',merged[indices])
        report.update(state='ACQUIRED',reference_frames=len(frames),reference_points=len(indices),
            pgo_keyframes=len((pgo/'poses.txt').read_text().splitlines()),
            return_to_spawn_world_error_m=math.dist(world['xyz'][:2],(-1.96,-1.85)))
        print('MAP SAVED '+json.dumps(report),flush=True)
    except Exception as exc:
        report.update(state='FAILED',reason=str(exc),failing_world=dict(world),failing_guard=dict(guard))
        print('SURVEY FAILED '+str(exc),flush=True)
    finally:
        stop()
        if estop.service_is_ready():
            f=estop.call_async(Trigger.Request())
            try:wait(lambda:f.done() and guard.get('stopped') and guard.get('latched'),5.)
            except Exception:pass
        report['final_guard']=guard
        (output/'acquisition.json').write_text(json.dumps(report,indent=2)+'\n')
        (output/'world_trajectory.json').write_text(json.dumps(world_history)+'\n')
        (output/'lio_trajectory.json').write_text(json.dumps(odom_history)+'\n')
        (output/'reference_frames.json').write_text(json.dumps(frames)+'\n')
        if child.poll() is None:os.killpg(child.pid,signal.SIGINT)
        try:child.wait(timeout=10.)
        except subprocess.TimeoutExpired:os.killpg(child.pid,signal.SIGKILL);child.wait()
        log.close();node.destroy_node();rclpy.shutdown()
    if report['state']!='ACQUIRED':raise SystemExit(1)


if __name__=='__main__':main()
