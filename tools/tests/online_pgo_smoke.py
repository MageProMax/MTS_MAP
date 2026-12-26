#!/usr/bin/env python3
"""Replay synthetic 3D observations with deliberate odometry drift; no robot control."""
import json, math, os, signal, struct, subprocess, tempfile, time
from pathlib import Path
import numpy as np
import rclpy
from nav_msgs.msg import Odometry, OccupancyGrid
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Bool, String
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from interface.srv import SaveMaps
from tf2_msgs.msg import TFMessage


def main():
    assert os.environ.get('ROS_DOMAIN_ID'),'Use an isolated ROS domain'
    rclpy.init(); node=rclpy.create_node('online_pgo_replay')
    clouds=node.create_publisher(PointCloud2,'/fastlio2/body_cloud',10)
    odoms=node.create_publisher(Odometry,'/fastlio2/lio_odom',10)
    statuses=[];readiness=[];maps=[];offsets=[]
    qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE)
    node.create_subscription(String,'/pgo/status',lambda m:statuses.append(json.loads(m.data)),qos)
    node.create_subscription(Bool,'/pgo/map_ready',lambda m:readiness.append(m.data),qos)
    node.create_subscription(OccupancyGrid,'/map',maps.append,qos)
    node.create_subscription(TFMessage,'/tf',lambda m:offsets.extend(t.transform.translation.x for t in m.transforms if t.header.frame_id=='map' and t.child_frame_id=='odom'),100)
    world=np.array([(i*.11,j*.11,0) for i in range(45) for j in range(25)]+
                   [(0,i*.11,j*.07) for i in range(45) for j in range(25)]+
                   [(i*.11,4,j*.07) for i in range(45) for j in range(25)],dtype=np.float32)
    with tempfile.TemporaryDirectory(prefix='online_pgo_replay_') as tmp:
        logpath=Path(tmp)/'node.log'
        with logpath.open('w') as log:
            process=subprocess.Popen(['ros2','run','pgo','online_pgo_node','--ros-args',
                '-p','loop_time_threshold:=1.5','-p','loop_search_radius:=0.85','-p','loop_interval:=1.0',
                '-p','key_pose_delta_trans:=0.05','-p','map_update_interval:=0.25'],stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
            def pump(duration):
                end=time.monotonic()+duration
                while time.monotonic()<end:
                    rclpy.spin_once(node,timeout_sec=.01)
                    assert process.poll() is None,logpath.read_text()
            def feed(i):
                if i<10:truth=np.array([i*.3,0,0])
                elif i<20:truth=np.array([3,(i-10)*.2,0])
                elif i<30:truth=np.array([3-(i-20)*.3,2,0])
                elif i<40:truth=np.array([0,2-(i-30)*.2,0])
                else:truth=np.array([(i-40)*.1,0,0])
                p=truth+np.array([.012*i,-.003*i,0]);stamp=node.get_clock().now().to_msg()
                cloud=PointCloud2();cloud.header.stamp=stamp;cloud.header.frame_id='base_link'
                cloud.height=1;cloud.width=len(world);cloud.fields=[PointField(name=name,offset=4*n,datatype=7,count=1) for n,name in enumerate(('x','y','z','intensity'))]
                points=np.column_stack((world-truth,np.ones(len(world)))).astype('<f4')
                cloud.point_step=16;cloud.row_step=16*len(points);cloud.is_dense=True;cloud.data=points.tobytes()
                odom=Odometry();odom.header.stamp=stamp;odom.header.frame_id='odom';odom.child_frame_id='base_link';odom.pose.pose.orientation.w=1.
                odom.pose.pose.position.x=float(p[0]);odom.pose.pose.position.y=float(p[1]);clouds.publish(cloud);odoms.publish(odom)
            try:
                pump(1.5)
                for i in range(44):feed(i);pump(.19)
                for _ in range(12):feed(43);pump(.1)
                maps_before_pause=len(maps)
                for _ in range(30):feed(43);pump(.2)
                assert len(maps)>=maps_before_pause+4,'Stationary map stopped publishing; exploration could deadlock after pause'
                assert statuses and statuses[-1]['loops']>=1,statuses[-10:]
                assert maps and np.count_nonzero(np.array(maps[-1].data)==0)>100
                assert True in readiness and any(not r for r in readiness[readiness.index(True)+1:]),readiness
                assert readiness[-1] is True
                assert offsets and abs(offsets[-1]+.012*43)<.12,offsets[-5:]
                service=node.create_client(SaveMaps,'/pgo/save_maps');assert service.wait_for_service(timeout_sec=2)
                request=SaveMaps.Request();request.file_path=tmp;request.save_patches=True
                future=service.call_async(request);deadline=time.monotonic()+5
                while not future.done() and time.monotonic()<deadline:pump(.02)
                assert future.done() and future.result().success
                poses=(Path(tmp)/'poses.txt').read_text().splitlines()
                assert len(poses)>30 and all(len(line.split())==8 for line in poses)
                assert (Path(tmp)/'map.pcd').exists() and (Path(tmp)/'patches/0.pcd').exists()
                print(json.dumps({'status':statuses[-1],'map_updates':len(maps),'offset_x':offsets[-1],
                    'ready_false_transitions':sum(not x for x in readiness),'saved_keyframes':len(poses)},indent=2))
                print('PASS real ROS PGO replay, loop-map readiness transition, corrected TF, grid and save service')
            finally:
                process.send_signal(signal.SIGINT)
                try:process.wait(timeout=8)
                except subprocess.TimeoutExpired:os.killpg(process.pid,signal.SIGKILL);process.wait()
                print(logpath.read_text())
    node.destroy_node();rclpy.shutdown()

if __name__=='__main__':main()
