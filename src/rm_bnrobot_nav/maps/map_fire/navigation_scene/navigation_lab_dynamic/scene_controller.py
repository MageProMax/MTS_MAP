#!/usr/bin/env python3
"""ROS 2 Humble scripted kinematic doors/people. No autonomous human behavior."""
import argparse, json, math, queue, subprocess, threading
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_msgs.msg import Bool
from motion_math import person_pose,approach_angle,door_pose,pose_vector_request

class SceneController(Node):
    def __init__(self,backend,rate):
        super().__init__('navigation_scene_controller',parameter_overrides=[Parameter('use_sim_time',Parameter.Type.BOOL,True)])
        self.cfg=json.loads((Path(__file__).parent/'motion_config.json').read_text())
        self.backend=backend;self.doors={d['id']:d for d in self.cfg['doors']}
        self.angles={k:math.pi/2 if d['default_open'] else 0 for k,d in self.doors.items()}
        self.targets=dict(self.angles);self.enabled=True;self.walk_time=0;self.last=None;self.pending={};self.failures=0
        for key in self.doors:self.create_subscription(Bool,'/scene/'+key+'/open',lambda msg,k=key:self.set_door(k,msg.data),10)
        self.create_subscription(Bool,'/scene/people_enabled',self.set_people,10)
        if backend=='classic':
            from gazebo_msgs.srv import SetEntityState
            self.srv_type=SetEntityState;self.client=self.create_client(SetEntityState,'/scene_state/set_entity_state')
            self.get_logger().info('Waiting for /scene_state/set_entity_state')
            if not self.client.wait_for_service(timeout_sec=15):raise RuntimeError('Gazebo state service missing; use the supplied Classic world via gazebo_ros')
        else:
            self.mailbox=queue.Queue(maxsize=1);self.stop_event=threading.Event()
            self.worker=threading.Thread(target=self.fortress_worker,daemon=True);self.worker.start()
        self.create_timer(1/rate,self.tick)
        self.get_logger().info('Door commands: /scene/D1/open and /scene/D2/open (Bool); people: /scene/people_enabled. Waiting for /clock.')
    def set_door(self,key,value):self.targets[key]=self.doors[key]['open_angle'] if value else 0
    def set_people(self,msg):self.enabled=msg.data
    def tick(self):
        now=self.get_clock().now().nanoseconds/1e9
        if now<=0:return
        if self.last is None:self.last=now
        if now<self.last:self.walk_time=0
        dt=max(0,now-self.last);self.last=now
        if self.enabled:self.walk_time+=dt
        poses={}
        for key,d in self.doors.items():
            self.angles[key]=approach_angle(self.angles[key],self.targets[key],dt)
            poses[d['model']]=door_pose(d,self.angles[key])
        for p in self.cfg['people']:poses[p['model']]=person_pose(p,self.walk_time)
        if self.backend=='classic':
            for name,pose in poses.items():
                old=self.pending.get(name)
                if old is not None and not old.done():continue
                req=self.srv_type.Request();req.state.name=name;req.state.reference_frame='world'
                req.state.pose.position.x=float(pose[0]);req.state.pose.position.y=float(pose[1]);req.state.pose.position.z=float(pose[2])
                req.state.pose.orientation.z=math.sin(pose[3]/2);req.state.pose.orientation.w=math.cos(pose[3]/2)
                future=self.client.call_async(req);future.add_done_callback(self.check_classic);self.pending[name]=future
        else:
            try:self.mailbox.put_nowait(poses)
            except queue.Full:
                try:self.mailbox.get_nowait()
                except queue.Empty:pass
                try:self.mailbox.put_nowait(poses)
                except queue.Full:pass
    def check_classic(self,future):
        try:
            response=future.result()
            if not response.success:self.get_logger().error('SetEntityState rejected an entity pose')
        except Exception as e:self.get_logger().error(str(e))
    def fortress_worker(self):
        service='/world/'+self.cfg['world']+'/set_pose_vector'
        while not self.stop_event.is_set():
            try:poses=self.mailbox.get(timeout=.3)
            except queue.Empty:continue
            cmd=['ign','service','-s',service,'--reqtype','ignition.msgs.Pose_V','--reptype','ignition.msgs.Boolean','--timeout','300','--req',pose_vector_request(poses)]
            try:
                result=subprocess.run(cmd,capture_output=True,text=True,timeout=1)
                if result.returncode!=0 or 'true' not in result.stdout.lower():raise RuntimeError((result.stderr or result.stdout).strip()[:250])
                self.failures=0
            except Exception as e:
                self.failures+=1
                if self.failures==1 or self.failures%25==0:self.get_logger().error('Fortress pose command failed: '+str(e))
    def destroy_node(self):
        if hasattr(self,'stop_event'):self.stop_event.set();self.worker.join(timeout=1.5)
        super().destroy_node()

def main():
    parser=argparse.ArgumentParser();parser.add_argument('--backend',choices=['classic','fortress'],required=True);parser.add_argument('--rate',type=float)
    args,rosargs=parser.parse_known_args();rate=args.rate or (15 if args.backend=='classic' else 5)
    if not 1<=rate<=30:parser.error('rate must be 1..30 Hz')
    rclpy.init(args=rosargs);node=None
    try:node=SceneController(args.backend,rate);rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        if node:node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
if __name__=='__main__':main()
