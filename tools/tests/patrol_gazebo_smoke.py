#!/usr/bin/env python3
"""Run the installed test patrol client through actual Gazebo/Nav2; no manual action goals."""
import json
import os
import signal
import subprocess
import tempfile
import time
from pathlib import Path
import rclpy
from action_msgs.msg import GoalStatusArray
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from rm_interfaces.msg import OwnPara
from std_msgs.msg import Bool

ROOT=Path(__file__).resolve().parents[2]

def main():
    assert os.environ.get('ROS_DOMAIN_ID') and os.environ.get('GAZEBO_MASTER_URI')
    directory=ROOT/'log/patrol_client_20261014'
    result={'goals':{},'spinning_distance_m':0.,'nodes':[]}
    rclpy.init();node=rclpy.create_node('patrol_gazebo_test')
    statuses={};spin=False;previous=None
    def status(msg):
        for s in msg.status_list:
            uid=bytes(s.goal_info.goal_id.uuid).hex();statuses[uid]=s.status
        result['goals']=dict(statuses)
    def spinning(msg):
        nonlocal spin
        spin=msg.data
    def odom(msg):
        nonlocal previous
        p=msg.pose.pose.position
        if previous and spin:
            result['spinning_distance_m']+=((p.x-previous[0])**2+(p.y-previous[1])**2)**.5
        previous=(p.x,p.y);result['truth_xy']=[p.x,p.y]
    subscriptions=[node.create_subscription(GoalStatusArray,'/navigate_to_pose/_action/status',status,10),
        node.create_subscription(Bool,'/spin_active',spinning,10),
        node.create_subscription(Odometry,'/odom',odom,qos_profile_sensor_data)]
    hp=node.create_publisher(OwnPara,'/own_para',10)
    with tempfile.TemporaryDirectory(prefix='patrol_gazebo_') as temp:
        # Finite test route. Same canonical maps and shared action client as deployment.
        path=Path(temp)/'route.yaml';path.write_text('''nav_to_pose_client:
  ros__parameters:
    patrol:
      loop: false
      wait_seconds: 1.0
      point_names: [east, start]
      points:
        east: [1.04, -1.85, 0.0]
        start: [-1.96, -1.85, 0.0]
''')
        with (directory/'gazebo_nodes.log').open('w') as log:
            process=subprocess.Popen(['ros2','launch','sim_bringup','sim_nav_3d_total.launch.py','enable_motion_guard:=false','enable_semantic_ground_truth:=false','use_nav_plan:=true',
                'gui:=false','use_rviz:=false','patrol_mode:=test',f'patrol_file:={path}'],
                stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
            def pump(seconds):
                until=time.monotonic()+seconds
                while time.monotonic()<until:
                    rclpy.spin_once(node,timeout_sec=.01)
                    assert process.poll() is None,'Launch exited'
            try:
                hit=False;deadline=time.monotonic()+200
                while time.monotonic()<deadline:
                    pump(.1)
                    if not hit and 2 in statuses.values():
                        m=OwnPara();m.maximum_hp=400;m.current_hp=400;hp.publish(m);pump(.3)
                        m.current_hp=399;hp.publish(m);hit=True
                    if len(statuses)>=2 and all(s==4 for s in statuses.values()):break
                    assert all(s not in (5,6) for s in statuses.values()),statuses
                else:raise AssertionError(('Patrol timed out',statuses))
                pump(2.)
                assert len(statuses)==2 and all(s==4 for s in statuses.values()),statuses
                assert result['spinning_distance_m']>.5,result
                result['nodes']=node.get_node_names()
                assert 'nav_to_pose_client' in result['nodes'] and 'nav_plan_node' not in result['nodes'],result['nodes']
                print(json.dumps(result,indent=2));print('PASS actual Gazebo test-mode patrol, two automatic goals, finite route, one publisher, hit spin while navigating')
            finally:
                (directory/'gazebo_result.json').write_text(json.dumps(result,indent=2))
                process.send_signal(signal.SIGINT)
                try:process.wait(timeout=12)
                except subprocess.TimeoutExpired:os.killpg(process.pid,signal.SIGKILL);process.wait()
    node.destroy_node();rclpy.shutdown()

if __name__=='__main__':main()
