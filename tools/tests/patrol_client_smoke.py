#!/usr/bin/env python3
"""Decision -> topic -> installed nav_pose -> mock Nav2 action; no hardware."""
import os
import math
import signal
import subprocess
import tempfile
import threading
import time
from pathlib import Path
import yaml
import rclpy
from rclpy.action import ActionServer, GoalResponse, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from nav2_msgs.action import NavigateToPose
from rm_interfaces.msg import GamePara, OwnPara, Goal
from rosgraph_msgs.msg import Clock


def main():
    assert os.environ.get('ROS_DOMAIN_ID'), 'Use an isolated ROS domain'
    rclpy.init()
    node = rclpy.create_node('patrol_client_test')
    executor = MultiThreadedExecutor(num_threads=4); executor.add_node(node)
    worker = threading.Thread(target=executor.spin); worker.start()
    observed = []
    abort_at = None
    def accept(request):
        # Exercise queued decisions while a goal response is outstanding.
        time.sleep(.15)
        return GoalResponse.ACCEPT
    def execute(handle):
        p = handle.request.pose
        observed.append((p.header.frame_id, p.pose.position.x, p.pose.position.y, p.pose.position.z))
        if abort_at is not None and len(observed) == abort_at: handle.abort()
        else: handle.succeed()
        return NavigateToPose.Result()
    server = ActionServer(node, NavigateToPose, 'navigate_to_pose', execute,
                          goal_callback=accept, cancel_callback=lambda _: CancelResponse.ACCEPT,
                          callback_group=ReentrantCallbackGroup())
    game = node.create_publisher(GamePara, 'game_para', 10)
    hp = node.create_publisher(OwnPara, 'own_para', 10)
    manual = node.create_publisher(Goal, 'goal_pose', 10)
    clock = node.create_publisher(Clock, '/clock', 10)
    processes = []
    sim_seconds = 0.
    def pump(seconds, simulated=False):
        nonlocal sim_seconds
        end = time.monotonic()+seconds
        while time.monotonic()<end:
            if simulated:
                sim_seconds += .1
                m = Clock();m.clock.sec=int(sim_seconds);m.clock.nanosec=int(sim_seconds%1*1e9);clock.publish(m)
            time.sleep(.02)
            if not all(p.poll() is None for p in processes):
                for log in Path(temp).glob('nodes_*.log'): print(log.read_text(),flush=True)
                raise AssertionError('A test node exited unexpectedly')
    def until(predicate, simulated=False, timeout=9):
        end=time.monotonic()+timeout
        while not predicate() and time.monotonic()<end:pump(.05,simulated)
        assert predicate(), ('Timeout',observed)
    def stop():
        for p in processes:
            if p.poll() is None:p.send_signal(signal.SIGINT)
        for p in processes:
            try:p.wait(timeout=5)
            except subprocess.TimeoutExpired:os.killpg(p.pid,signal.SIGKILL);p.wait()
        processes.clear()
    try:
        with tempfile.TemporaryDirectory(prefix='patrol_client_') as temp:
            for index, simulated in enumerate([False, True]):
                observed.clear();sim_seconds=0.
                recovery=[-1.96-index,-1.85,0.]
                occupy=[1.04+index,-1.85,0.]
                path=Path(temp)/f'field_{index}.yaml'
                path.write_text(yaml.safe_dump({'nav_plan_node':{'ros__parameters':{'waypoints':{
                    'recovery':list(recovery),'occupy':list(occupy),'attack':list(occupy),'defend':list(recovery)}}}}))
                with (Path(temp)/f'nodes_{index}.log').open('w') as log:
                    processes.append(subprocess.Popen(['ros2','launch','nav_plan','nav_plan.launch.py',
                        f'patrol_file:={path}',f'use_sim_time:={str(simulated).lower()}'],stdout=log,stderr=subprocess.STDOUT,start_new_session=True))
                    processes.append(subprocess.Popen(['ros2','run','rm_bnrobot_function','nav_pose','--ros-args',
                        '-r','targetPose:=goal_pose','-p',f'use_sim_time:={str(simulated).lower()}'],stdout=log,stderr=subprocess.STDOUT,start_new_session=True))
                    until(lambda:game.get_subscription_count()>0 and manual.get_subscription_count()>0,simulated)
                    pump(6. if not simulated else 1.4,simulated)
                    assert not observed, ('Pre-match must not navigate to map origin',observed)
                    # The first target at the origin must be accepted, even though
                    # a default-initialized Goal also contains zero coordinates.
                    zero=Goal();zero.goal_frame_id='map';manual.publish(zero)
                    until(lambda:len(observed)==1,simulated)
                    assert observed[0]==('map',0.,0.,0.),observed
                    for _ in range(5):manual.publish(zero)
                    pump(.5,simulated);assert len(observed)==1,observed
                    own=OwnPara();own.maximum_hp=400;own.current_hp=400;hp.publish(own)
                    phase=GamePara();phase.game_progress=4;game.publish(phase)
                    until(lambda:len(observed)>=2,simulated)
                    assert observed[-1][0]=='map' and all(math.isclose(a,b,abs_tol=1e-6) for a,b in zip(observed[-1][1:],occupy)),observed
                    count=len(observed);pump(5.8 if not simulated else 1.4,simulated)
                    assert len(observed)==count, ('Periodic identical target restarted navigation',observed)
                    own.current_hp=50;hp.publish(own)
                    until(lambda:len(observed)>count,simulated)
                    assert observed[-1][0]=='map' and all(math.isclose(a,b,abs_tol=1e-6) for a,b in zip(observed[-1][1:],recovery)),observed
                    print(f'PASS clock={"sim" if simulated else "real"}, file={path.name}, pre-match idle, first origin, duplicate suppression, occupy={occupy}, recovery={recovery}')
                    stop()
                    print((Path(temp)/f'nodes_{index}.log').read_text())
            for simulated in [False, True]:
                observed.clear();sim_seconds=0.;abort_at=3 if simulated else None
                path=Path(temp)/'test_route.yaml'
                params={'patrol':{'loop':simulated,'wait_seconds':1.0,
                    'point_names':['zero','east'] if simulated else ['zero','same','east'],
                    'points':{'zero':[0.,0.,0.],'same':[0.,0.,0.],'east':[1.,0.,0.]}}}
                path.write_text(yaml.safe_dump({'nav_to_pose_client':{'ros__parameters':params}}))
                with (Path(temp)/'cycle.log').open('w') as log:
                    processes.append(subprocess.Popen(['ros2','run','rm_bnrobot_function','nav_pose','--ros-args',
                        '--params-file',str(path),'-p','patrol.mode:=test','-p',f'use_sim_time:={str(simulated).lower()}'],
                        stdout=log,stderr=subprocess.STDOUT,start_new_session=True))
                    until(lambda:len(observed)>=1,simulated)
                    if simulated:
                        pump(.5,False)
                        assert len(observed)==1, ('Paused simulation must not advance route',observed)
                    until(lambda:len(observed)>=3,simulated)
                    pump(2. if not simulated else .7,simulated)
                    assert len(observed)==3, ('Completion or abort must stop route',observed)
                    expected=[('map',0.,0.,0.),('map',1.,0.,0.),('map',0.,0.,0.)] if simulated else [
                        ('map',0.,0.,0.),('map',0.,0.,0.),('map',1.,0.,0.)]
                    assert observed==expected,observed
                    print(f'PASS test mode clock={"sim" if simulated else "real"}, ordered points, repeat coordinates, '+
                          ('loop and abort stop, paused clock' if simulated else 'one pass and stop'))
                    stop();print((Path(temp)/'cycle.log').read_text())
            # Missing coordinates must fail instead of silently using old map points.
            bad=Path(temp)/'invalid.yaml';bad.write_text('nav_plan_node:\n  ros__parameters:\n    waypoints:\n      recovery: [1.0, 2.0]\n')
            run=subprocess.run(['ros2','run','nav_plan','nav_plan_node','--ros-args','--params-file',str(bad)],capture_output=True,text=True,timeout=10)
            assert run.returncode!=0 and 'must contain finite' in run.stderr,(run.returncode,run.stderr)
            print('PASS invalid target file rejected')
    finally:
        stop();executor.shutdown();worker.join();server.destroy();node.destroy_node();rclpy.shutdown()

if __name__=='__main__':main()
