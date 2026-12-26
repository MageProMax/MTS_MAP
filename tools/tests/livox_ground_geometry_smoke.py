#!/usr/bin/env python3
"""Isolated headless map_fire lidar regression; set unused ROS_DOMAIN_ID and GAZEBO_MASTER_URI."""
import os,sys,subprocess,signal,time
from pathlib import Path
root=Path(__file__).resolve().parents[2];out=root/'artifacts/map_fire_validation/near_cloud_20261027';out.mkdir(parents=True,exist_ok=True)
assert os.environ.get('ROS_DOMAIN_ID'), 'Set an unused ROS_DOMAIN_ID'
assert os.environ.get('GAZEBO_MASTER_URI') and ':11345' not in os.environ['GAZEBO_MASTER_URI'], 'Set an isolated Gazebo master port'
env=os.environ.copy();env.update(ROS_LOCALHOST_ONLY='1',GAZEBO_IP='127.0.0.1',ROS_LOG_DIR=str(out/'ros'))
log=open(out/'isolated_navigation.log','w');p=subprocess.Popen(['/usr/bin/python3','/opt/ros/humble/bin/ros2','launch',str(root/'src/rm_bnrobot_nav/maps/map_fire/navigation_test.launch.py'),'gui:=false','use_rviz:=false','use_ui:=false'],env=env,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
try:
 time.sleep(24)
 assert p.poll() is None,'launch exited'
 run=subprocess.run([sys.executable,str(root/'tools/tests/livox_near_cloud_snapshot.py'),'--assert-clear'],env=env,cwd=root,timeout=20,capture_output=True,text=True)
 print(run.stdout,flush=True);print(run.stderr,flush=True);assert run.returncode==0
finally:
 if p.poll() is None:os.killpg(p.pid,signal.SIGINT)
 try:p.wait(timeout=10)
 except subprocess.TimeoutExpired:os.killpg(p.pid,signal.SIGKILL);p.wait()
 log.close()
