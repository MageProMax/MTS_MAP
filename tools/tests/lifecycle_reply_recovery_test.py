#!/usr/bin/env python3
"""A completed lifecycle transition with a late reply must not freeze bringup."""
import os,signal,subprocess,threading,time
from pathlib import Path
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from lifecycle_msgs.srv import GetState,ChangeState
from std_srvs.srv import Trigger
assert os.environ.get('ROS_DOMAIN_ID');rclpy.init();node=rclpy.create_node('fake_nav_lifecycle')
state=1;calls=[];group=ReentrantCallbackGroup()
def get(req,res):res.current_state.id=state;return res
def change(req,res):
 global state
 calls.append(req.transition.id);state={1:2,3:3,4:2,2:1,5:4,6:4,7:4}.get(req.transition.id,state)
 if req.transition.id==1:time.sleep(3.)
 res.success=True;return res
node.create_service(GetState,'/fake_nav_lifecycle/get_state',get,callback_group=group)
node.create_service(ChangeState,'/fake_nav_lifecycle/change_state',change,callback_group=group)
executor=MultiThreadedExecutor(num_threads=4);executor.add_node(node);worker=threading.Thread(target=executor.spin);worker.start()
client=node.create_client(Trigger,'/lifecycle_manager_navigation/is_active');path=Path('log/map_click_20261014/lifecycle_recovery_nodes.log')
with path.open('w') as log:
 p=subprocess.Popen(['ros2','run','real_bringup','lifecycle_manager_resilient','--ros-args','-r','__node:=lifecycle_manager_navigation','-p','autostart:=true','-p','node_names:=[fake_nav_lifecycle]','-p','bond_timeout:=0.0'],stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
 try:
  assert client.wait_for_service(timeout_sec=8)
  future=client.call_async(Trigger.Request());end=time.monotonic()+10
  while not future.done() and time.monotonic()<end:time.sleep(.02)
  assert future.done() and future.result().success,(state,calls)
  assert state==3 and calls==[1,3],(state,calls)
  print('PASS delayed lifecycle reply recovered via actual state; configure occurs once; activation and manager is_active complete')
 finally:
  p.send_signal(signal.SIGINT)
  try:p.wait(timeout=6)
  except subprocess.TimeoutExpired:os.killpg(p.pid,signal.SIGKILL);p.wait()
executor.shutdown();worker.join();node.destroy_node();rclpy.shutdown()
assert 'checking actual state' in path.read_text()
