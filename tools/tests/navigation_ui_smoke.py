#!/usr/bin/env python3
"""Offscreen Qt + actual C++ client/control services + mock Nav2 action, no hardware."""
import importlib.util,os,signal,subprocess,tempfile,threading,time
from pathlib import Path
import yaml
import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer,CancelResponse,GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from nav2_msgs.action import NavigateToPose
from rm_interfaces.srv import ConfigurePatrol
from rm_interfaces.msg import NavigationStatus,GamePara,OwnPara,Goal
from nav_msgs.msg import OccupancyGrid
from tf2_msgs.msg import TFMessage
from geometry_msgs.msg import TransformStamped
from std_msgs.msg import Bool,String
from std_srvs.srv import Trigger
from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy
from PyQt5 import QtWidgets as W

ROOT=Path(__file__).resolve().parents[2]

def main():
 assert os.environ.get('ROS_DOMAIN_ID');rclpy.init();app=W.QApplication([])
 spec=importlib.util.spec_from_file_location('nav_ui',ROOT/'src/rm_bnrobot_function/src/nav_client_ui.py');module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
 mock=Node('ui_mock_nav2');exe=MultiThreadedExecutor(num_threads=4);exe.add_node(mock);worker=threading.Thread(target=exe.spin);worker.start()
 intents=[];mock.create_subscription(Goal,'/navigation/exploration_target',intents.append,10)
 observed=[];cancelled=[];release=threading.Event();statuses=[];emergencies=[]
 def execute(handle):
  observed.append((handle.request.pose.pose.position.x,handle.request.pose.pose.position.y))
  while not release.is_set() and not handle.is_cancel_requested:time.sleep(.01)
  if handle.is_cancel_requested:cancelled.append(True);handle.canceled()
  else:handle.succeed()
  return NavigateToPose.Result()
 def accept(goal):
  if abs(goal.pose.pose.position.x-6.)<1e-6:time.sleep(1.5)
  return GoalResponse.ACCEPT
 action=ActionServer(mock,NavigateToPose,'navigate_to_pose',execute,goal_callback=accept,cancel_callback=lambda _:CancelResponse.ACCEPT,callback_group=ReentrantCallbackGroup())
 mock.create_subscription(NavigationStatus,'/navigation/client/status',lambda m:statuses.append(m),10)
 mock.create_subscription(Bool,'/emergency_stop',lambda m:emergencies.append(m.data),10)
 maps=mock.create_publisher(OccupancyGrid,'/map',QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE))
 node=Node('ui_test_console');ui=module.NavigationConsole(node);ui.show()
 processes=[]
 def pump(seconds):
  end=time.monotonic()+seconds
  while time.monotonic()<end:app.processEvents();time.sleep(.005)
  assert all(p.poll() is None for p in processes),'Client exited'
 def until(check,seconds=8):
  end=time.monotonic()+seconds
  while (not check() or ui.busy) and time.monotonic()<end:pump(.04)
  assert check(),('Timeout',observed,ui.log.toPlainText())
 try:
  (ROOT/'log/navigation_ui_20261014').mkdir(parents=True,exist_ok=True)
  with (ROOT/'log/navigation_ui_20261014/nodes.log').open('w') as log:
   processes.append(subprocess.Popen(['ros2','run','rm_bnrobot_function','nav_pose','--ros-args','-r','targetPose:=goal_pose'],stdout=log,stderr=subprocess.STDOUT,start_new_session=True))
   until(lambda:ui.last_status>0)
   grid=OccupancyGrid();grid.header.frame_id='map';grid.info.width=200;grid.info.height=70;grid.info.resolution=.1;grid.info.origin.position.x=-5.;grid.info.origin.position.y=-3.5;grid.info.origin.orientation.w=1.;grid.data=[0]*(200*70)
   for y in range(70):
    for x in range(200):
     if x<2 or x>197 or y<2 or y>67:grid.data[y*200+x]=100
   maps.publish(grid);until(lambda:ui.map_view.has_map)
   ui.table.setRowCount(0);ui.add_point(values=('p1',0.,0.,0.));ui.add_point(values=('p2',1.,0.,0.));ui.loop.setChecked(False);ui.wait.setValue(.05)
   ui.table.selectRow(0);ui.map_selected(.2,-.3);assert ui.points()[0][1:]==(.2,-.3,0.)
   with tempfile.TemporaryDirectory(prefix='ui_yaml_') as tmp:
    saved=Path(tmp)/'route.yaml';old=W.QFileDialog.getSaveFileName;W.QFileDialog.getSaveFileName=lambda *a,**k:(str(saved),'YAML')
    ui.save_file();W.QFileDialog.getSaveFileName=old
    assert yaml.safe_load(saved.read_text())['nav_to_pose_client']['ros__parameters']['patrol']['points']['p1']==[.2,-.3,0.]
    ui.apply_config();until(lambda:ui.applied);pump(.3);assert not observed,'Applying config must not start navigation'
    ui.control('start');until(lambda:len(observed)==1);until(lambda:statuses[-1].active)
    mts=mock.create_publisher(String,'/mts_navigation/status',10);pump(.2)
    mts.publish(String(data='{"task_id":"ui_fixture","state":"CHECKING_TOPOLOGY","reason":"test fixture","goal":[0.2,-0.3]}'))
    until(lambda:'MTS 拓扑预检' in ui.state_label.text())
    print('PASS desktop client displays MTS preflight state for the active point')
    ui.control('pause');until(lambda:cancelled);pump(.4);assert len(observed)==1
    ui.control('start');until(lambda:len(observed)==2);release.set();until(lambda:len(observed)==3 and statuses[-1].state=='complete')
    pump(.4);assert len(observed)==3
    ui.control('start');until(lambda:len(observed)>=5 and statuses[-1].state=='complete');assert len(observed)==5,'Restart a completed route from first point'
    release.clear();ui.control('start');until(lambda:len(observed)==6);ui.set_emergency(True)
    until(lambda:statuses[-1].emergency_stop and statuses[-1].paused);until(lambda:len(cancelled)>=2)
    ui.set_emergency(False);until(lambda:not statuses[-1].emergency_stop);pump(.4);assert len(observed)==6,'Emergency release must not automatically resume'
    ui.mode.setCurrentIndex(ui.mode.findData('manual'));ui.table.selectRow(1);ui.apply_config();until(lambda:ui.applied);release.set();ui.control('start');until(lambda:len(observed)==7 and statuses[-1].state=='complete');assert observed[-1]==(1.,0.)
    invalid=ConfigurePatrol.Request();invalid.mode='test';invalid.frame_id='map';invalid.wait_seconds=-1.0
    future=ui.configure.call_async(invalid);until(future.done);assert not future.result().success
    release.clear();ui.control('start');until(lambda:len(observed)==8);ui.control('stop');until(lambda:len(cancelled)>=3);pump(.4);assert len(observed)==8;release.set()
    processes.append(subprocess.Popen(['ros2','launch','nav_plan','nav_plan.launch.py'],stdout=log,stderr=subprocess.STDOUT,start_new_session=True))
    until(lambda:ui.decision.service_is_ready())
    ui.load_file(ROOT/'src/nav_referee/nav_plan/config/patrol/custom_room.yaml')
    ui.table.item(1,1).setText('2.0');ui.table.item(1,2).setText('1.0');ui.apply_config();until(lambda:ui.applied)
    ui.control('start')
    game=mock.create_publisher(GamePara,'/game_para',10);own=mock.create_publisher(OwnPara,'/own_para',10)
    pump(.3);m=OwnPara();m.maximum_hp=400;m.current_hp=400;own.publish(m);phase=GamePara();phase.game_progress=4;game.publish(phase)
    until(lambda:len(observed)==9);assert observed[-1]==(2.,1.),observed
    # Verify the GUI can enable mapless exploration without a waypoint file.
    frontier=Node('frontier_explorer');exe.add_node(frontier)
    until(lambda:'frontier_explorer' in ui.node.get_node_names())
    ui.mode.setCurrentIndex(ui.mode.findData('explore'));ui.apply_config();until(lambda:ui.applied)
    pump(.3);assert len(observed)==9;ui.control('start');pump(.2);assert len(observed)==9
    goals=frontier.create_publisher(Goal,'/navigation/exploration_goal',10);pump(.3)
    candidate=Goal();candidate.goal_frame_id='map';candidate.goal_x=3.;candidate.goal_y=2.;goals.publish(candidate)
    until(lambda:len(observed)==10 and statuses[-1].state=='complete')
    release.clear();candidate.goal_x=4.;goals.publish(candidate);until(lambda:len(observed)==11)
    clear=mock.create_client(Trigger,'/navigation/client/clear_exploration_goal');assert clear.wait_for_service(timeout_sec=2)
    future=clear.call_async(Trigger.Request());until(future.done);assert future.result().success
    until(lambda:len(cancelled)>=4);assert not statuses[-1].paused
    release.set();candidate.goal_x=5.;goals.publish(candidate);until(lambda:len(observed)==12 and statuses[-1].state=='complete')
    old_source=mock.create_publisher(Goal,'/goal_pose',10);pump(.2);candidate.goal_x=9.;old_source.publish(candidate);pump(.4);assert len(observed)==12
    # A map click in automatic exploration becomes a manual takeover, with
    # no motion until Start; the clicked target must no longer be ignored.
    before=len(observed);ui.table.selectRow(0);ui.map_selected(3.551,-2.897)
    assert ui.mode.currentData()=='manual' and ui.table.isEnabled()
    pump(.2);assert len(observed)==before
    ui.control('start');until(lambda:len(observed)==before+1 and statuses[-1].state=='complete')
    assert observed[-1]==(3.551,-2.897)
    assert statuses[-1].mode=='manual'
    ui.mode.setCurrentIndex(ui.mode.findData('explore'));ui.control('start')
    until(lambda:statuses[-1].mode=='explore' and not statuses[-1].paused and not ui.busy)
    assert '前沿' in statuses[-1].message
    print('PASS exploration map click switches to manual, explicit Start sends clicked coordinates, resume exploration reports waiting frontier')
    # Unknown clicks describe an exploration destination, never a direct
    # NavigateToPose across unknown cells. Known intermediate goals still work.
    ui.table.selectRow(0)
    col=int((4.018-grid.info.origin.position.x)/grid.info.resolution);row=int((-3.083-grid.info.origin.position.y)/grid.info.resolution)
    grid.data[row*grid.info.width+col]=-1;maps.publish(grid)
    until(lambda:ui.map_view.value_at(4.018,-3.083)==-1)
    ui.map_selected(4.018,-3.083);assert ui.mode.currentData()=='explore_goal'
    before=len(observed);ui.control('start')
    until(lambda:statuses[-1].mode=='explore_goal' and not statuses[-1].paused and not ui.busy)
    until(lambda:intents and intents[-1].goal_frame_id=='map')
    assert intents[-1].goal_x==4.018 and intents[-1].goal_y==-3.083
    pump(.2);assert len(observed)==before,'Unknown destination sent directly to Nav2'
    candidate.goal_x=.8;candidate.goal_y=0.;goals.publish(candidate)
    until(lambda:len(observed)==before+1 and statuses[-1].state=='complete')
    assert observed[-1]==(.8,0.)
    print('PASS unknown map click sends guided exploration intention, no blind Nav2 goal, reachable intermediate accepted')
    exe.remove_node(frontier);frontier.destroy_node()
    # Flood the TF subscription while receiving service/action replies. The
    # GUI must drain callbacks fast enough without starving Qt interaction.
    tf_pub=mock.create_publisher(TFMessage,'/tf',100)
    def flood_tf():
     t=TransformStamped();t.header.stamp=mock.get_clock().now().to_msg();t.header.frame_id='stress_parent';t.child_frame_id='stress_child';t.transform.rotation.w=1.
     tf_pub.publish(TFMessage(transforms=[t]))
    flood_timer=mock.create_timer(.001,flood_tf,callback_group=ReentrantCallbackGroup())
    # An old acceptance delayed by Nav2 must not hold up a new edited target.
    release.clear();ui.mode.setCurrentIndex(ui.mode.findData('manual'));ui.table.selectRow(0)
    ui.table.item(0,1).setText('6.0');ui.table.item(0,2).setText('0.0');ui.control('start')
    until(lambda:statuses[-1].state=='sending');pump(.1)
    ui.table.item(0,1).setText('7.0');started=time.monotonic();ui.control('start')
    until(lambda:(7.,0.) in observed,seconds=1.0)
    latency=time.monotonic()-started;assert latency<1.,latency
    until(lambda:statuses[-1].active);pump(1.6)
    assert statuses[-1].target.goal_x==7. and statuses[-1].active,'Stale accept changed newer goal state'
    print('PASS edit then start auto-applies; delayed old goal acceptance does not block new goal; latency',latency)
    release.set();mock.destroy_timer(flood_timer)
    # Use the project's actual map for the final offscreen preview.
    import numpy as np
    from PIL import Image
    meta=yaml.safe_load((ROOT/'src/rm_bnrobot_nav/maps/room.yaml').read_text())
    image=np.flipud(np.asarray(Image.open(ROOT/'src/rm_bnrobot_nav/maps/room.pgm')))
    grid.info.height,grid.info.width=image.shape;grid.info.resolution=float(meta['resolution'])
    grid.info.origin.position.x=float(meta['origin'][0]);grid.info.origin.position.y=float(meta['origin'][1])
    grid.data=np.where(image<100,100,np.where(image>250,0,-1)).astype(np.int8).ravel().tolist()
    maps.publish(grid);pump(.3);ui.table.selectRow(1);ui.map_view.fit_map();pump(.2)
    ui.grab().save(str(ROOT/'log/navigation_ui_20261014/preview.png'))
    print('PASS Qt map marking, YAML save, route configuration without motion, start/pause/resume, finite route restart, emergency cancellation and release, manual target, invalid config rejection, stop cancellation, live formal waypoint update, mapless mode without a route, stale source rejection and invalid exploration target cancellation')
 finally:
  release.set();ui.close()
  for p in processes:p.send_signal(signal.SIGINT)
  for p in processes:
   try:p.wait(timeout=5)
   except subprocess.TimeoutExpired:os.killpg(p.pid,signal.SIGKILL);p.wait()
  node.destroy_node();exe.shutdown();worker.join();action.destroy();mock.destroy_node();rclpy.shutdown()

if __name__=='__main__':main()
