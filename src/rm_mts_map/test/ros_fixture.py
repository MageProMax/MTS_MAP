#!/usr/bin/python3
"""Real map_server + Nav2 planner + MTS/memory/risk/executor, preview only.

Uses an isolated ROS domain. Never starts a controller, Gazebo or cloud model.
"""
import argparse
import copy
import json
import os
from pathlib import Path
import signal
import subprocess
import time

import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile,DurabilityPolicy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import OccupancyGrid
from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import TransformBroadcaster

from rm_mts_map.node import MTSNode
from rm_semantic_memory.node import MemoryNode
from rm_semantic_navigation.risk_node import SemanticRisk
from rm_semantic_navigation.node import SemanticNavigation

ROOT=Path(__file__).resolve().parents[3]


class Fixture(Node):
    def __init__(self):
        super().__init__('mts_acceptance')
        self.tf=TransformBroadcaster(self)
        self.latest={};self.navigation=[];self.responses={};self.updates={};self.live_map=None
        qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid,'/map',self.map,qos)
        for key,topic in [('mts','/mts_map/status'),('risk','/semantic_risk/status'),('memory','/semantic_memory/status')]:
            self.create_subscription(String,topic,lambda m,key=key:self.latest.update({key:json.loads(m.data)}),qos)
        self.create_subscription(String,'/semantic_navigation/status',lambda m:self.navigation.append(json.loads(m.data)),qos)
        self.create_subscription(String,'/mts_map/result',lambda m:self.responses.update({json.loads(m.data)['request_id']:json.loads(m.data)}),10)
        self.create_subscription(String,'/mts_map/update_result',lambda m:self.updates.update({json.loads(m.data)['request_id']:json.loads(m.data)}),10)
        self.query=self.create_publisher(String,'/mts_map/query',10)
        self.update=self.create_publisher(String,'/mts_map/update',10)
        self.tasks=self.create_publisher(String,'/semantic_navigation/task',10)
        self.create_timer(.05,self.tick)

    def map(self,msg):self.live_map=msg

    def tick(self):
        transform=TransformStamped();transform.header.frame_id='map';transform.child_frame_id='base_link'
        transform.header.stamp=self.get_clock().now().to_msg()
        transform.transform.translation.x=-1.96;transform.transform.translation.y=-1.85
        transform.transform.rotation.w=1.;self.tf.sendTransform(transform)


def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--output',required=True)
    parser.add_argument('--visualize',action='store_true',help='open RViz for the map, topology and preview path')
    options=parser.parse_args();output=Path(options.output).resolve()
    if options.visualize and not (os.environ.get('DISPLAY') or os.environ.get('WAYLAND_DISPLAY')):
        parser.error('--visualize requires a desktop DISPLAY or WAYLAND_DISPLAY')
    if output.exists():parser.error('output exists; preserve previous results')
    if not os.environ.get('ROS_DOMAIN_ID'):parser.error('set an isolated ROS_DOMAIN_ID')
    output.mkdir(parents=True)
    map_yaml=ROOT/'src/rm_bnrobot_nav/maps/room.yaml'
    parameters=['--ros-args','-p','use_sim_time:=false','-p','scene_topic:=/mts_map/scene',
        '-p','db_path:='+str(output/'memory.sqlite3'),'-p','require_motion_guard:=false','-p','require_mts_map:=true',
        '-p','map_yaml:='+str(map_yaml),'-p','pcd_map:='+str(ROOT/'src/rm_bnrobot_nav/maps/pcd/simmap_normal.pcd'),
        '-p','annotations:='+str(ROOT/'src/rm_mts_map/config/custom_room.yaml'),
        '-p','state_path:='+str(output/'closures.json')]
    rclpy.init(args=parameters)
    executor=SingleThreadedExecutor();nodes=[];processes=[];logs=[]
    report=dict(passed=False,scope='real_nav2_map_server_planner_and_mts_preview_no_motion_no_cloud',
                visualization=dict(gazebo=False,rviz=options.visualize))
    try:
        fixture=Fixture();mts=MTSNode();memory=MemoryNode();risk=SemanticRisk();navigation=SemanticNavigation()
        nodes=[fixture,mts,memory,risk,navigation]
        for node in nodes:executor.add_node(node)
        for name,command in [
            ('map_server',['/opt/ros/humble/lib/nav2_map_server/map_server','--ros-args','-p','yaml_filename:='+str(map_yaml)]),
            ('planner',['/opt/ros/humble/lib/nav2_planner/planner_server','--ros-args','--params-file',
                str(ROOT/'src/rm_semantic_navigation/test/risk_nav2_params.yaml')])]:
            log=(output/(name+'.log')).open('w');logs.append(log)
            processes.append(subprocess.Popen(command,stdout=log,stderr=subprocess.STDOUT,start_new_session=True))

        if options.visualize:
            log=(output/'rviz.log').open('w');logs.append(log)
            processes.append(subprocess.Popen(['rviz2','-d',
                str(ROOT/'src/rm_bringup/real_bringup/rviz/nav_final.rviz'),
                '--ros-args','-p','use_sim_time:=false'],stdout=log,stderr=subprocess.STDOUT,start_new_session=True))

        def wait(predicate,timeout=20.):
            deadline=time.monotonic()+timeout
            while time.monotonic()<deadline:
                executor.spin_once(timeout_sec=.02)
                if predicate():return
                if any(p.poll() is not None for p in processes):raise AssertionError('validation process exited; inspect run logs')
            raise AssertionError('timeout: '+str(fixture.navigation[-4:])+' '+str(fixture.latest.get('mts')))

        def settle(seconds):
            deadline=time.monotonic()+seconds;wait(lambda:time.monotonic()>=deadline,seconds+3.)

        def query(request):
            fixture.query.publish(String(data=json.dumps(request,ensure_ascii=False)))
            wait(lambda:request['request_id'] in fixture.responses)
            return fixture.responses[request['request_id']]

        for name in ('map_server','planner_server'):
            client=fixture.create_client(ChangeState,'/'+name+'/change_state')
            wait(client.service_is_ready)
            for transition in (Transition.TRANSITION_CONFIGURE,Transition.TRANSITION_ACTIVATE):
                request=ChangeState.Request();request.transition.id=transition
                future=client.call_async(request);wait(future.done);assert future.result().success,name
        wait(lambda:mts.ready() and memory.received>=3 and risk.scene_wall and navigation.grid is not None and navigation.planner.server_is_ready())
        settle(.5)
        assert np.array_equal(np.asarray(fixture.live_map.data).reshape(mts.model.grid.data.shape),mts.model.grid.data),'map_server semantics differ from MTS loader'
        unknown=int(np.sum(mts.model.grid.data<0));assert unknown>0
        report['metric']=dict(unknown_cells=unknown,nodes=len(mts.model.nodes),edges=len(mts.model.graph['edges']))
        route=query(dict(request_id='route-open',operation='route',start=[-1.96,-1.85],target='west_storage'))
        assert route['ok'] and route['reachable'],route
        report['open_route']={k:route[k] for k in ('target_id','node_ids','edge_ids','length_m','map_version')}

        fixture.tasks.publish(String(data=json.dumps(dict(task_id='mts-preview',map_id='custom_room_v1',instruction='去工作区',execute=False),ensure_ascii=False)))
        terminal={'READY','FAILED','REJECTED','BLOCKED'}
        wait(lambda:any(s['task_id']=='mts-preview' and s['state'] in terminal for s in fixture.navigation),60.)
        states=[s for s in fixture.navigation if s['task_id']=='mts-preview']
        assert states[-1]['state']=='READY',states[-1]
        assert {'CHECKING_TOPOLOGY','CHECKING_MTS_PATH'} <= {s['state'] for s in states}
        assert not navigation.navigator.server_is_ready(),'a controller/navigator unexpectedly exists in the isolated domain'
        report['preview']=states[-1]

        old_version=copy.deepcopy(mts.model.version)
        fixture.tasks.publish(String(data=json.dumps(dict(task_id='mts-version-change',map_id='custom_room_v1',
            instruction='去储物区',execute=False),ensure_ascii=False)))
        wait(lambda:navigation.task is not None and navigation.task['id']=='mts-version-change' and
            navigation.task['state'] in ('CHECKING_TOPOLOGY','PLANNING'))
        fixture.update.publish(String(data=json.dumps(dict(request_id='close-entry',expected_version=old_version,
            portal_id='northwest_entry',blocked=True))))
        wait(lambda:'close-entry' in fixture.updates)
        assert fixture.updates['close-entry']['ok'],fixture.updates['close-entry']
        wait(lambda:any(s['task_id']=='mts-version-change' and s['state'] in ('FAILED','BLOCKED') for s in fixture.navigation))
        report['active_preview_invalidated']=[s for s in fixture.navigation if s['task_id']=='mts-version-change'][-1]
        wait(lambda:fixture.latest.get('mts',{}).get('map_version')==mts.model.version)
        blocked=query(dict(request_id='route-closed',operation='route',start=[-1.96,-1.85],target='west_storage'))
        assert not blocked['ok'] and 'disconnected' in blocked['error'],blocked
        stale=query(dict(request_id='old-version',operation='regions',expected_version=old_version))
        assert not stale['ok'] and 'version changed' in stale['error']
        report['closure']=dict(blocked_route=blocked,stale_query=stale,persisted=(output/'closures.json').is_file())

        executor.remove_node(mts);mts.destroy_node();nodes.remove(mts)
        mts=MTSNode();executor.add_node(mts);nodes.append(mts)
        wait(mts.ready)
        assert mts.model.closed=={'northwest_entry'},'closed gate reopened after restart'
        report['restart_preserved_closure']=True

        # Inject a different map in the isolated domain, then remove that
        # publisher. The fault must stay latched and old memory must block.
        qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        changed=fixture.create_publisher(OccupancyGrid,'/map',qos)
        altered=copy.deepcopy(fixture.live_map);data=list(altered.data)
        index=next(i for i,v in enumerate(data) if v==0);data[index]=100;altered.data=data
        settle(.3);changed.publish(altered)
        wait(lambda:mts.latched)
        fixture.destroy_publisher(changed)
        wait(lambda:memory.store.alignment_blocks.get(mts.model.map_id) is not None)
        assert not mts.ready()
        report['map_change_blocked']=True
        report['no_gazebo_truth']=fixture.count_publishers('/semantic_sim/ground_truth')==0
        assert report['no_gazebo_truth']
        report['passed']=True
        print('PASS real Nav2 preview, map_server unknown cells, MTS route, gate closure, version rejection, persisted state and map-change blocking',flush=True)
    except Exception as exc:
        report['error']=str(exc)
        raise
    finally:
        (output/'result.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
        for process in processes:
            try:os.killpg(process.pid,signal.SIGINT)
            except ProcessLookupError:pass
        for process in processes:
            try:process.wait(timeout=8)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid,signal.SIGKILL);process.wait()
        for node in reversed(nodes):
            executor.remove_node(node);node.destroy_node()
        executor.shutdown()
        for log in logs:log.close()
        rclpy.try_shutdown()


if __name__=='__main__':main()
