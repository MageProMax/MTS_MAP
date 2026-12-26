#!/usr/bin/python3
"""Actual custom_room stack startup and preview only. Never grants execution."""
import json
import os
import signal
import subprocess
import tempfile
import time
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile,DurabilityPolicy
from std_msgs.msg import String


def main():
    root=Path(__file__).resolve().parents[3]
    rclpy.init();node=Node('room_preview_smoke')
    qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
    states={key:[] for key in ('risk','alignment','guard','navigation')}
    for key,topic in [('risk','/semantic_risk/status'),('alignment','/semantic_sim/alignment_status'),('guard','/motion_guard/status'),('navigation','/semantic_navigation/status')]:
        node.create_subscription(String,topic,lambda m,k=key:states[k].append(json.loads(m.data)),qos)
    tasks=node.create_publisher(String,'/semantic_navigation/task',10)
    children=[];logs=[]
    with tempfile.TemporaryDirectory(prefix='room-preview-') as folder:
        env=dict(os.environ,GAZEBO_LOG_PATH=folder,GAZEBO_MASTER_URI='http://127.0.0.1:11359',GAZEBO_MODEL_DATABASE_URI='',
            GAZEBO_PLUGIN_PATH=str(root/'install/ros2_livox_simulation/lib')+':'+os.environ.get('GAZEBO_PLUGIN_PATH',''),
            LD_LIBRARY_PATH=str(root/'install/ros2_livox_simulation/lib')+':'+str(root/'install/livox_ros_driver2/lib')+':'+os.environ.get('LD_LIBRARY_PATH',''))
        commands=[('room', ['ros2','launch','sim_bringup','sim_nav_3d_total.launch.py','gui:=false','use_rviz:=false']),
            ('memory',['ros2','launch','rm_semantic_memory','memory.launch.py','db_path:='+folder+'/scene.sqlite3']),
            ('executor',['ros2','launch','rm_semantic_navigation','navigation.launch.py'])]
        try:
            for label,command in commands:
                log=(root/('artifacts/p0_p1/room_'+label+'.log')).open('w');logs.append(log)
                children.append(subprocess.Popen(command,env=env,stdout=log,stderr=subprocess.STDOUT,start_new_session=True))
            def wait(predicate,timeout):
                deadline=time.monotonic()+timeout
                while time.monotonic()<deadline:
                    rclpy.spin_once(node,timeout_sec=.05)
                    if predicate():return
                    if any(c.poll() is not None for c in children):raise AssertionError('room stack exited; inspect room_*.log')
                raise AssertionError('room preview timeout '+json.dumps({k:v[-1:] for k,v in states.items()}))
            wait(lambda:states['risk'] and states['risk'][-1].get('ready') and states['alignment'] and states['alignment'][-1].get('valid') and states['guard'],90.)
            wait(lambda:states['guard'][-1].get('stopped') and states['guard'][-1].get('unique_owner'),10.)
            assert not states['guard'][-1].get('allowed')
            tasks.publish(String(data=json.dumps(dict(task_id='p1-room-preview',map_id='custom_room_v1',instruction='去工作区',execute=False))))
            wait(lambda:any(s.get('task_id')=='p1-room-preview' and s['state'] in ('READY','FAILED') for s in states['navigation']),60.)
            terminal=next(s for s in reversed(states['navigation']) if s.get('task_id')=='p1-room-preview' and s['state'] in ('READY','FAILED'))
            assert not terminal.get('execute')
            report=dict(velocity_publishers=[dict(name=i.node_name,namespace=i.node_namespace) for i in node.get_publishers_info_by_topic('/cmd_vel')],scope='actual_custom_room_preview_no_motion',risk=states['risk'][-1],alignment=states['alignment'][-1],guard=states['guard'][-1],preview=terminal)
            (root/'artifacts/p0_p1/room_preview_validation.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
            print('Actual room preview: '+terminal['state']+' '+terminal.get('reason',''),flush=True)
            assert terminal['state']=='READY',terminal
        except Exception as exc:
            report=dict(scope='actual_custom_room_preview_no_motion',outcome='failed',reason=str(exc),
                **{k:(v[-1] if v else None) for k,v in states.items()})
            (root/'artifacts/p0_p1/room_preview_validation.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
            raise
        finally:
            for child in reversed(children):
                if child.poll() is None:os.killpg(child.pid,signal.SIGINT)
            for child in children:
                try:child.wait(timeout=10.)
                except subprocess.TimeoutExpired:
                    os.killpg(child.pid,signal.SIGKILL);child.wait()
            for log in logs:log.close()
            node.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()
