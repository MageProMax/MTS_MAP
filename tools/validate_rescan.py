#!/usr/bin/python3
"""Fresh ICP/Nav2/semantic validation of a rescan candidate, preview only."""
import argparse
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time
import uuid
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile,DurabilityPolicy
from std_msgs.msg import String


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--scan',required=True);parser.add_argument('--candidate',choices=['pgo','observed_reference'],required=True)
    parser.add_argument('--output',required=True);args=parser.parse_args()
    if os.environ.get('ROS_DOMAIN_ID')!='78':parser.error('validation requires isolated ROS_DOMAIN_ID=78')
    root=Path(__file__).resolve().parents[1];scan=Path(args.scan).resolve();output=Path(args.output).resolve()
    if output.exists():parser.error('output must be a fresh directory')
    output.mkdir(parents=True);candidate=scan/args.candidate
    quality=json.loads((scan/'map_quality.json').read_text())['candidates'][args.candidate]
    transform=quality['world_to_map'];tx,ty=transform['translation_xy'];a=transform['yaw'];c,s=math.cos(a),math.sin(a)
    initial=[tx+c*(-1.96)-s*(-1.85),ty+s*(-1.96)+c*(-1.85),a]
    rclpy.init();node=Node('rescan_navigation_preview')
    states={k:[] for k in ('alignment','guard','risk','navigation')};arrived={}
    qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
    for key,topic in [('alignment','/semantic_sim/alignment_status'),('guard','/motion_guard/status'),('risk','/semantic_risk/status'),('navigation','/semantic_navigation/status')]:
        def receive(m,k=key):states[k].append(json.loads(m.data));arrived[k]=time.monotonic()
        node.create_subscription(String,topic,receive,qos)
    tasks=node.create_publisher(String,'/semantic_navigation/task',10);children=[];logs=[];previews=[];result={}
    env=dict(os.environ,GAZEBO_MASTER_URI='http://127.0.0.1:11363',GAZEBO_MODEL_DATABASE_URI='',GAZEBO_LOG_PATH=str(output/'gazebo'),
        GAZEBO_PLUGIN_PATH=str(root/'install/ros2_livox_simulation/lib')+':'+os.environ.get('GAZEBO_PLUGIN_PATH',''))
    for key in ('DISPLAY','XAUTHORITY','WAYLAND_DISPLAY','XDG_RUNTIME_DIR'):env.pop(key,None)
    commands=[('room',['ros2','launch','sim_bringup','sim_nav_3d_total.launch.py','gui:=false','use_rviz:=false',
        'map:='+str(candidate/'nav2_observed/map.yaml'),'pcd_map:='+str(candidate/'map.pcd'),
        'initial_pose_x:='+str(initial[0]),'initial_pose_y:='+str(initial[1]),'initial_pose_yaw:='+str(initial[2])]),
        ('memory',['ros2','launch','rm_semantic_memory','memory.launch.py','db_path:='+str(output/'scene.sqlite3')]),
        ('executor',['ros2','launch','rm_semantic_navigation','navigation.launch.py'])]
    def latest(k):return states[k][-1] if states[k] else {}
    def wait(predicate,timeout):
        deadline=time.monotonic()+timeout
        while time.monotonic()<deadline:
            rclpy.spin_once(node,timeout_sec=.03)
            if predicate():return
            if any(p.poll() is not None for p in children):raise RuntimeError('validation child exited')
            if latest('alignment').get('latched_fault'):raise RuntimeError('alignment fault latched')
        raise TimeoutError('validation timed out '+json.dumps({k:latest(k) for k in states}))
    def ready():
        g=latest('guard')
        return latest('alignment').get('valid') and latest('risk').get('ready') and g.get('stopped') and g.get('unique_owner') and not g.get('allowed') and not g.get('latched')
    def hold(duration):
        deadline=time.monotonic()+duration
        while time.monotonic()<deadline:
            rclpy.spin_once(node,timeout_sec=.03)
            if not ready() or any(time.monotonic()-arrived.get(k,0)>2. for k in ('alignment','risk','guard')):
                raise RuntimeError('fresh stable alignment/risk/guard lost during hold')
    try:
        for name,command in commands:
            log=(output/(name+'.log')).open('w');logs.append(log)
            children.append(subprocess.Popen(command,env=env,stdout=log,stderr=subprocess.STDOUT,start_new_session=True))
        wait(ready,150.);start=len(states['alignment']);print('ALIGNMENT READY; holding 30s',flush=True);hold(30.)
        for target in ('east_workspace','west_storage','central_passage'):
            tid='rescan-preview-'+uuid.uuid4().hex[:8]
            tasks.publish(String(data=json.dumps(dict(task_id=tid,map_id='custom_room_v1',instruction='去'+target,execute=False))))
            wait(lambda:any(v.get('task_id')==tid and v['state'] in ('READY','FAILED','REJECTED') for v in states['navigation']),60.)
            terminal=next(v for v in reversed(states['navigation']) if v.get('task_id')==tid and v['state'] in ('READY','FAILED','REJECTED'))
            previews.append(dict(region_id=target,**terminal));print('PREVIEW '+target+' '+terminal['state'],flush=True)
        print('POST-PREVIEW HOLD 30s',flush=True);hold(30.)
        residuals=[v['position_residual_m'] for v in states['alignment'][start:] if 'position_residual_m' in v]
        result=dict(state='PASSED' if sum(p['state']=='READY' for p in previews)>=2 and max(residuals,default=1.)<=.30 else 'LIMITED',
            candidate=args.candidate,initial_pose=initial,previews=previews,execute=False,
            held_max_position_residual_m=max(residuals,default=None),held_valid_samples=len(residuals),hold_wall_s=60.,
            wall_geometry_rmse_m=quality['geometry']['point_to_surface_rmse_m'])
    except Exception as exc:result.update(state='FAILED',reason=str(exc),candidate=args.candidate,execute=False,previews=previews,initial_pose=initial)
    finally:
        result.update(final_alignment=latest('alignment'),final_guard=latest('guard'),final_risk=latest('risk'))
        (output/'result.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
        (output/'events.json').write_text(json.dumps(states,ensure_ascii=False,indent=2)+'\n')
        for p in reversed(children):
            if p.poll() is None:os.killpg(p.pid,signal.SIGINT)
        for p in children:
            try:p.wait(timeout=10.)
            except subprocess.TimeoutExpired:os.killpg(p.pid,signal.SIGKILL);p.wait()
        for log in logs:log.close()
        node.destroy_node();rclpy.shutdown()
    print('VALIDATION '+json.dumps(result,ensure_ascii=False),flush=True)
    if result['state']!='PASSED':raise SystemExit(1)


if __name__=='__main__':main()
