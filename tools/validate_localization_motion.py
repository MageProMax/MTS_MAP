#!/usr/bin/python3
"""Isolated actual Nav2 west->east motion; no cloud provider or decision layer.

Uses production semantic grounding, risk and motion guard; the simulator's
world pose is an independent consistency check, not a localization input.
"""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import time
import uuid
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger
import yaml


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', required=True)
    parser.add_argument('--param-file', required=True)
    args = parser.parse_args()
    if os.environ.get('ROS_DOMAIN_ID') != '76':
        parser.error('motion validation requires isolated ROS_DOMAIN_ID=76')
    root = Path(__file__).resolve().parents[1]
    output = Path(args.output).resolve()
    if output.exists(): parser.error('output must be a fresh directory')
    output.mkdir(parents=True)
    rclpy.init(); node = Node('localization_motion_validation')
    states = {k: [] for k in ('alignment', 'guard', 'risk', 'navigation')}
    arrival = {}; steps = []; children = []; logs = []; result = {}
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    for key, topic in [('alignment', '/semantic_sim/alignment_status'),
                       ('guard', '/motion_guard/status'), ('risk', '/semantic_risk/status'),
                       ('navigation', '/semantic_navigation/status')]:
        def receive(msg, k=key):
            states[k].append(json.loads(msg.data)); arrival[k] = time.monotonic()
        node.create_subscription(String, topic, receive, qos)
    task = node.create_publisher(String, '/semantic_navigation/task', 10)
    estop = node.create_client(Trigger, '/motion_guard/estop')
    env = dict(os.environ, GAZEBO_MASTER_URI='http://127.0.0.1:11365',
               GAZEBO_MODEL_DATABASE_URI='', GAZEBO_LOG_PATH=str(output/'gazebo'),
               GAZEBO_PLUGIN_PATH=str(root/'install/ros2_livox_simulation/lib')+':'+os.environ.get('GAZEBO_PLUGIN_PATH', ''))
    for key in ('DISPLAY', 'XAUTHORITY', 'WAYLAND_DISPLAY', 'XDG_RUNTIME_DIR'): env.pop(key, None)
    commands = [
        ('room', ['ros2', 'launch', 'sim_bringup', 'sim_nav_3d_total.launch.py',
                  'gui:=false', 'use_rviz:=false', 'param_file:='+str(Path(args.param_file).resolve())]),
        ('memory', ['ros2', 'launch', 'rm_semantic_memory', 'memory.launch.py', 'db_path:='+str(output/'scene.sqlite3')]),
        ('executor', ['ros2', 'launch', 'rm_semantic_navigation', 'navigation.launch.py'])]
    def latest(k): return states[k][-1] if states[k] else {}
    def spin():
        rclpy.spin_once(node, timeout_sec=.03)
        if any(p.poll() is not None for p in children): raise RuntimeError('validation child exited')
        if latest('alignment').get('latched_fault'): raise RuntimeError('alignment fault latched')
    def wait(predicate, timeout):
        deadline = time.monotonic()+timeout
        while time.monotonic() < deadline:
            spin()
            if predicate(): return
        raise TimeoutError('validation timed out: '+json.dumps({k:latest(k) for k in states}))
    def ready():
        guard = latest('guard')
        return latest('alignment').get('valid') and latest('risk').get('ready') and guard.get('stopped') and guard.get('unique_owner') and not guard.get('allowed') and not guard.get('latched')
    def hold(seconds):
        deadline = time.monotonic()+seconds
        while time.monotonic() < deadline:
            spin()
            if not ready() or any(time.monotonic()-arrival.get(k, 0.) > 2. for k in ('alignment', 'risk', 'guard')):
                raise RuntimeError('alignment/risk/guard lost while stationary')
    try:
        # Avoid sending motion into a pre-existing domain or simulator session.
        deadline = time.monotonic()+2.
        while time.monotonic() < deadline: rclpy.spin_once(node, timeout_sec=.05)
        if any(name != node.get_name() for name, _ in node.get_node_names_and_namespaces()):
            raise RuntimeError('isolated domain already contains nodes')
        for name, command in commands:
            log = (output/(name+'.log')).open('w'); logs.append(log)
            children.append(subprocess.Popen(command, env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True))
        wait(ready, 180.); print('READY; stationary hold 10s', flush=True); hold(10.)
        for target in ('west_storage', 'east_workspace'):
            tid = 'motion-check-'+uuid.uuid4().hex[:10]
            print('EXECUTE '+target, flush=True)
            task.publish(String(data=json.dumps(dict(task_id=tid, map_id='custom_room_v1', instruction='去'+target, execute=True))))
            wait(lambda:any(v.get('task_id') == tid and v.get('state') in ('SUCCEEDED', 'FAILED', 'REJECTED', 'BLOCKED') for v in states['navigation']), 210.)
            terminal = next(v for v in reversed(states['navigation']) if v.get('task_id') == tid and v.get('state') in ('SUCCEEDED', 'FAILED', 'REJECTED', 'BLOCKED'))
            steps.append(dict(terminal, target=target)); print('RESULT '+target+' '+terminal['state'], flush=True)
            if terminal['state'] != 'SUCCEEDED': raise RuntimeError(terminal.get('reason', 'navigation failed'))
            wait(ready, 5.); hold(5.)
        hold(20.)
        residuals = [v['position_residual_m'] for v in states['alignment'] if v.get('valid') and 'position_residual_m' in v]
        result.update(state='PASSED', max_position_residual_m=max(residuals, default=None), successful_steps=len(steps))
    except Exception as exc:
        result.update(state='FAILED', reason=str(exc))
    finally:
        # End this isolated simulator with a stopped, latched guard.
        deadline = time.monotonic()+4.
        stop_future = None
        while children and time.monotonic() < deadline:
            if stop_future is None and estop.service_is_ready():
                stop_future = estop.call_async(Trigger.Request())
            rclpy.spin_once(node, timeout_sec=.05)
            if latest('guard').get('latched') and latest('guard').get('stopped'): break
        if result.get('state') == 'PASSED' and not (latest('guard').get('latched') and latest('guard').get('stopped')):
            result.update(state='FAILED', reason='final stopped/latched acknowledgement missing')
        result.update(steps=steps, final_alignment=latest('alignment'), final_guard=latest('guard'),
                      final_risk=latest('risk'), cloud_provider_used=False, domain=76,
                      localization_parameters=yaml.safe_load(Path(args.param_file).read_text()).get('/localizer/localizer_node', {}))
        (output/'result.json').write_text(json.dumps(result, ensure_ascii=False, indent=2)+'\n')
        (output/'events.json').write_text(json.dumps(states, ensure_ascii=False, indent=2)+'\n')
        for p in reversed(children):
            if p.poll() is None: os.killpg(p.pid, signal.SIGINT)
        for p in children:
            try: p.wait(timeout=10.)
            except subprocess.TimeoutExpired: os.killpg(p.pid, signal.SIGKILL); p.wait()
        for log in logs: log.close()
        node.destroy_node(); rclpy.shutdown()
    print('VALIDATION '+json.dumps(result, ensure_ascii=False), flush=True)
    if result['state'] != 'PASSED': raise SystemExit(1)


if __name__ == '__main__': main()
