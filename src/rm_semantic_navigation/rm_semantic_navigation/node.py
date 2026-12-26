"""Single-task asynchronous coordinator; Nav2 remains the only motion owner."""
import json
import math
import time
import uuid
import gzip
from pathlib import Path as FilePath
from collections import deque

import rclpy
from rclpy._rclpy_pybind11 import RCLError
from rclpy.executors import ExternalShutdownException
from rclpy.action import ActionClient
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from rclpy.time import Time
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Path
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from std_msgs.msg import String, Bool
from tf2_ros import Buffer, TransformListener

from .grounding import Grid, candidates, finite, interior_margin, parse_task, select_evidence, region_signature, alignment_margin, object_candidates, goal_is_safe, path_score


def stamp_seconds(stamp):
    return stamp.sec + stamp.nanosec / 1e9


def yaw(q):
    return math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z))


class SemanticNavigation(Node):
    def __init__(self):
        super().__init__('semantic_navigation')
        self.map_id = self.declare_parameter('map_id', 'custom_room_v1').value
        self.require_guard = self.declare_parameter('require_motion_guard', True).value
        self.require_risk = self.declare_parameter('require_risk_layer', True).value
        self.require_quality = self.declare_parameter('require_alignment_quality', True).value
        self.require_mts = self.declare_parameter('require_mts_map', False).value
        self.mts_status, self.mts_wall = {}, 0.
        self.guard, self.risk_status = {}, {}
        self.guard_sequence = 0
        self.guard_wall = self.risk_wall = 0.
        self.task_timeout = finite(self.declare_parameter('task_timeout_s', 180.0).value)
        self.diagnostics_dir = self.declare_parameter('path_diagnostics_dir', '').value
        self.diagnostics_count = 0
        if self.task_timeout <= 0:
            raise ValueError('task_timeout_s must be positive')
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status_pub = self.create_publisher(String, '/semantic_navigation/status', qos)
        self.path_pub = self.create_publisher(Path, '/semantic_navigation/preview_path', qos)
        self.query_pub = self.create_publisher(String, '/semantic_memory/query', 10)
        self.mts_query_pub = self.create_publisher(String, '/mts_map/query', 10)
        self.lease_pub = self.create_publisher(Bool, '/semantic_navigation/motion_lease', 10)
        self.create_subscription(String, '/motion_guard/status', self.on_guard, qos)
        self.create_subscription(String, '/semantic_risk/status', self.on_risk, qos)
        self.create_subscription(String, '/mts_map/status', self.on_mts_status, qos)
        self.create_subscription(String, '/mts_map/result', self.on_mts_result, 10)
        self.create_subscription(String, '/semantic_navigation/task', self.on_task, 10)
        self.create_subscription(String, '/semantic_navigation/cancel', self.on_cancel, 10)
        self.create_subscription(String, '/semantic_memory/result', self.on_evidence, 10)
        self.create_subscription(OccupancyGrid, '/global_costmap/costmap', self.on_grid, qos)
        self.tf = Buffer()
        # A separate listener node keeps TF fresh during bounded, CPU-heavy
        # footprint/candidate checks. Task callbacks still execute serially.
        self.listener = TransformListener(self.tf, None, spin_thread=True)
        self.planner = ActionClient(self, ComputePathToPose, '/compute_path_to_pose')
        self.navigator = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self.task = None
        self.seen = deque(maxlen=1024)
        self.grid = None
        self.grid_stamp = self.grid_wall = 0.
        self.last_ros = self.now()
        self.create_timer(0.1, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.publish(None, 'IDLE', 'ready; execute defaults to false')

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def on_guard(self, msg):
        try:
            status = json.loads(msg.data)
            self.guard, self.guard_wall = status, time.monotonic()
            self.guard_sequence += 1
            if self.task and self.task['execute'] and (status.get('latched') or status.get('manual_mode')):
                self.stop(self.task, 'FAILED', 'motion guard stopped autonomous execution')
        except (ValueError, TypeError):
            pass

    def on_risk(self, msg):
        try:
            self.risk_status = json.loads(msg.data)
            self.risk_wall = time.monotonic()
        except (ValueError, TypeError):
            self.risk_status = {}

    def publish(self, task, state, reason='', **extra):
        payload = {'task_id': task['id'] if task else '', 'state': state,
                   'reason': reason, 'map_id': self.map_id, 'stamp': self.now(), **extra}
        if task:
            payload.update(execute=task['execute'], target=task['target'])
            if 'evidence' in task:
                payload.update(evidence_id=task['evidence']['evidence_id'], session_id=task['session'])
                if 'map_version' in task['evidence']:
                    payload['map_version'] = task['evidence']['map_version']
            if task.get('topology_route'):
                payload['topology_route'] = task['topology_route']
            if task.get('path_quality'):
                payload['path_quality'] = task['path_quality']
            if task.get('rejections'):
                payload['candidate_rejections'] = task['rejections']
            if 'goal' in task:
                payload['goal'] = {'frame_id': 'map', 'x': task['goal'][0], 'y': task['goal'][1]}
        self.status_pub.publish(String(data=json.dumps(payload, ensure_ascii=False, allow_nan=False)))

    def transition(self, task, state, reason='', **extra):
        task['state'] = state
        self.publish(task, state, reason, **extra)

    def finish(self, task, state, reason=''):
        if self.task is task:
            self.lease_pub.publish(Bool(data=False))
            if task['execute'] and task['kind'] == 'navigate' and self.require_guard:
                if not task.get('completion'):
                    task['completion'] = (state, reason)
                    task['stop_guard_sequence'] = self.guard_sequence
                    task['stop_wall'] = time.monotonic()
                    self.transition(task, 'STOPPING', 'waiting for Gazebo motion guard stopped acknowledgement')
                    return
                if not (self.guard_sequence > task['stop_guard_sequence'] and
                        time.monotonic()-self.guard_wall < .5 and self.guard.get('stopped')):
                    return
            self.transition(task, state, reason)
            self.task = None

    def read_json(self, msg):
        if len(msg.data) > 65536:
            raise ValueError('message too large')
        data = json.loads(msg.data)
        if not isinstance(data, dict):
            raise ValueError('JSON object required')
        return data

    def on_task(self, msg):
        data = {}
        try:
            data = self.read_json(msg)
            target = parse_task(data)
            if data['map_id'] != self.map_id:
                raise ValueError('task map_id differs from configured map_id')
            if self.task:
                raise ValueError('busy; cancel the active task and wait for a terminal status first')
            if data['task_id'] in self.seen:
                raise ValueError('duplicate task_id')
            self.seen.append(data['task_id'])
            task = dict(id=data['task_id'], target=target, execute=data.get('execute', False),
                        started=time.monotonic(), state='QUERYING', pending=False,
                        handle=None, query=None, mts_query=None, stop=None, last_feedback=0., kind=None,
                        fixed_goal=data.get('fixed_goal'), target_kind=data.get('target_kind', 'region'), best=None, rejections=[], expected_session=data.get('expected_session_id'),
                        expected_signature=data.get('expected_region_signature'))
            self.task = task
            self.path_pub.publish(Path())  # Clear the previous task's preview.
            self.transition(task, 'QUERYING')
            self.query(task, 'initial')
        except (ValueError, TypeError, KeyError) as exc:
            self.publish(None, 'REJECTED', str(exc), task_id=data.get('task_id', ''))

    def on_cancel(self, msg):
        try:
            data = self.read_json(msg)
            if set(data) != {'task_id'} or not self.task or data['task_id'] != self.task['id']:
                raise ValueError('cancel must name the active task_id')
            self.stop(self.task, 'CANCELED', 'user requested cancellation')
        except (ValueError, TypeError) as exc:
            self.publish(None, 'REJECTED', str(exc))

    def on_grid(self, msg):
        try:
            if msg.header.frame_id != 'map':
                raise ValueError('costmap frame must be map')
            q = msg.info.origin.orientation
            if abs(q.x) > 1e-5 or abs(q.y) > 1e-5 or abs(q.z*q.z+q.w*q.w-1) > 1e-3:
                raise ValueError('costmap origin must have a planar unit quaternion')
            p = msg.info.origin.position
            self.grid = Grid(msg.info.width, msg.info.height, msg.info.resolution,
                             (p.x, p.y), yaw(q), msg.data, inflated=True)
            self.grid_stamp, self.grid_wall = stamp_seconds(msg.header.stamp), time.monotonic()
        except (ValueError, TypeError):
            self.grid = None

    def sensors(self):
        now = self.now()
        self.check_mts()
        if self.require_risk and (time.monotonic()-self.risk_wall > 1. or
            self.risk_status.get('map_id') != self.map_id or not -.5 <= now-self.risk_status.get('stamp', 0.) <= 1.):
            raise ValueError('semantic risk layer status missing or stale')
        if self.require_risk and not self.risk_status.get('ready'):
            raise ValueError('semantic risk layer not ready: '+str(self.risk_status.get('reason', 'unknown'))[:512])
        if self.require_guard and self.task and self.task['execute'] and (time.monotonic()-self.guard_wall > .5 or
            self.guard.get('latched') or self.guard.get('manual_mode') or not self.guard.get('unique_owner')):
            raise ValueError('motion guard unavailable or ownership invalid')
        if self.grid is None or not -0.5 <= now-self.grid_stamp <= 2.0 or time.monotonic()-self.grid_wall > 3.0:
            raise ValueError('global costmap missing or stale')
        tf = self.tf.lookup_transform('map', 'base_link', Time())
        tf_age = now-stamp_seconds(tf.header.stamp)
        if not -0.5 <= tf_age <= 1.0:
            raise ValueError(f'map -> base_link TF is stale (age={tf_age:.3f}s)')
        p, q = tf.transform.translation, tf.transform.rotation
        return finite(p.x), finite(p.y), finite(yaw(q))

    def query(self, task, purpose):
        request_id = 'task:' + uuid.uuid4().hex
        task['query'] = (request_id, purpose, time.monotonic()+3.)
        self.query_pub.publish(String(data=json.dumps(dict(request_id=request_id,
            map_id=self.map_id, text=task['target'], kind=task['target_kind'], limit=50))))

    def check_mts(self):
        evidence = self.task.get('evidence', {}) if self.task else {}
        if not self.require_mts and 'map_version' not in evidence:
            return
        if (time.monotonic()-self.mts_wall > 1.5 or not self.mts_status.get('ready') or
                self.mts_status.get('map_id') != self.map_id):
            raise ValueError('MTS map unavailable, stale or mismatched')
        if evidence and (evidence.get('map_version') != self.mts_status.get('map_version') or
                evidence.get('source_session') != self.mts_status.get('source_session')):
            raise ValueError('MTS geometry/topology/semantics/source version changed')

    def on_mts_status(self, msg):
        try:
            status = self.read_json(msg)
            self.mts_status, self.mts_wall = status, time.monotonic()
            if self.task and not self.task.get('stop'):
                self.check_mts()
        except (ValueError, TypeError) as exc:
            if self.task and (self.require_mts or 'map_version' in self.task.get('evidence', {})):
                self.stop(self.task, 'FAILED', str(exc))

    def query_mts(self, task, operation, purpose=None, **fields):
        self.check_mts()
        version = task['evidence'].get('map_version')
        if not version:
            raise ValueError('MTS execution requires versioned semantic evidence')
        request_id = 'mts-task:' + uuid.uuid4().hex
        task['mts_query'] = (request_id, operation, time.monotonic()+5., purpose)
        self.transition(task, 'CHECKING_TOPOLOGY' if operation == 'route' else 'CHECKING_MTS_PATH')
        self.mts_query_pub.publish(String(data=json.dumps(dict(request_id=request_id,
            operation=operation, expected_version=version, **fields), allow_nan=False)))

    def on_mts_result(self, msg):
        task = self.task
        if not task or task.get('stop') or not task.get('mts_query'):
            return
        try:
            # Routes contain cell-resolution geometry; the public task status
            # only retains their compact node/edge/version summary.
            if len(msg.data) > 2_000_000:
                raise ValueError('MTS response too large')
            result = json.loads(msg.data)
            if result.get('request_id') != task['mts_query'][0]:
                return
            operation = task['mts_query'][1]
            purpose = task['mts_query'][3]
            task['mts_query'] = None
            self.check_mts()
            if (result.get('map_version') != task['evidence']['map_version'] or
                    result.get('source_session') != task['evidence'].get('source_session')):
                raise ValueError('MTS preflight rejected: ' + str(result.get('error', 'version mismatch')))
            if purpose == 'candidate':
                candidate = task.pop('pending_candidate')
                if result.get('ok'):
                    self.consider_candidate(task, *candidate)
                else:
                    task['rejections'].append({'goal': task['goal'], 'reason': 'MTS candidate rejected: '+str(result.get('error'))})
                self.plan_next(task)
                return
            if not result.get('ok'):
                raise ValueError('MTS preflight rejected: '+str(result.get('error')))
            if operation == 'route':
                task['topology_route'] = {k: result[k] for k in ('node_ids', 'edge_ids', 'length_m', 'map_version')}
                self.plan_next(task)
            else:
                self.query(task, 'validate')
        except Exception as exc:
            self.stop(task, 'FAILED', str(exc))

    def on_evidence(self, msg):
        task = self.task
        if not task or task['stop'] or not task['query']:
            return
        try:
            data = self.read_json(msg)
            if data.get('request_id') != task['query'][0]:
                return
            purpose = task['query'][1]
            task['query'] = None
            evidence = select_evidence(data, task['target'], self.map_id, self.now(), task['target_kind'])
            alignment_margin(evidence['alignment'], require_quality=self.require_quality)
            if task['expected_session'] and data['session_id'] != task['expected_session']:
                raise ValueError('task evidence session changed before dispatch')
            if task['expected_signature'] and region_signature(evidence) != task['expected_signature']:
                raise ValueError('task region changed before dispatch')
            if 'evidence' in task:
                if data['session_id'] != task['session'] or region_signature(task['evidence']) != region_signature(evidence):
                    raise ValueError('target geometry/risk/alignment/session changed')
            task['evidence'], task['session'] = evidence, data['session_id']
            task['last_evidence_wall'] = time.monotonic()
            if purpose == 'initial':
                robot = self.sensors()
                if task['fixed_goal']:
                    fixed = task['fixed_goal']
                    point = (float(fixed['x']), float(fixed['y']))
                    self.check_goal(task, point)
                    task['candidates'] = [point]
                elif task['target_kind'] == 'entity':
                    task['candidates'] = object_candidates(evidence, self.grid, robot)
                else:
                    task['candidates'] = candidates(evidence['fact']['polygon'], self.grid, robot,
                        margin=.7+alignment_margin(evidence['alignment']))
                task['robot_start'] = robot[:2]
                if not task['candidates']:
                    raise ValueError('no collision-clear interior candidates in current costmap')
                task['yaw'] = float(task['fixed_goal']['yaw']) if task['fixed_goal'] else robot[2]
                if self.require_mts or 'map_version' in evidence:
                    self.query_mts(task, 'route', start=list(robot[:2]), target=evidence['fact']['id'])
                else:
                    self.plan_next(task)
            elif purpose == 'validate':
                self.sensors()
                self.check_goal(task, task['goal'])
                task['path_quality'] = path_score(task['selected_path'], self.grid)
                if task['execute']:
                    self.send_navigation(task)
                else:
                    self.finish(task, 'READY', 'preview only; no navigation goal sent')
        except Exception as exc:
            self.stop(task, 'FAILED', str(exc))

    def pose(self, task):
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x, pose.pose.position.y = task['goal']
        pose.pose.orientation.z = math.sin(task['yaw']/2)
        pose.pose.orientation.w = math.cos(task['yaw']/2)
        return pose

    def check_goal(self, task, point):
        x, y = map(finite, point)
        if not goal_is_safe(task['evidence'], self.grid, (x,y)):
            raise ValueError('goal is outside safe region interior or obstructed')

    def plan_next(self, task):
        self.sensors()
        if not task['candidates']:
            if task['best']:
                _, task['goal'], path, metrics = task['best']
                task['best'] = None
                task['selected_path'] = [(p.pose.position.x,p.pose.position.y) for p in path.poses]
                task['path_quality'] = metrics
                self.path_pub.publish(path)
                self.transition(task, 'VALIDATING', path_points=len(path.poses), path_quality=metrics)
                if self.require_mts or 'map_version' in task['evidence']:
                    self.query_mts(task, 'validate_path', path=task['selected_path'])
                else:
                    self.query(task, 'validate')
                return
            raise ValueError('no reachable candidate in bounded search (at most 12 points)')
        if not self.planner.server_is_ready():
            raise ValueError('Nav2 ComputePathToPose server is not ready')
        task['goal'] = task['candidates'].pop(0)
        goal = ComputePathToPose.Goal()
        goal.goal, goal.planner_id, goal.use_start = self.pose(task), 'GridBased', False
        self.transition(task, 'PLANNING')
        self.send_action(task, self.planner, goal, 'plan')

    def send_navigation(self, task):
        if not self.navigator.server_is_ready():
            raise ValueError('Nav2 NavigateToPose server is not ready')
        goal = NavigateToPose.Goal()
        goal.pose = self.pose(task)
        self.transition(task, 'NAVIGATING')
        self.send_action(task, self.navigator, goal, 'navigate')

    def consider_candidate(self, task, endpoint, path, metrics):
        score = metrics['score'] + .05*math.dist(endpoint, task['robot_start'])
        if task['best'] is None or score < task['best'][0]:
            task['best'] = (score, endpoint, path, metrics)

    def record_rejected_path(self, task, path, reason):
        if not self.diagnostics_dir or self.diagnostics_count >= 100:
            return
        self.diagnostics_count += 1
        grid = self.grid
        record = dict(task_id=task['id'], reason=reason, goal=task['goal'],
            path_stamp=stamp_seconds(path.header.stamp), grid_stamp=self.grid_stamp,
            points=[[p.pose.position.x,p.pose.position.y] for p in path.poses],
            grid=dict(width=grid.width,height=grid.height,resolution=grid.resolution,
                origin=[grid.ox,grid.oy,math.atan2(grid.s,grid.c)],data=list(grid.data)))
        try:
            folder=FilePath(self.diagnostics_dir);folder.mkdir(parents=True,exist_ok=True)
            with gzip.open(folder/(uuid.uuid4().hex+'.json.gz'),'wt') as output:
                json.dump(record,output)
        except OSError as exc:
            self.get_logger().warning('Could not save rejected-path diagnostics: '+str(exc))

    def send_action(self, task, client, goal, kind):
        task['pending'], task['kind'], task['action_deadline'] = True, kind, time.monotonic()+10.
        future = client.send_goal_async(goal, feedback_callback=lambda msg: self.feedback(task, msg))
        future.add_done_callback(lambda f: self.accepted(task, kind, f))

    def accepted(self, task, kind, future):
        if self.task is not task:
            return
        try:
            handle = future.result()
        except Exception as exc:
            # Unknown send/transport outcome: retain ownership, do not accept another task.
            task['pending'] = True
            self.stop(task, 'FAILED', 'action acknowledgement error: '+str(exc))
            return
        task['pending'] = False
        try:
            if not handle.accepted:
                if task['stop']:
                    self.finish(task, *task['stop'])
                elif kind == 'plan':
                    task['rejections'].append({'goal': task['goal'], 'reason': 'planner goal rejected'})
                    self.plan_next(task)
                else:
                    self.finish(task, 'FAILED', 'Nav2 rejected navigation goal')
                return
            task['handle'] = handle
            handle.get_result_async().add_done_callback(lambda f: self.result(task, kind, f))
            if task['stop']:
                self.cancel_handle(task)
        except Exception as exc:
            self.stop(task, 'FAILED', str(exc))

    def result(self, task, kind, future):
        if self.task is not task:
            return
        try:
            result = future.result()
            task['handle'] = None
            if task['stop']:
                state, reason = task['stop']
                if result.status == GoalStatus.STATUS_SUCCEEDED and state == 'CANCELED':
                    state, reason = 'FAILED', 'action finished before cancellation was confirmed'
                self.finish(task, state, reason)
                return
            if kind == 'plan':
                if result.status != GoalStatus.STATUS_SUCCEEDED or not result.result.path.poses:
                    task['rejections'].append({'goal': task['goal'], 'reason': 'Nav2 returned no successful path'})
                    self.plan_next(task)
                    return
                path = result.result.path
                if path.header.frame_id != 'map':
                    raise ValueError('planner returned a path outside map frame')
                end = path.poses[-1].pose.position
                self.sensors()
                try:
                    self.check_goal(task, (end.x, end.y))
                    if math.hypot(end.x-task['goal'][0], end.y-task['goal'][1]) > (0.1 if task['fixed_goal'] else 0.5):
                        raise ValueError('planner endpoint too far from requested candidate')
                except ValueError as exc:
                    self.record_rejected_path(task, path, str(exc))
                    task['rejections'].append({'goal': task['goal'], 'reason': str(exc)})
                    self.plan_next(task)
                    return
                try:
                    metrics = path_score([(p.pose.position.x,p.pose.position.y) for p in path.poses],self.grid)
                except ValueError as exc:
                    self.record_rejected_path(task, path, str(exc))
                    task['rejections'].append({'goal': task['goal'], 'reason': str(exc)})
                    self.plan_next(task)
                    return
                candidate = ((end.x,end.y),path,metrics)
                if self.require_mts or 'map_version' in task['evidence']:
                    task['pending_candidate'] = candidate
                    self.query_mts(task, 'validate_path', purpose='candidate',
                        path=[[p.pose.position.x,p.pose.position.y] for p in path.poses])
                else:
                    self.consider_candidate(task,*candidate)
                    self.plan_next(task)
            elif result.status == GoalStatus.STATUS_SUCCEEDED:
                robot = self.sensors()
                if self.now() >= task['evidence']['valid_until']:
                    raise ValueError('evidence expired at completion')
                if not goal_is_safe(task['evidence'],self.grid,robot[:2],arrival=True) or math.hypot(
                        robot[0]-task['goal'][0], robot[1]-task['goal'][1]) > 0.4:
                    raise ValueError('Nav2 succeeded but semantic arrival check failed')
                self.finish(task, 'SUCCEEDED', 'Nav2 success and fresh map-frame arrival confirmed')
            else:
                self.finish(task, 'FAILED', 'Nav2 terminal status '+str(result.status))
        except Exception as exc:
            self.stop(task, 'FAILED', str(exc))

    def feedback(self, task, msg):
        if self.task is task and task['state'] == 'NAVIGATING' and time.monotonic()-task['last_feedback'] >= 1.:
            task['last_feedback'] = time.monotonic()
            self.publish(task, 'NAVIGATING', distance_remaining=msg.feedback.distance_remaining,
                         recoveries=msg.feedback.number_of_recoveries)

    def stop(self, task, state, reason):
        if self.task is not task or task['stop']:
            return
        self.lease_pub.publish(Bool(data=False))
        if task.get('completion'):
            if state == 'CANCELED' and task['completion'][0] == 'SUCCEEDED':
                state, reason = 'FAILED', 'action finished before cancellation was confirmed; waiting for physical stop'
            task['completion'] = (state, reason)
            task['stop'] = (state, reason)
            return
        task['stop'], task['stop_wall'], task['query'], task['mts_query'] = (state, reason), time.monotonic(), None, None
        if not task['pending'] and task['handle'] is None:
            self.finish(task, state, reason)
            return
        self.transition(task, 'CANCELING', reason)
        if task['handle']:
            self.cancel_handle(task)

    def cancel_handle(self, task):
        try:
            task['handle'].cancel_goal_async().add_done_callback(lambda f: self.cancel_ack(task, f))
        except Exception as exc:
            self.transition(task, 'BLOCKED', 'cannot confirm cancellation: '+str(exc))

    def cancel_ack(self, task, future):
        if self.task is not task:
            return
        try:
            if not future.result().goals_canceling:
                self.transition(task, 'BLOCKED', 'cancel not accepted; awaiting terminal action result')
        except Exception as exc:
            self.transition(task, 'BLOCKED', 'cancel acknowledgement error: '+str(exc))

    def tick(self):
        now, wall, task = self.now(), time.monotonic(), self.task
        self.lease_pub.publish(Bool(data=bool(task and task['state'] == 'NAVIGATING' and not task['stop'])))
        rollback = now < self.last_ros-0.01
        self.last_ros = now
        if not task:
            return
        if rollback and task.get('completion'):
            self.stop(task, 'FAILED', 'simulation time moved backwards while waiting for stop')
        if task.get('completion'):
            if wall-self.guard_wall < .5 and self.guard.get('stopped'):
                self.finish(task,*task['completion'])
            elif wall-task['stop_wall'] > 3. and task['state'] != 'BLOCKED':
                self.transition(task, 'BLOCKED', 'motion guard stopped acknowledgement missing; ownership retained')
            return
        if task['stop']:
            if wall-task['stop_wall'] > 8. and task['state'] != 'BLOCKED':
                self.transition(task, 'BLOCKED', 'stop unconfirmed; task remains locked; inspect Nav2')
            return
        try:
            if rollback:
                raise ValueError('simulation time moved backwards')
            if wall-task['started'] > self.task_timeout:
                raise ValueError('task exceeded wall-clock timeout')
            if task['query'] and wall > task['query'][2]:
                raise ValueError('semantic query timed out')
            if task.get('mts_query') and wall > task['mts_query'][2]:
                raise ValueError('MTS route/path query timed out')
            if (task['pending'] or task['kind'] == 'plan' and task['handle']) and wall > task['action_deadline']:
                raise ValueError('action acknowledgement or planning timed out')
            if task['state'] == 'NAVIGATING':
                self.sensors()
                if now >= task['evidence']['valid_until'] or wall-task['last_evidence_wall'] > 3.:
                    raise ValueError('semantic evidence stream expired')
                if task['query'] is None and wall-task['last_evidence_wall'] > 0.5:
                    self.query(task, 'monitor')
        except Exception as exc:
            self.stop(task, 'FAILED', str(exc))


    def destroy_node(self):
        self.listener.executor.shutdown()
        self.listener.dedicated_listener_thread.join()
        self.listener.node.destroy_node()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = SemanticNavigation()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        # Graceful SIGINT: ask Nav2 to cancel only this node's goal, then wait boundedly.
        if rclpy.ok() and node.task:
            node.stop(node.task, 'CANCELED', 'node shutdown')
            deadline = time.monotonic()+3.
            while rclpy.ok() and node.task and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.1)
    except RCLError:
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
