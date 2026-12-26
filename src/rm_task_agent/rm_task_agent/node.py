"""DeepSeek proposes; local validation and explicit confirmation authorize execution."""
import json
import math
import os
import time
import uuid
from concurrent.futures import ThreadPoolExecutor

import rclpy
from rclpy._rclpy_pybind11 import RCLError
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.clock import Clock, ClockType
from rclpy.time import Time
from rclpy.qos import QoSProfile, DurabilityPolicy
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener
from rm_semantic_navigation.grounding import interior_margin, region_signature
from .backend import DeepSeekBackend
from .planning import catalog, prompt_payload, validate_plan, refresh_check
from .journal import Journal


class TaskAgent(Node):
    def __init__(self, backend=None):
        super().__init__('task_agent')
        self.map_id = self.declare_parameter('map_id', 'custom_room_v1').value
        self.execution_backend=self.declare_parameter('execution_backend','semantic').value
        if self.execution_backend not in ('semantic','factory_patrol'):raise ValueError('unsupported task execution backend')
        self.factory_region_timeout=float(self.declare_parameter('factory_region_timeout_s',3600.).value)
        if not math.isfinite(self.factory_region_timeout) or not 60.<=self.factory_region_timeout<=86400.:
            raise ValueError('factory_region_timeout_s must be 60..86400')
        self.backend = backend or DeepSeekBackend(self.declare_parameter('model', 'deepseek-flash').value,
            factory_patrol=self.execution_backend=='factory_patrol')
        path = self.declare_parameter('task_db_path', os.path.expanduser('~/.ros/rm_task_agent/tasks.sqlite3')).value
        self.journal = Journal(path)
        self.restart_lock = self.journal.recover()
        self.worker = ThreadPoolExecutor(max_workers=1)
        self.future, self.future_id, self.job, self.pending_query = None, None, None, None
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status = self.create_publisher(String, '/task_agent/status', qos)
        self.answer = self.create_publisher(String, '/task_agent/history/answer', 10)
        self.query_pub = self.create_publisher(String, '/semantic_memory/query', 10)
        factory=self.execution_backend=='factory_patrol'
        self.task_pub = self.create_publisher(String, '/factory_patrol/request' if factory else '/semantic_navigation/task', 10)
        self.cancel_pub = self.create_publisher(String, '/factory_patrol/cancel' if factory else '/semantic_navigation/cancel', 10)
        self.create_subscription(String, '/task_agent/request', self.request, 10)
        self.create_subscription(String, '/task_agent/confirm', self.confirm, 10)
        self.create_subscription(String, '/task_agent/cancel', self.cancel, 10)
        self.create_subscription(String, '/task_agent/replan', self.replan, 10)
        self.create_subscription(String, '/task_agent/history/query', self.history, 10)
        self.create_subscription(String, '/task_agent/acknowledge_stop', self.acknowledge_stop, 10)
        self.create_subscription(String, '/semantic_memory/result', self.evidence, 10)
        self.create_subscription(String, '/factory_patrol/status' if factory else '/semantic_navigation/status',
                                 self.factory_status if factory else self.navigation_status, qos)
        self.last_ros = self.now()
        self.create_timer(.1, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.publish('BLOCKED' if self.restart_lock else 'IDLE',
                     'previous execution interrupted; verify Nav2 stopped before acknowledge_stop' if self.restart_lock else 'plan requires confirmation')

    def now(self):
        return self.get_clock().now().nanoseconds/1e9

    def decode(self, msg, keys):
        if len(msg.data) > 65536:
            raise ValueError('request too large')
        data = json.loads(msg.data)
        if not isinstance(data, dict) or set(data)-set(keys):
            raise ValueError('unsupported request fields')
        return data

    def publish(self, state, reason='', **extra):
        self.status.publish(String(data=json.dumps(dict(state=state, reason=reason,
            stamp=self.now(), **extra), ensure_ascii=False, allow_nan=False)))

    def transition(self, state, reason='', **extra):
        job = self.job
        job.update(state=state, reason=reason)
        event = dict(state=state, reason=reason, stamp=self.now(), **extra)
        self.journal.save(job, event)
        self.publish(state, reason, request_id=job['id'], plan_id=job.get('plan_id'),
            plan=job.get('plan'), completed=job['completed'], step_index=job['step_index'],
            child_task_id=job.get('child'), **extra)

    def finish(self, state, reason):
        self.pending_query = None
        self.transition(state, reason, replan_available=self.execution_backend!='factory_patrol' and state == 'FAILED' and self.job['recovery_count'] < 1
                        and bool(self.job.get('plan', {}).get('steps')))
        self.job = None

    def reject(self, exc, rid=''):
        self.publish('REJECTED', str(exc), request_id=rid)

    def submit(self, data, parent=None):
        if self.restart_lock:
            raise ValueError('restart stop acknowledgement required')
        if self.job or self.future is not None and not self.future.done():
            raise ValueError('agent busy; current plan/HTTP call must finish first')
        for key in ('request_id', 'map_id', 'instruction'):
            if not isinstance(data.get(key), str) or not 0 < len(data[key]) <= (1000 if key == 'instruction' else 128):
                raise ValueError('invalid '+key)
        if data['map_id'] != self.map_id:
            raise ValueError('map_id mismatch')
        if self.journal.get(data['request_id']):
            raise ValueError('request_id already exists; persistent replay rejected')
        self.job = dict(id=data['request_id'], instruction=data['instruction'], map_id=self.map_id,
            state='RETRIEVING', reason='', completed=parent['completed'][:] if parent else [],
            recovery_count=parent['recovery_count']+1 if parent else 0, parent_id=parent['id'] if parent else None,
            history_context={'prior_task': parent['id'], 'completed': parent['completed'],
                             'failure_reason': parent['reason'],
                             'remaining_steps': parent.get('plan', {}).get('steps', [])[parent['step_index']:]} if parent else {},
            start=parent.get('start') if parent else None, step_index=0, child=None,
            stop_state=None, deadline=time.monotonic()+5.)
        self.transition('RETRIEVING')
        self.query('initial')

    def request(self, msg):
        data = {}
        try:
            data = self.decode(msg, ('request_id', 'map_id', 'instruction'))
            self.submit(data)
        except Exception as exc:
            self.reject(exc, data.get('request_id', ''))

    def replan(self, msg):
        data = {}
        try:
            if self.execution_backend=='factory_patrol':raise ValueError('厂房事件已由巡检代理重排；请检查区域后提交新的巡检任务')
            data = self.decode(msg, ('request_id', 'failed_request_id'))
            parent = self.journal.get(data['failed_request_id'])
            if (not parent or parent['state'] != 'FAILED' or parent['recovery_count'] >= 1
                    or parent.get('replan_request_id') or not parent.get('plan', {}).get('steps')):
                raise ValueError('only one replan of a confirmed failed task is allowed')
            self.submit(dict(request_id=data['request_id'], map_id=parent['map_id'], instruction=parent['instruction']), parent)
            parent['replan_request_id'] = data['request_id']
            self.journal.save(parent, dict(state='REPLAN_REQUESTED', request_id=data['request_id'], stamp=self.now()))
        except Exception as exc:
            self.reject(exc, data.get('request_id', ''))

    def query(self, purpose):
        qid = 'agent:'+uuid.uuid4().hex
        self.pending_query = (qid, purpose, time.monotonic()+3.)
        self.query_pub.publish(String(data=json.dumps(dict(request_id=qid, map_id=self.map_id,
            kind='region' if self.execution_backend=='factory_patrol' else 'all', limit=50))))

    def capture_start(self, rows, session):
        try:
            clock_now = self.get_clock().now()
            now = clock_now.nanoseconds/1e9
            tf = self.tf.lookup_transform('map', 'base_link', Time())
            stamp = tf.header.stamp.sec+tf.header.stamp.nanosec/1e9
            if stamp > now:
                if stamp-now > .1:
                    return None
                # /clock and /tf callbacks can arrive in either order. Query
                # the transform at the current clock time rather than using
                # a future sample or widening the freshness safety bound.
                tf = self.tf.lookup_transform('map', 'base_link', clock_now)
                stamp = tf.header.stamp.sec+tf.header.stamp.nanosec/1e9
            if not 0 <= now-stamp <= 1.:
                return None
            p, q = tf.transform.translation, tf.transform.rotation
            regions = [rid for rid, row in rows.items() if row['kind'] == 'region' and interior_margin(p.x,p.y,row['fact']['polygon']) >= .7]
            if len(regions) != 1:
                return None
            return dict(region_id=regions[0], session_id=session, stamp=stamp,
                        x=p.x, y=p.y, yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z)))
        except Exception:
            return None

    def evidence(self, msg):
        if not self.job or not self.pending_query or self.job['stop_state']:
            return
        try:
            response = json.loads(msg.data)
            if response.get('request_id') != self.pending_query[0]:
                return
            purpose = self.pending_query[1]
            self.pending_query = None
            rows = catalog(response, self.map_id, self.now())
            job = self.job
            if purpose == 'initial':
                job.update(rows=rows, session=response['session_id'])
                if job['parent_id'] is None:
                    job['start'] = self.capture_start(rows, job['session'])
                elif job['start'] and job['start']['session_id'] != job['session']:
                    job['start'] = None  # Never replay a saved coordinate into a new simulation session.
                payload = prompt_payload(job['instruction'], rows, job['start'], job['history_context'])
                self.future = self.worker.submit(self.backend.plan, payload)
                self.future_id = job['id']
                job['deadline'] = time.monotonic()+35.
                self.transition('MODELING')
                return
            if response['session_id'] != job['session']:
                raise ValueError('semantic session changed; plan invalidated')
            refresh_check(job['rows'], rows, job['plan']['steps'][job['step_index']:])
            job['fresh_rows'] = rows
            if purpose == 'proposal':
                job['plan_id'] = uuid.uuid4().hex
                job['deadline'] = time.monotonic()+60.
                self.transition('AWAITING_CONFIRMATION', 'inspect ordered steps; approve this exact plan_id within 60 seconds')
            elif purpose == 'execute':
                self.dispatch()
        except Exception as exc:
            self.stop('FAILED', str(exc))

    def confirm(self, msg):
        try:
            data = self.decode(msg, ('request_id', 'plan_id', 'approve'))
            job = self.job
            if not job or job['state'] != 'AWAITING_CONFIRMATION' or data.get('request_id') != job['id'] or data.get('plan_id') != job['plan_id']:
                raise ValueError('confirmation does not match the active proposed plan')
            if data.get('approve') is not True or time.monotonic() > job['deadline']:
                raise ValueError('explicit approve=true and unexpired plan required')
            job['deadline'] = time.monotonic()+5.
            self.transition('REVALIDATING', 'refreshing evidence after confirmation')
            self.query('execute')
        except Exception as exc:
            self.reject(exc)

    def dispatch(self):
        job = self.job
        if self.execution_backend=='factory_patrol':
            if not self.task_pub.get_subscription_count():raise ValueError('factory patrol executor not connected')
            steps=job['plan']['steps']
            if any(s['action']!='go_region' for s in steps):raise ValueError('factory event patrol supports region inspection plans only')
            child='factory-agent-'+uuid.uuid4().hex
            task=dict(task_id=child,map_id=self.map_id,region_ids=[s['region_id'] for s in steps],
                      confirmed_plan_id=job['plan_id'],expected_map_version=job['fresh_rows'][steps[0]['region_id']].get('map_version'),
                      expected_mts_source_session=job['fresh_rows'][steps[0]['region_id']].get('source_session'))
            job.update(child=child,child_ack=False,child_deadline=time.monotonic()+5.,
                       deadline=time.monotonic()+5.,factory_deadline=time.monotonic()+len(steps)*self.factory_region_timeout)
            self.transition('EXECUTING','confirmed region plan handed to MTS factory patrol; fire events may reorder remaining regions',dispatch=task)
            self.task_pub.publish(String(data=json.dumps(task)));return
        if not self.task_pub.get_subscription_count():
            raise ValueError('semantic navigation executor not connected')
        step = job['plan']['steps'][job['step_index']]
        row = job['fresh_rows'][step['region_id']]
        child = 'agent-'+uuid.uuid4().hex
        task = dict(task_id=child, map_id=self.map_id, instruction='去'+step['region_id'], execute=True,
                    expected_session_id=job['session'], expected_region_signature=region_signature(row), target_kind=row['kind'])
        if step['action'] == 'return_start':
            task['fixed_goal'] = {k: job['start'][k] for k in ('x','y','yaw')}
        job.update(child=child, child_ack=False, child_deadline=time.monotonic()+5., deadline=time.monotonic()+200.,
                   dispatch_evidence_id=row['evidence_id'])
        # Durable intent is written before publication. Never blindly resend on missing ACK.
        self.transition('EXECUTING', dispatch=task, cited_evidence_id=step['evidence_id'],
                        current_evidence_id=row['evidence_id'])
        self.task_pub.publish(String(data=json.dumps(task)))

    def factory_status(self,msg):
        job=self.job
        if not job or not job.get('child'):return
        try:
            result=json.loads(msg.data)
            if result.get('task_id')!=job['child']:return
            job['child_ack']=True
            done=set(result.get('completed',[]))
            previous={c['step']['region_id'] for c in job['completed']}
            step_by_id={s['region_id']:s for s in job['plan']['steps']}
            if not done<=set(step_by_id):raise ValueError('巡检执行器返回了未授权的完成区域')
            wall=time.monotonic()
            if not job['stop_state']:
                job['deadline']=wall+5.
                if result['state']=='PAUSED':job.setdefault('factory_pause_started',wall)
                elif 'factory_pause_started' in job:
                    job['factory_deadline']+=wall-job.pop('factory_pause_started')
            for rid in result.get('completed',[]):
                step=step_by_id[rid]
                if rid not in previous:
                    job['completed'].append(dict(step=step,child_task_id=job['child'],result='SUCCEEDED',
                        stamp=self.now(),evidence_id=step['evidence_id']))
            job['step_index']=len(job['completed'])
            if result['state']=='BLOCKED':
                self.transition('BLOCKED','factory gateway stop not confirmed',patrol=result);return
            if result['state'] in ('SUCCEEDED','PARTIAL','FAILED','CANCELED','REJECTED'):
                job['child']=None
                self.journal.save(job,dict(state='FACTORY_RESULT',patrol=result,stamp=self.now()))
                if job['stop_state']:self.finish(job['stop_state'],job['stop_reason'])
                elif result['state']=='SUCCEEDED' and done=={s['region_id'] for s in job['plan']['steps']}:
                    self.finish('SUCCEEDED','factory patrol completed, incident reports recorded')
                elif result['state']=='PARTIAL':self.finish('PARTIAL',result.get('reason','factory patrol coverage incomplete'))
                else:self.finish('FAILED',result.get('reason','factory patrol incomplete'))
            elif job['stop_state'] and not job.get('cancel_after_ack'):
                job['cancel_after_ack']=True;self.cancel_pub.publish(String(data=json.dumps(dict(task_id=job['child']))))
            else:self.publish('EXECUTING',result.get('reason',''),request_id=job['id'],plan_id=job['plan_id'],
                plan=job['plan'],completed=job['completed'],step_index=job['step_index'],patrol=result)
        except (ValueError,TypeError,KeyError) as exc:self.stop('FAILED',str(exc))

    def navigation_status(self, msg):
        job = self.job
        if not job or not job.get('child'):
            return
        try:
            result = json.loads(msg.data)
            if result.get('task_id') != job['child']:
                return
            job['child_ack'] = True
            state = result['state']
            if state == 'BLOCKED':
                self.transition('BLOCKED', 'executor cannot confirm stop; task remains locked', navigation=result)
                return
            if state not in ('SUCCEEDED', 'FAILED', 'CANCELED', 'REJECTED'):
                if job['stop_state'] and not job.get('cancel_after_ack'):
                    job['cancel_after_ack'] = True
                    self.cancel_pub.publish(String(data=json.dumps({'task_id': job['child']})))
                return
            child = job['child']
            job['child'] = None
            if state == 'SUCCEEDED':
                step = job['plan']['steps'][job['step_index']]
                job['completed'].append(dict(step=step, child_task_id=child, result='SUCCEEDED',
                    evidence_id=result.get('evidence_id'), dispatch_evidence_id=job['dispatch_evidence_id'],
                    stamp=self.now(), goal=result.get('goal')))
                job['step_index'] += 1
            self.journal.save(job, dict(state='STEP_RESULT', navigation=result, stamp=self.now()))
            if job['stop_state']:
                self.finish(job['stop_state'], job['stop_reason']+'; executor terminal='+state)
            elif state != 'SUCCEEDED':
                self.finish('FAILED', 'step failed: '+result.get('reason', state))
            elif job['step_index'] == len(job['plan']['steps']):
                self.finish('SUCCEEDED', 'all steps completed with executor arrival confirmation')
            else:
                job['deadline'] = time.monotonic()+5.
                self.transition('REVALIDATING', 'refreshing evidence for next step')
                self.query('execute')
        except Exception as exc:
            self.stop('FAILED', str(exc))

    def stop(self, state, reason):
        job = self.job
        if not job:
            return
        self.pending_query = None
        if not job.get('child'):
            self.finish(state, reason)
            return
        job.update(stop_state=state, stop_reason=reason, deadline=time.monotonic()+10.)
        self.transition('CANCELING', reason)
        self.cancel_pub.publish(String(data=json.dumps({'task_id': job['child']})))

    def cancel(self, msg):
        try:
            data = self.decode(msg, ('request_id',))
            if not self.job or data.get('request_id') != self.job['id']:
                raise ValueError('cancel must name the active request_id')
            self.stop('CANCELED', 'user canceled task plan')
        except Exception as exc:
            self.reject(exc)

    def acknowledge_stop(self, msg):
        try:
            data = self.decode(msg, ('operator_confirmed_nav2_stopped',))
            if not self.restart_lock or data.get('operator_confirmed_nav2_stopped') is not True:
                raise ValueError('only acknowledge after manually verifying old Nav2 goals are stopped')
            self.journal.acknowledge_stop()
            self.restart_lock = False
            self.publish('IDLE', 'operator acknowledged restart stop; old tasks will not replay')
        except Exception as exc:
            self.reject(exc)

    def history(self, msg):
        data = {}
        try:
            data = self.decode(msg, ('query_id', 'task_id'))
            job = self.journal.get(data['task_id'])
            if not job:
                raise ValueError('unknown task_id')
            events = self.journal.events(job['id'])
            result = dict(ok=True, query_id=data.get('query_id',''), task_id=job['id'], state=job['state'],
                backend='task_journal_lookup', completed=job['completed'], plan=job.get('plan'),
                answer=f"任务状态：{job['state']}；当前计划已完成 {job['step_index']} 步。{job['reason']}",
                citations=[{'event_id':e['event_id']} for e in events], events=events)
        except Exception as exc:
            result = dict(ok=False, query_id=data.get('query_id',''), reason=str(exc))
        self.answer.publish(String(data=json.dumps(result, ensure_ascii=False, allow_nan=False)))

    def tick(self):
        now = self.now()
        rollback = now < self.last_ros-.01
        self.last_ros = now
        job = self.job
        if not job:
            if self.future and self.future.done():
                self.future = None
            return
        if rollback:
            self.stop('FAILED', 'simulation clock moved backwards')
            return
        if job['state'] == 'BLOCKED':
            return
        wall = time.monotonic()
        try:
            if job['state'] == 'CANCELING':
                if wall > job['deadline']:
                    self.transition('BLOCKED', 'executor stop not confirmed; no next task permitted')
                return
            if self.pending_query and wall > self.pending_query[2]:
                raise ValueError('semantic query timed out')
            if job.get('child') and self.execution_backend=='factory_patrol' and not job.get('factory_pause_started') and wall>job.get('factory_deadline',float('inf')):
                raise ValueError('factory coverage execution time budget exceeded')
            if wall > job['deadline']:
                raise ValueError('phase timeout or confirmation expired')
            if job.get('child') and not job['child_ack'] and wall > job['child_deadline']:
                self.stop('FAILED', 'executor acknowledgement missing; cancel requested, do not resend')
                return
            if job['state'] == 'MODELING' and self.future and self.future.done() and self.future_id == job['id']:
                raw = self.future.result()
                self.future = None
                plan = validate_plan(raw, job['rows'], job['start'])
                if self.execution_backend=='factory_patrol' and plan['status']=='plan' and any(s['action']!='go_region' for s in plan['steps']):
                    raise ValueError('当前厂房代理仅支持区域巡检；物体接近和返回起点需单独任务')
                if job['parent_id'] and plan['status'] == 'plan':
                    remaining = job['history_context']['remaining_steps']
                    if [(s['action'],s['region_id']) for s in plan['steps']] != [(s['action'],s['region_id']) for s in remaining]:
                        raise ValueError('replan must preserve unfinished action order; cannot repeat completed work or silently skip steps')
                job['plan'] = plan
                if plan['status'] == 'clarify':
                    self.finish('CLARIFY', plan['message'])
                else:
                    job['deadline'] = time.monotonic()+5.
                    self.transition('REVALIDATING', 'refreshing evidence after model response')
                    self.query('proposal')
        except Exception as exc:
            self.stop('FAILED', str(exc))


def main(args=None):
    rclpy.init(args=args)
    node = TaskAgent()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RCLError:
        if rclpy.ok():
            raise
    finally:
        # Crash/restart cannot imply successful stop. Journal prevents automatic replay.
        node.worker.shutdown(wait=False, cancel_futures=True)
        node.journal.db.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
