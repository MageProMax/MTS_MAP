"""MTS-checked NavigateToPose gateway for the existing waypoint client.

Nav2 remains the planner/controller. Every checked client/goal_pose goes through MTS
route and path checks; dynamic updates and producer loss are checked in flight.
"""
import json
import math
import threading
import time
import uuid

import rclpy
from rclpy.action import ActionClient,ActionServer,GoalResponse,CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.clock import Clock,ClockType
from rclpy.executors import MultiThreadedExecutor,ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile,DurabilityPolicy
from rclpy.task import Future
from rclpy.time import Time
from nav2_msgs.action import NavigateToPose,ComputePathToPose
from nav_msgs.msg import Path,OccupancyGrid
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String,Bool,Float64
from tf2_ros import Buffer,TransformListener
from interface.srv import Relocalize,IsValid


class DynamicBlocked(ValueError):
    pass


class MTSNavigationGateway(Node):
    def __init__(self):
        super().__init__('mts_navigation_gateway')
        self.map_id=self.declare_parameter('map_id','map_fire_factory_v2').value
        self.timeout=float(self.declare_parameter('task_timeout_s',300.).value)
        self.require_guard=bool(self.declare_parameter('require_motion_guard',True).value)
        self.require_registration=bool(self.declare_parameter('require_registration_health',False).value)
        self.registration_timeout=float(self.declare_parameter('registration_timeout_s',5.).value)
        if not math.isfinite(self.registration_timeout) or self.registration_timeout<=0:
            raise ValueError('registration_timeout_s must be finite and positive')
        self.registration_accepted_wall=0.
        self.enable_recovery=bool(self.declare_parameter('enable_localization_recovery',False).value)
        self.registration={};self.registration_streak=0;self.registration_streak_since=0.
        self.lock=threading.RLock();self.generation=0;self.owner=None;self.lease_allowed=False
        self.latest={};self.received={};self.pending={};self.current_path=[];self.path_sequence=0;self.last_status=None
        self.costmap=None;self.costmap_wall=0.
        self.stop_unconfirmed=False
        self.inspection_seconds=float(self.declare_parameter('inspection_seconds',2.).value)
        self.group=ReentrantCallbackGroup()
        self.tf=Buffer();self.listener=TransformListener(self.tf,None,spin_thread=True)
        qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status=self.create_publisher(String,'/mts_navigation/status',qos)
        self.events=self.create_publisher(String,'/mts_navigation/events',100)
        self.lease=self.create_publisher(Bool,'/semantic_navigation/motion_lease',1)
        self.heading=self.create_publisher(Float64,'/navigation/perception_heading',1)
        self.mts_query=self.create_publisher(String,'/mts_map/query',10)
        for name,topic in [('mts','/mts_map/status'),('risk','/semantic_risk/status'),('guard','/motion_guard/status')]:
            self.create_subscription(String,topic,lambda m,key=name:self.receive_status(key,m),qos,callback_group=self.group)
        self.create_subscription(String,'/localizer/registration_status',self.registration_status,10,callback_group=self.group)
        self.create_subscription(String,'/mts_map/result',self.mts_result,10,callback_group=self.group)
        self.create_subscription(Path,'/plan',self.on_path,10,callback_group=self.group)
        self.create_subscription(OccupancyGrid,'/global_costmap/costmap',self.receive_costmap,qos,callback_group=self.group)
        self.backend=ActionClient(self,NavigateToPose,'/navigate_to_pose',callback_group=self.group)
        self.public_client=ActionClient(self,NavigateToPose,'/mts/navigate_to_pose',callback_group=self.group)
        self.create_subscription(PoseStamped,'/goal_pose',self.pose_goal,10,callback_group=self.group)
        self.planner=ActionClient(self,ComputePathToPose,'/compute_path_to_pose',callback_group=self.group)
        self.recovery_client=self.create_client(Relocalize,'/localizer/recover',callback_group=self.group)
        self.recovery_cancel=self.create_client(IsValid,'/localizer/cancel_recovery',callback_group=self.group)
        self.server=ActionServer(self,NavigateToPose,'/mts/navigate_to_pose',
            execute_callback=self.execute,goal_callback=self.goal_request,
            cancel_callback=lambda _:CancelResponse.ACCEPT,handle_accepted_callback=self.accept,
            callback_group=self.group)
        self.inspection_server=ActionServer(self,NavigateToPose,'/mts/inspect_pose',
            execute_callback=self.execute_inspection,goal_callback=self.inspection_goal_request,
            cancel_callback=lambda _:CancelResponse.ACCEPT,handle_accepted_callback=self.accept,
            callback_group=self.group)
        self.create_timer(.1,self.tick,clock=Clock(clock_type=ClockType.STEADY_TIME),callback_group=self.group)
        self.publish(None,'IDLE','MTS gateway ready; no goal submitted')

    def receive_status(self,key,msg):
        try:
            data=json.loads(msg.data)
            with self.lock:self.latest[key]=data;self.received[key]=time.monotonic()
            if key=='guard' and data.get('stopped'):
                with self.lock:self.stop_unconfirmed=False
        except (ValueError,TypeError):pass

    def registration_status(self,msg):
        try:
            data=json.loads(msg.data)
            with self.lock:
                self.registration=data
                if data.get('accepted') is True:
                    self.registration_accepted_wall=time.monotonic()
                    if self.registration_streak==0:self.registration_streak_since=time.monotonic()
                    self.registration_streak+=1
                else:self.registration_streak=0
        except (ValueError,TypeError,AttributeError):pass

    def receive_costmap(self,msg):
        if msg.header.frame_id=='map' and len(msg.data)==msg.info.width*msg.info.height:
            with self.lock:self.costmap=msg;self.costmap_wall=time.monotonic()

    def observation_clear(self,x,y):
        with self.lock:grid=self.costmap;received=self.costmap_wall
        if grid is None:return False
        if time.monotonic()-received>2.:return False
        q=grid.info.origin.orientation;angle=math.atan2(2*q.w*q.z,1-2*q.z*q.z)
        dx=x-grid.info.origin.position.x;dy=y-grid.info.origin.position.y
        col=math.floor((math.cos(angle)*dx+math.sin(angle)*dy)/grid.info.resolution)
        row=math.floor((-math.sin(angle)*dx+math.cos(angle)*dy)/grid.info.resolution)
        return 0<=row<grid.info.height and 0<=col<grid.info.width and 0<=grid.data[row*grid.info.width+col]<99

    def on_path(self,msg):
        if msg.header.frame_id=='map' and msg.poses:
            path=[(p.pose.position.x,p.pose.position.y) for p in msg.poses]
            with self.lock:
                if path!=self.current_path:self.path_sequence+=1
                self.current_path=path

    def mts_result(self,msg):
        try:
            data=json.loads(msg.data)
            with self.lock:future=self.pending.get(data.get('request_id'))
            if future and not future.done():future.set_result(data)
        except (ValueError,TypeError):pass

    def publish(self,task,state,reason='',**extra):
        data=dict(state=state,reason=reason,map_id=self.map_id,stamp=self.get_clock().now().nanoseconds*1e-9,**extra)
        if task:data.update(task_id=task['id'],goal=task['xy'],map_version=task.get('version'),
                            topology_route=task.get('route'),replans=task.get('replans',0))
        with self.lock:self.last_status=data
        self.status.publish(String(data=json.dumps(data,allow_nan=False)))
        self.events.publish(String(data=json.dumps(data,allow_nan=False)))

    def dependencies(self):
        now=time.monotonic()
        with self.lock:
            if self.stop_unconfirmed:return False,'previous physical stop not confirmed'
            mts=dict(self.latest.get('mts',{}));risk=dict(self.latest.get('risk',{}));guard=dict(self.latest.get('guard',{}))
            received=dict(self.received)
            registration_accepted_wall=self.registration_accepted_wall
        if now-received.get('mts',0)>2. or not mts.get('ready') or mts.get('map_id')!=self.map_id:
            return False,'MTS/perception not ready: '+mts.get('reason','waiting for MTS')
        if not mts.get('online_semantics_enabled'):return False,'MTS online perception is not enabled'
        if now-received.get('risk',0)>1.5 or not risk.get('ready') or risk.get('map_id')!=self.map_id:
            return False,'semantic risk grid not ready'
        if self.require_guard and (now-received.get('guard',0)>1. or not guard.get('unique_owner') or guard.get('latched') or guard.get('manual_mode')):
            return False,'motion guard not ready or ownership invalid'
        if self.require_registration and now-registration_accepted_wall>self.registration_timeout:
            return False,'localization registration unavailable; waiting for a successful update or relocalization'
        return True,''

    def tick(self):
        ready,_=self.dependencies()
        with self.lock:allow=self.lease_allowed and ready
        self.lease.publish(Bool(data=allow))
        with self.lock:status=dict(self.last_status) if self.last_status else None
        if status:
            status['stamp']=self.get_clock().now().nanoseconds*1e-9
            self.status.publish(String(data=json.dumps(status,allow_nan=False)))

    def goal_request(self,request):
        p=request.pose.pose.position;q=request.pose.pose.orientation
        if request.pose.header.frame_id!='map' or not all(math.isfinite(v) for v in (p.x,p.y,p.z,q.x,q.y,q.z,q.w)):
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def inspection_goal_request(self,request):
        if self.goal_request(request)!=GoalResponse.ACCEPT:return GoalResponse.REJECT
        q=request.pose.pose.orientation
        return GoalResponse.ACCEPT if abs(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w-1.)<.001 else GoalResponse.REJECT

    def pose_goal(self,msg):
        # RViz PoseStamped goals share exactly the same checked action entry.
        goal=NavigateToPose.Goal();goal.pose=msg
        self.public_client.send_goal_async(goal)

    def accept(self,handle):
        with self.lock:
            self.generation+=1
            self.owner=bytes(handle.goal_id.uuid);self.lease_allowed=False
        handle.execute()

    def canceled(self,task):
        with self.lock:return task['handle'].is_cancel_requested or self.owner!=task['key']

    def wait(self,future,task,seconds):
        end=time.monotonic()+seconds
        while not future.done():
            if self.canceled(task):raise InterruptedError('goal canceled or preempted')
            if time.monotonic()>end:raise TimeoutError('bounded action/query wait timed out')
            time.sleep(.02)
        if self.canceled(task):raise InterruptedError('goal canceled or preempted')
        return future.result()

    def query(self,task,operation,**fields):
        request_id='gateway:'+uuid.uuid4().hex;future=Future()
        with self.lock:self.pending[request_id]=future
        request=dict(request_id=request_id,operation=operation,expected_version=task['version'],**fields)
        self.mts_query.publish(String(data=json.dumps(request,allow_nan=False)))
        try:
            result=self.wait(future,task,12.)
            if result.get('map_version')!=task['version'] or result.get('source_session')!=task['source_session']:
                raise ValueError('MTS geometry/source changed; obtain a fresh task')
            if not result.get('ok'):
                error=DynamicBlocked if (result.get('error_code')=='DYNAMIC_BLOCKED' or
                    result.get('error','').startswith('MTS unavailable:')) else ValueError
                raise error(result.get('error','MTS check failed'))
            return result
        finally:
            with self.lock:self.pending.pop(request_id,None)

    def pose(self):
        transform=self.tf.lookup_transform('map','base_link',Time())
        age=self.get_clock().now().nanoseconds*1e-9-(transform.header.stamp.sec+transform.header.stamp.nanosec*1e-9)
        if not -.1<=age<=.5:raise ValueError('localization TF stale')
        return transform.transform.translation.x,transform.transform.translation.y

    def look_toward(self,x,y,gx,gy):
        transform=self.tf.lookup_transform('odom','map',Time()).transform.rotation
        offset=math.atan2(2*(transform.w*transform.z+transform.x*transform.y),
                          1-2*(transform.y*transform.y+transform.z*transform.z))
        self.heading.publish(Float64(data=math.atan2(gy-y,gx-x)+offset))

    def look_along_path(self,x,y,path,goal):
        if not path:return self.look_toward(x,y,*goal)
        nearest=min(range(len(path)),key=lambda i:math.dist(path[i],(x,y)))
        distance=0.;target=path[-1]
        for a,b in zip(path[nearest:],path[nearest+1:]):
            distance+=math.dist(a,b)
            if distance>=.8:target=b;break
        self.look_toward(x,y,*target)

    def stop_backend(self,task):
        with self.lock:
            if self.owner==task['key']:self.lease_allowed=False
        task['stop_requested_wall']=time.monotonic()
        backend=task.pop('backend',None)
        if backend:
            try:
                future=backend.cancel_goal_async()
                end=time.monotonic()+3
                while not future.done() and time.monotonic()<end:time.sleep(.02)
            except Exception:pass

    def wait_stopped(self,task,seconds=4.,allow_canceled=False):
        if not self.require_guard:return
        end=time.monotonic()+seconds
        while time.monotonic()<end:
            if not allow_canceled and self.canceled(task):raise InterruptedError('goal canceled or preempted')
            with self.lock:guard=self.latest.get('guard',{});receipt=self.received.get('guard',0)
            if guard.get('stopped') and receipt>task.get('stop_requested_wall',0):return
            time.sleep(.03)
        raise ValueError('motion guard did not acknowledge stopped state')

    def terminal_stop(self,task):
        self.stop_backend(task)
        with self.lock:owned=self.owner==task['key']
        if owned:
            try:self.wait_stopped(task,allow_canceled=True)
            except ValueError:
                with self.lock:self.stop_unconfirmed=True
                self.publish(task,'BLOCKED','physical stop not confirmed; new motion blocked until a fresh stop acknowledgement')
                raise

    def recover_localization(self,task):
        """Stopped bounded scan matching; never uses simulator poses or a new map.

        The C++ service independently requires a fresh stop acknowledgement and
        enforces the unchanged tracking limits on both the seed and fit.
        """
        if not self.enable_recovery:return False
        task['recovery_attempts']=task.get('recovery_attempts',0)+1
        if task['recovery_attempts']>2:raise ValueError('bounded localization recovery exhausted; manual relocalization required')
        self.stop_backend(task);self.publish(task,'STOPPING_FOR_RELOCALIZATION','localization lost; waiting for a confirmed physical stop')
        self.wait_stopped(task)
        time.sleep(.35)
        if not self.recovery_client.wait_for_service(timeout_sec=2.):raise ValueError('bounded localizer recovery service unavailable')
        transform=self.tf.lookup_transform('map','base_link',Time()).transform
        p,q=transform.translation,transform.rotation
        yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        anchor=(p.x,p.y,p.z,yaw)
        self.publish(task,'RELOCALIZING','stopped; trying bounded registered-map seeds from current LIO prediction')
        started=time.monotonic();success=False
        seeds=[(0.,0.,0.),(.12,0.,0.),(-.12,0.,0.),(0.,.12,0.),(0.,-.12,0.),
               (.22,0.,0.),(-.22,0.,0.),(0.,.22,0.),(0.,-.22,0.),(0.,0.,math.radians(5)),(0.,0.,-math.radians(5))]
        try:
            for dx,dy,dyaw in seeds:
                if self.canceled(task):raise InterruptedError('goal canceled during localization recovery')
                with self.lock:guard=dict(self.latest.get('guard',{}))
                if self.require_guard and (not guard.get('stopped') or guard.get('latched') or guard.get('manual_mode')):
                    raise ValueError('recovery stop/emergency condition changed')
                request=Relocalize.Request();request.x=anchor[0]+dx;request.y=anchor[1]+dy;request.z=anchor[2]
                request.yaw=anchor[3]+dyaw;request.pcd_path=''
                with self.lock:
                    baseline=int(self.registration.get('recovery_epoch',0))
                    self.registration_streak=0;self.registration_streak_since=0.
                answer=self.wait(self.recovery_client.call_async(request),task,3.)
                if not answer.success:continue
                deadline=min(started+30.,time.monotonic()+2.)
                while time.monotonic()<deadline:
                    if self.canceled(task):raise InterruptedError('goal canceled during localization recovery')
                    with self.lock:
                        record=dict(self.registration);streak=self.registration_streak;since=self.registration_streak_since
                        guard=dict(self.latest.get('guard',{}))
                    if self.require_guard and (guard.get('latched') or guard.get('manual_mode') or not guard.get('stopped')):
                        raise ValueError('stop acknowledgement lost during recovery')
                    if record.get('recovery_epoch',0)>baseline and record.get('accepted') and streak>=3 and time.monotonic()-since>=.35:
                        x,y=self.pose()
                        if math.dist((x,y),anchor[:2])>.31:raise ValueError('relocalization exceeded bounded correction envelope')
                        success=True;self.publish(task,'REVALIDATING','localization recovered; refreshing MTS binding, risk and complete route')
                        return True
                    time.sleep(.03)
                if time.monotonic()-started>=30.:break
            raise ValueError('bounded localization recovery failed; robot remains stopped; manual relocalization required')
        finally:
            if not success and self.recovery_cancel.service_is_ready():
                request=IsValid.Request();request.code=1
                self.recovery_cancel.call_async(request)

    def execute_inspection(self,handle):
        """MTS checked in-place observation under the same sole motion lease.

        Heading tracking rotates the chassis inside its circular envelope;
        no extra velocity publisher or unguarded stationary spin is introduced.
        """
        task=dict(id=uuid.uuid4().hex,key=bytes(handle.goal_id.uuid),handle=handle,
            xy=[handle.request.pose.pose.position.x,handle.request.pose.pose.position.y],replans=0)
        try:
            self.stop_backend(task);self.wait_stopped(task);self.wait_ready(task)
            with self.lock:mts=dict(self.latest['mts'])
            task.update(version=mts['map_version'],source_session=mts['source_session'])
            x,y=self.pose();origin=(x,y)
            if math.dist(origin,task['xy'])>.4:raise ValueError('observation position has not been reached')
            self.query(task,'validate_path',path=[[x,y],[x,y]])
            if not self.observation_clear(x,y):raise DynamicBlocked('observation swept envelope blocked in live Nav2 costmap')
            q=handle.request.pose.pose.orientation;desired=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
            with self.lock:self.lease_allowed=True
            self.publish(task,'OBSERVING','turning toward the checked observation heading')
            deadline=time.monotonic()+30.;aligned_since=None;last_check=0.
            while time.monotonic()<deadline:
                if self.canceled(task):raise InterruptedError('goal canceled or preempted')
                ready,reason=self.dependencies()
                if not ready:
                    if self.enable_recovery and 'localization registration unavailable' in reason:
                        self.recover_localization(task)
                        x,y=self.pose();origin=(x,y);aligned_since=None
                        deadline=time.monotonic()+30.
                        self.query(task,'validate_path',path=[[x,y],[x,y]])
                        if not self.observation_clear(x,y):raise DynamicBlocked('relocalized observation envelope blocked')
                        with self.lock:self.lease_allowed=True
                        continue
                    raise ValueError(reason)
                with self.lock:current=dict(self.latest['mts'])
                if current['map_version']!=task['version'] or current['source_session']!=task['source_session']:
                    raise ValueError('MTS binding changed during observation')
                transform=self.tf.lookup_transform('map','base_link',Time());r=transform.transform.rotation
                x,y=self.pose()
                if math.dist(origin,(x,y))>.2:raise ValueError('unexpected translation during stationary observation')
                if time.monotonic()-last_check>.5:
                    self.query(task,'validate_path',path=[[x,y],[x,y]])
                    if not self.observation_clear(x,y):raise DynamicBlocked('observation swept envelope is no longer clear')
                    last_check=time.monotonic()
                offset=self.tf.lookup_transform('odom','map',Time()).transform.rotation
                offset_yaw=math.atan2(2*(offset.w*offset.z+offset.x*offset.y),1-2*(offset.y*offset.y+offset.z*offset.z))
                self.heading.publish(Float64(data=desired+offset_yaw))
                actual=math.atan2(2*(r.w*r.z+r.x*r.y),1-2*(r.y*r.y+r.z*r.z))
                error=abs(math.atan2(math.sin(desired-actual),math.cos(desired-actual)))
                if error<.12:
                    if aligned_since is None:aligned_since=time.monotonic()
                    if time.monotonic()-aligned_since>=self.inspection_seconds:break
                else:aligned_since=None
                time.sleep(.05)
            else:raise TimeoutError('observation heading did not settle')
            self.stop_backend(task);self.wait_stopped(task)
            if handle.is_active:handle.succeed()
            self.publish(task,'SUCCEEDED','observation heading held; motion stopped; coverage still requires measured RGB-D')
        except InterruptedError as exc:
            try:self.terminal_stop(task)
            except ValueError:
                if handle.is_active:handle.abort()
                return NavigateToPose.Result()
            if handle.is_active:
                if handle.is_cancel_requested:handle.canceled()
                else:handle.abort()
            self.publish(task,'CANCELED',str(exc))
        except Exception as exc:
            try:self.terminal_stop(task)
            except ValueError:
                if handle.is_active:handle.abort()
                return NavigateToPose.Result()
            if handle.is_active:handle.abort()
            self.publish(task,'FAILED',str(exc))
        return NavigateToPose.Result()

    def wait_ready(self,task,seconds=30.):
        end=time.monotonic()+seconds;last=''
        while time.monotonic()<end:
            if self.canceled(task):raise InterruptedError('goal canceled or preempted')
            ready,reason=self.dependencies()
            if not ready and self.enable_recovery and 'localization registration unavailable' in reason:
                self.recover_localization(task)
                ready,reason=self.dependencies()
            if ready:
                try:self.pose();return
                except Exception as exc:reason='waiting for localization: '+str(exc)
            if reason!=last:self.publish(task,'WAITING_DEPENDENCIES',reason);last=reason
            time.sleep(.1)
        raise TimeoutError('MTS/risk/perception readiness timeout: '+last)

    def preflight(self,task):
        self.wait_ready(task)
        with self.lock:mts=dict(self.latest['mts'])
        if 'version' in task and (mts.get('map_version')!=task['version'] or mts.get('source_session')!=task['source_session']):
            raise ValueError('MTS map/source changed during task')
        task.update(version=mts['map_version'],source_session=mts['source_session'])
        x,y=self.pose();gx,gy=task['xy']
        self.look_toward(x,y,gx,gy)
        for entity in mts.get('online_entities',[]):
            if entity['label']=='fire' and math.dist(entity['position'][:2],task['xy'])<2.6:
                raise ValueError('requested goal lies in an observed fire hazard')
        self.publish(task,'CHECKING_TOPOLOGY','checking start-to-goal MTS connectivity')
        route=self.query(task,'route',start=[x,y],goal=task['xy'])
        task['route']={k:route[k] for k in ('node_ids','edge_ids','length_m')}
        self.publish(task,'PLANNING','Nav2 planning inside current semantic risk map')
        if not self.planner.wait_for_server(timeout_sec=3.):raise ValueError('Nav2 planner not ready')
        goal=ComputePathToPose.Goal();goal.goal=task['handle'].request.pose;goal.goal.header.stamp=self.get_clock().now().to_msg();goal.planner_id='GridBased'
        handle=self.wait(self.planner.send_goal_async(goal),task,8.)
        if not handle.accepted:raise ValueError('Nav2 planner rejected the request')
        response=self.wait(handle.get_result_async(),task,12.)
        if response.status!=4 or not response.result.path.poses:raise DynamicBlocked('Nav2 path currently blocked; waiting to replan')
        path=[(p.pose.position.x,p.pose.position.y) for p in response.result.path.poses]
        self.publish(task,'CHECKING_MTS_PATH','checking complete Nav2 path against MTS and observed hazards')
        self.query(task,'validate_path',path=path)
        self.look_along_path(x,y,path,task['xy'])
        with self.lock:self.current_path=path;self.path_sequence+=1

    def execute(self,handle):
        task=dict(id=uuid.uuid4().hex,key=bytes(handle.goal_id.uuid),handle=handle,
                  xy=[handle.request.pose.pose.position.x,handle.request.pose.pose.position.y],replans=0)
        started=time.monotonic();last_reason='';terminal='FAILED'
        try:
            while time.monotonic()-started<self.timeout:
                if self.canceled(task):raise InterruptedError('goal canceled or preempted')
                try:self.preflight(task)
                except DynamicBlocked as exc:
                    task['replans']+=1;self.publish(task,'WAITING_OBSTACLE',str(exc));time.sleep(.5);continue
                if not self.backend.wait_for_server(timeout_sec=3.):raise ValueError('Nav2 backend not ready')
                self.publish(task,'EXECUTING','MTS preflight passed; Nav2 executing')
                def feedback(msg):
                    if handle.is_active and not self.canceled(task):handle.publish_feedback(msg.feedback)
                backend_goal=NavigateToPose.Goal();backend_goal.pose=handle.request.pose
                if self.canceled(task):raise InterruptedError('goal canceled or preempted')
                acceptance=self.backend.send_goal_async(backend_goal,feedback_callback=feedback)
                def cancel_late_acceptance(future):
                    if self.canceled(task):
                        accepted=future.result()
                        if accepted and accepted.accepted:accepted.cancel_goal_async()
                acceptance.add_done_callback(cancel_late_acceptance)
                backend=self.wait(acceptance,task,8.)
                if not backend.accepted:raise ValueError('Nav2 backend rejected goal')
                task['backend']=backend;result=backend.get_result_async()
                with self.lock:
                    if self.canceled(task):raise InterruptedError('goal canceled or preempted')
                    self.lease_allowed=True
                checked_revision=None;last_check=0.;blocked_since=None
                while not result.done():
                    if self.canceled(task):raise InterruptedError('goal canceled or preempted')
                    if time.monotonic()-started>self.timeout:raise TimeoutError('navigation task timed out')
                    ready,reason=self.dependencies()
                    if not ready:last_reason=reason;break
                    with self.lock:mts=dict(self.latest['mts']);path=list(self.current_path);sequence=self.path_sequence
                    if mts['map_version']!=task['version'] or mts['source_session']!=task['source_session']:
                        raise ValueError('MTS geometry/source version changed during execution')
                    if time.monotonic()-last_check>=.5:
                        x,y=self.pose();self.look_along_path(x,y,path,task['xy'])
                        signature=(mts.get('dynamic_revision'),sequence)
                        if path and signature!=checked_revision:
                            nearest=min(range(len(path)),key=lambda i:math.dist(path[i],(x,y)))
                            remaining=[(x,y)]+path[nearest:]
                            try:self.query(task,'validate_path',path=remaining)
                            except DynamicBlocked as exc:
                                # A distant new obstacle does not require a
                                # stop before Nav2's 1 Hz replan. Continue only
                                # while MTS proves the next 2 m clear, and give
                                # the full plan a bounded 2 s to become valid.
                                checked_revision=None
                                prefix=[remaining[0]];distance=0.
                                for a,b in zip(remaining,remaining[1:]):
                                    length=math.dist(a,b)
                                    if length>2.-distance:
                                        fraction=(2.-distance)/length
                                        prefix.append([a[0]+fraction*(b[0]-a[0]),a[1]+fraction*(b[1]-a[1])]);break
                                    prefix.append(b);distance+=length
                                    if distance>=2.:break
                                try:self.query(task,'validate_path',path=prefix)
                                except ValueError as near_error:last_reason=str(near_error);break
                                if blocked_since is None:blocked_since=time.monotonic()
                                if time.monotonic()-blocked_since>=2.:last_reason=str(exc);break
                                self.publish(task,'AVOIDING_OBSTACLE','MTS near-path clear; Nav2 refreshing distant blocked path')
                            except ValueError as exc:last_reason=str(exc);break
                            else:
                                if blocked_since is not None:self.publish(task,'EXECUTING','MTS complete path valid after Nav2 replan')
                                blocked_since=None;checked_revision=signature
                        last_check=time.monotonic()
                    time.sleep(.05)
                if result.done():
                    response=result.result();self.stop_backend(task)
                    if response.status==4:
                        terminal='SUCCEEDED';break
                    last_reason='Nav2 stopped; refreshing MTS and replanning'
                self.stop_backend(task);task['replans']+=1
                self.publish(task,'REPLANNING',last_reason)
                time.sleep(.5)
            else:raise TimeoutError('navigation task timed out')
            self.stop_backend(task)
            if self.canceled(task):raise InterruptedError('goal canceled or preempted')
            if self.require_guard:
                end=time.monotonic()+3.
                while time.monotonic()<end:
                    with self.lock:guard=self.latest.get('guard',{})
                    if guard.get('stopped') and self.received.get('guard',0)>task['stop_requested_wall']:break
                    time.sleep(.05)
                else:raise ValueError('motion guard did not acknowledge stopped state')
            if handle.is_active:handle.succeed()
            self.publish(task,'SUCCEEDED','goal reached; motion stopped; MTS checks passed')
        except InterruptedError as exc:
            try:self.terminal_stop(task)
            except ValueError:
                if handle.is_active:handle.abort()
                return NavigateToPose.Result()
            if handle.is_active:
                if handle.is_cancel_requested:handle.canceled()
                else:handle.abort()
            self.publish(task,'CANCELED',str(exc))
        except Exception as exc:
            try:self.terminal_stop(task)
            except ValueError:
                if handle.is_active:handle.abort()
                return NavigateToPose.Result()
            if handle.is_active:handle.abort()
            self.publish(task,'FAILED',str(exc))
        return NavigateToPose.Result()


def main():
    rclpy.init();node=MTSNavigationGateway();executor=MultiThreadedExecutor(num_threads=8);executor.add_node(node)
    try:executor.spin()
    except (KeyboardInterrupt,ExternalShutdownException):pass
    finally:
        node.lease.publish(Bool(data=False));executor.shutdown(timeout_sec=3.);node.destroy_node();rclpy.try_shutdown()


if __name__=='__main__':main()
