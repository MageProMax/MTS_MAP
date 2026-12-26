"""Event-driven factory patrol using the sole MTS-checked action gateway.

    Reviewed region selection -> start -> inspect -> fire report -> reorder ->
    continue. This agent never publishes velocity or owns a motion lease.
"""
import json
import math
import os
import time
import uuid
from pathlib import Path
import numpy as np
from scipy.ndimage import label as connected_components
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.clock import Clock,ClockType
from rclpy.qos import QoSProfile,DurabilityPolicy
from rclpy.time import Time
from rclpy.executors import ExternalShutdownException
from std_msgs.msg import String,Bool
from std_srvs.srv import Trigger
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from rm_interfaces.srv import ConfigurePatrol
from tf2_ros import Buffer,TransformListener
from rm_mts_map.bundle import load_bundle
from .journal import Journal
from .factory_policy import candidates,reorder,fire_regions,ObservedStartBlocked
from .coverage import RegionSurvey


class PoseUnavailable(ValueError):
    pass


class FactoryPatrol(Node):
    def __init__(self):
        super().__init__('factory_patrol_agent')
        bundle=self.declare_parameter('bundle','').value
        self.model,_=load_bundle(bundle)
        self.map_id=self.model.map_id
        path=self.declare_parameter('task_db_path',os.path.expanduser('~/.ros/rm_task_agent/factory_patrol.sqlite3')).value
        self.journal=Journal(path);self.restart_lock=self.journal.recover()
        self.inspect_seconds=float(self.declare_parameter('inspect_seconds',2.).value)
        self.coverage_fraction=float(self.declare_parameter('coverage_fraction',.95).value)
        self.coverage_spacing=float(self.declare_parameter('coverage_spacing_m',.5).value)
        self.coverage_view_spacing=float(self.declare_parameter('coverage_view_spacing_m',1.).value)
        self.coverage_wait=float(self.declare_parameter('coverage_blocked_wait_s',20.).value)
        self.coverage_max_observations=int(self.declare_parameter('coverage_max_observations',64).value)
        self.coverage_stall_timeout=float(self.declare_parameter('coverage_stall_timeout_s',20.).value)
        if not 10.<=self.coverage_stall_timeout<=120.:raise ValueError('coverage_stall_timeout_s must be 10..120')
        if not 1<=self.coverage_max_observations<=512:raise ValueError('coverage_max_observations must be 1..512')
        self.require_coverage_registration=bool(self.declare_parameter('coverage_require_registration',True).value)
        self.registration_wall=0.;self.surveys={};self.coverage_save_wall=0.
        self.child_timeout=float(self.declare_parameter('navigation_timeout_s',180.).value)
        self.tf=Buffer();self.listener=TransformListener(self.tf,self)
        self.nav=ActionClient(self,NavigateToPose,'/mts/navigate_to_pose')
        self.inspect=ActionClient(self,NavigateToPose,'/mts/inspect_pose')
        self.cpp_pause=self.create_client(Trigger,'/navigation/client/pause');self.cpp_pause_future=None
        self.job=None;self.configuration=[];self.config_revision=0;self.queued_start=False
        self.scene=None;self.scene_wall=0.;self.binding=None;self.last_ros=None;self.emergency=False
        self.navigation_grid=None;self.navigation_grid_wall=0.
        self.goal_future=None;self.nav_handle=None;self.result_future=None;self.stop_target=None;self.cancel_sent=False
        self.last_status={};self.last_publish=0.;self.gateway={};self.last_event_sequence=0
        self.guard={};self.guard_wall=0.;self.guard_seen=False;self.stop_requested_wall=0.
        qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status=self.create_publisher(String,'/factory_patrol/status',qos)
        self.events=self.create_publisher(String,'/factory_patrol/events',qos)
        self.history_output=self.create_publisher(String,'/factory_patrol/history/answer',10)
        self.create_subscription(String,'/mts_map/scene',self.receive_scene,qos)
        self.create_subscription(String,'/mts_navigation/status',self.receive_gateway,qos)
        self.create_subscription(String,'/motion_guard/status',self.receive_guard,qos)
        self.create_subscription(String,'/semantic_vision/observations',self.receive_vision,10)
        self.create_subscription(String,'/localizer/registration_status',self.receive_registration,10)
        self.create_subscription(OccupancyGrid,'/global_costmap/costmap',self.receive_costmap,qos)
        self.create_subscription(Bool,'/emergency_stop',self.emergency_stop,10)
        self.create_subscription(String,'/factory_patrol/request',self.request,10)
        self.create_subscription(String,'/factory_patrol/cancel',self.cancel_request,10)
        self.create_subscription(String,'/factory_patrol/history/query',self.history,10)
        self.create_service(ConfigurePatrol,'/factory_patrol/configure',self.configure)
        for name in ('start','pause','stop','acknowledge_stop'):
            self.create_service(Trigger,'/factory_patrol/'+name,lambda req,res,n=name:self.control(n,res))
        self.create_timer(.1,self.tick,clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.transition('BLOCKED' if self.restart_lock else 'IDLE',
            '上次巡检中断，请确认旧任务已停止' if self.restart_lock else '选择巡检区域后开始')

    def now(self):return self.get_clock().now().nanoseconds*1e-9

    def transition(self,state,reason='',**extra):
        if self.job:
            self.job.update(state=state,reason=reason)
            self.journal.save(self.job,dict(state=state,reason=reason,stamp=self.now(),**extra))
        self.publish(state,reason,**extra)

    def publish(self,state=None,reason=None,**extra):
        if state is None:state=self.last_status.get('state','IDLE')
        if reason is None:reason=self.last_status.get('reason','')
        job=self.job or {}
        data=dict(state=state,reason=reason,map_id=self.map_id,stamp=self.now(),
            task_id=job.get('id'),completed=job.get('completed',[]),remaining=job.get('remaining',[]),
            failed=job.get('failed',[]),active_region=job.get('active_region'),
            current_goal=job.get('current_goal'),reports=job.get('reports',[]),
            current_yaw=job.get('current_yaw'),coverage=job.get('coverage',{}),
            map_version=(self.scene or {}).get('map_version'),gateway_state=self.gateway.get('state'),**extra)
        self.last_status=data;self.status.publish(String(data=json.dumps(data,ensure_ascii=False,allow_nan=False)))
        self.last_publish=time.monotonic()

    def pose(self):
        try:transform=self.tf.lookup_transform('map','base_link',Time())
        except Exception as exc:raise PoseUnavailable('等待定位 TF 恢复') from exc
        age=self.now()-transform.header.stamp.sec-transform.header.stamp.nanosec*1e-9
        if not -.1<=age<.5:raise PoseUnavailable('定位尚未就绪或已过期')
        p=transform.transform.translation;return [p.x,p.y]

    def ready(self):
        if self.emergency or self.guard.get('latched') or self.guard.get('manual_mode'):return False
        if not self.scene or time.monotonic()-self.scene_wall>2. or not self.scene.get('alignment',{}).get('valid'):return False
        if self.scene.get('source')!='mts_map_online_semantic_knowledge' or self.scene.get('perception_ready') is not True:return False
        if self.count_publishers('/global_costmap/costmap') and time.monotonic()-self.navigation_grid_wall>3.:return False
        version=self.scene.get('map_version',{})
        return all(version.get(k)==self.model.version[k] for k in ('map_uuid','metric_revision','semantic_revision'))

    def receive_costmap(self,msg):
        if msg.header.frame_id!='map' or len(msg.data)!=msg.info.width*msg.info.height:return
        self.navigation_grid=msg;self.navigation_grid_wall=time.monotonic()
        self.navigation_components=None

    @staticmethod
    def costmap_cell(grid,point):
        info=grid.info;q=info.origin.orientation;angle=math.atan2(2*q.w*q.z,1-2*q.z*q.z)
        dx=point[0]-info.origin.position.x;dy=point[1]-info.origin.position.y
        return (math.floor((-math.sin(angle)*dx+math.cos(angle)*dy)/info.resolution),
                math.floor((math.cos(angle)*dx+math.sin(angle)*dy)/info.resolution))

    def navigation_clear(self,point):
        """Use Nav2's already-inflated center cost; never add inflation twice."""
        grid=self.navigation_grid
        if grid is None:return not self.count_publishers('/global_costmap/costmap')
        if time.monotonic()-self.navigation_grid_wall>3.:return False
        info=grid.info;row,col=self.costmap_cell(grid,point)
        if not (0<=row<info.height and 0<=col<info.width):return False
        if self.navigation_components is None:
            costs=np.asarray(grid.data).reshape(info.height,info.width)
            self.navigation_components=connected_components((costs>=0)&(costs<99))[0]
        sr,sc=self.costmap_cell(grid,self.pose())
        if not (0<=sr<info.height and 0<=sc<info.width):return False
        component=self.navigation_components[sr,sc]
        return bool(component and self.navigation_components[row,col]==component)

    def receive_gateway(self,msg):
        try:self.gateway=json.loads(msg.data)
        except ValueError:pass

    def receive_guard(self,msg):
        try:
            self.guard=json.loads(msg.data);self.guard_wall=time.monotonic();self.guard_seen=True
            if (self.guard.get('latched') or self.guard.get('manual_mode')) and self.job and self.job['state'] not in ('PAUSED','STOPPING','BLOCKED','SUCCEEDED','PARTIAL','CANCELED','FAILED'):
                self.queued_start=False;self.request_stop('PAUSED','运动保护已急停或被手动接管；解除后需要明确继续')
        except ValueError:pass

    def receive_registration(self,msg):
        try:
            if json.loads(msg.data).get('accepted') is True:self.registration_wall=time.monotonic()
        except (ValueError,AttributeError):pass

    def sync_coverage(self,audit=False):
        if self.job:self.job['coverage']={rid:survey.audit() if audit else survey.summary(True) for rid,survey in self.surveys.items()}

    def receive_vision(self,msg):
        if not self.job or self.job['state'] in ('PAUSED','CANCELED','FAILED','SUCCEEDED','PARTIAL','STOPPING','BLOCKED'):return
        if not self.ready() or (self.require_coverage_registration and time.monotonic()-self.registration_wall>2.):return
        try:
            if len(msg.data)>2_000_000:return
            frame=json.loads(msg.data)
            if (frame.get('map_id')!=self.map_id or frame.get('source')!='rgbd_visual_observation'
                or frame.get('frame_id')!='map' or frame.get('status')!='ok' or not frame.get('source_session')):return
            observed=frame['stamp']['sec']+frame['stamp']['nanosec']*1e-9
            camera=frame['visibility_camera'];rgb=frame['rgb_stamp']
            rgb_stamp=rgb['sec']+rgb['nanosec']*1e-9
            if (not 0<=self.now()-observed<1. or observed<self.job['started_at']
                or abs(camera['observed_at']-observed)>.03 or abs(rgb_stamp-observed)>.03):return
            for survey in self.surveys.values():survey.observe(frame)
            if time.monotonic()-self.coverage_save_wall>.5:
                self.sync_coverage();self.coverage_save_wall=time.monotonic()
                self.journal.save(self.job,dict(type='COVERAGE_OBSERVED',stamp=observed,
                    source_session=frame['source_session'],coverage={rid:s.summary() for rid,s in self.surveys.items()}))
        except (ValueError,KeyError,TypeError,OverflowError) as exc:
            self.get_logger().warn('巡检覆盖观测被拒绝：'+str(exc))

    def receive_scene(self,msg):
        try:
            if len(msg.data)>2_000_000:return
            scene=json.loads(msg.data)
            if not isinstance(scene,dict):return
            if scene.get('map_id')!=self.map_id:return
            binding=(scene.get('source_session'),json.dumps(scene.get('map_version'),sort_keys=True))
            if self.job and self.binding and binding!=self.binding:
                self.request_stop('FAILED','MTS 地图版本或来源变化，巡检需要重新开始')
            self.binding=binding;self.scene=scene;self.scene_wall=time.monotonic()
            if self.job and self.job['state'] not in ('SUCCEEDED','PARTIAL','CANCELED','FAILED') and self.ready():self.report_fires()
        except (ValueError,TypeError,KeyError) as exc:self.get_logger().warn('巡检语义输入不可用：'+str(exc))

    def report_fires(self):
        new=[]
        for hazard in self.scene.get('regions',[]):
            if (hazard.get('label')!='fire_hazard' or not hazard.get('dynamic')
                    or hazard.get('source')!='mts_latched_visual_hazard'
                    or hazard.get('persistence_policy')!='explicit_clear'
                    or hazard['id'] in self.job['reported']):continue
            self.job['reported'].append(hazard['id']);polygon=hazard['polygon']
            position=[sum(p[i] for p in polygon)/len(polygon) for i in (0,1)]
            self.last_event_sequence+=1
            event=dict(event_id=uuid.uuid4().hex,sequence=self.last_event_sequence,task_id=self.job['id'],
                type='FIRE_DETECTED',stamp=self.now(),reported_at_epoch_s=time.time(),last_observed_at=hazard.get('last_observed_at'),
                track_id=hazard['id'],position=position,regions=hazard.get('region_ids',[]),
                source='mts_latched_visual_hazard',source_session=self.scene.get('source_session'),
                map_version=self.scene['map_version'],message='发现火源，已记录位置并调整剩余巡检区域')
            self.job['reports'].append(event);self.journal.save(self.job,event)
            self.events.publish(String(data=json.dumps(event,ensure_ascii=False)));new.append(event)
        if not new:return
        if self.job.get('active_region') in fire_regions(self.scene) and self.has_child():
            self.request_stop('REORDERING','火源影响当前区域，停稳后先巡检其他区域')
        try:
            old=self.job['remaining'][:]
            self.job['remaining']=reorder(self.model,old,self.scene,self.pose(),self.now(),self.navigation_clear)
            self.journal.save(self.job,dict(type='PATROL_REORDERED',old_order=old,
                new_order=self.job['remaining'],stamp=self.now(),reason='fire_event'))
            if (self.has_child() and not self.stop_target and self.job.get('active_region')
                    and self.job['remaining'] and self.job['remaining'][0]!=self.job['active_region']):
                self.request_stop('REORDERING','火源事件改变巡检优先级，停稳后执行更新顺序')
            else:self.publish(reason='火源事件已报告，剩余巡检顺序已更新')
        except ValueError:self.job['reorder_pending']=True

    def validate_regions(self,regions):
        if not isinstance(regions,list) or not 1<=len(regions)<=18 or len(set(regions))!=len(regions):
            raise ValueError('请选择 1–18 个不重复的厂房区域')
        allowed={r['id'] for r in self.model.semantic['regions']}
        if any(r not in allowed for r in regions):raise ValueError('巡检区域不属于当前厂房地图')
        return regions[:]

    def configure(self,request,response):
        try:
            regions=self.validate_regions(list(request.point_names))
            if request.mode!='factory_patrol':raise ValueError('配置模式必须是 factory_patrol')
            self.configuration=regions;self.config_revision+=1
            if self.job and self.job['state'] not in ('SUCCEEDED','PARTIAL','CANCELED','FAILED'):
                self.request_stop('CANCELED','巡检配置已更新')
            response.success=True;response.message='巡检区域已应用；点击开始执行'
        except (ValueError,TypeError) as exc:response.success=False;response.message=str(exc)
        return response

    def begin(self,task_id=None):
        if self.restart_lock:raise ValueError('上次执行停止尚未确认')
        if not self.ready() or not self.nav.server_is_ready() or not self.inspect.server_is_ready():raise ValueError('等待 MTS、相机、导航与观察网关就绪')
        self.pose();regions=self.validate_regions(self.configuration)
        task_id=task_id or 'patrol-'+uuid.uuid4().hex
        if self.journal.get(task_id):raise ValueError('任务编号已存在，拒绝重复执行')
        self.job=dict(id=task_id,state='PLANNING',reason='',completed=[],remaining=regions,failed=[],
            reports=[],reported=[],active_region=None,current_goal=None,attempted={},child=None,
            started_at=self.now(),config_revision=self.config_revision)
        self.surveys={rid:RegionSurvey(self.model,rid,spacing=self.coverage_spacing,
            view_spacing=self.coverage_view_spacing,required_fraction=self.coverage_fraction) for rid in regions}
        self.sync_coverage();self.stop_target=None;self.transition('PLANNING','正在生成区域内部观察路线与朝向')
        self.acquire_client_ownership()
        self.report_fires()

    def acquire_client_ownership(self):
        if self.cpp_pause.service_is_ready():
            self.cpp_pause_future=self.cpp_pause.call_async(Trigger.Request());self.owner_deadline=time.monotonic()+5.
            self.transition('WAITING_OWNERSHIP','正在暂停原按点导航，避免任务争抢')
        elif 'nav_to_pose_client' in self.get_node_names():
            self.transition('FAILED','原导航客户端的暂停接口不可用');raise ValueError('原导航客户端暂停接口不可用')

    def control(self,name,response):
        try:
            if name=='acknowledge_stop':
                if not self.restart_lock:raise ValueError('当前没有重启停止锁')
                self.journal.acknowledge_stop();self.restart_lock=False;self.transition('IDLE','已确认旧任务停止')
            elif name=='start':
                if self.emergency or self.guard.get('latched') or self.guard.get('manual_mode'):raise ValueError('请先解除急停或退出手动接管')
                if self.stop_target:
                    self.queued_start=True;response.success=True;response.message='等待当前目标停稳后开始';return response
                if self.job and self.job['state']=='PAUSED':
                    if self.job.get('manual_localization_required') and time.monotonic()-self.registration_wall>2.:
                        raise ValueError('自动定位恢复未成功；请先重新定位并确认有效配准，再点击继续')
                    self.job.pop('manual_localization_required',None)
                    self.transition('PLANNING','继续未完成区域');self.acquire_client_ownership()
                elif self.job and self.job['state'] not in ('SUCCEEDED','PARTIAL','CANCELED','FAILED'):
                    raise ValueError('巡检已经在执行')
                else:self.begin()
            elif name=='pause':self.queued_start=False;self.request_stop('PAUSED','用户暂停巡检')
            else:self.queued_start=False;self.request_stop('CANCELED','用户取消巡检')
            response.success=True;response.message=self.last_status['reason']
        except (ValueError,TypeError) as exc:response.success=False;response.message=str(exc)
        return response

    def request(self,msg):
        """Handoff for a reviewed plan from the existing task agent."""
        try:
            if len(msg.data)>65536:raise ValueError('任务过大')
            data=json.loads(msg.data)
            if not isinstance(data,dict):raise ValueError('任务必须是对象')
            if set(data)!={'task_id','map_id','region_ids','confirmed_plan_id','expected_map_version','expected_mts_source_session'} or not data['confirmed_plan_id']:
                raise ValueError('需要任务编号、地图、区域列表和已确认的计划编号')
            if data['map_id']!=self.map_id:raise ValueError('任务地图不匹配')
            if not isinstance(data['task_id'],str) or not 1<=len(data['task_id'])<=128:raise ValueError('任务编号无效')
            if not isinstance(data['confirmed_plan_id'],str) or len(data['confirmed_plan_id'])>128:raise ValueError('计划编号无效')
            if not self.scene or data['expected_map_version']!=self.scene.get('map_version') or data['expected_mts_source_session']!=self.scene.get('source_session'):
                raise ValueError('确认计划之后 MTS 版本或来源发生变化，请重新规划')
            if self.job and self.job['state'] not in ('SUCCEEDED','PARTIAL','CANCELED','FAILED'):raise ValueError('巡检代理忙')
            self.configuration=self.validate_regions(data['region_ids']);self.config_revision+=1
            self.begin(data['task_id'])
        except (ValueError,TypeError,KeyError) as exc:
            rejected=locals().get('data',{})
            self.status.publish(String(data=json.dumps(dict(state='REJECTED',task_id=rejected.get('task_id') if isinstance(rejected,dict) else None,reason=str(exc)))))

    def cancel_request(self,msg):
        try:
            data=json.loads(msg.data)
            if self.job and data.get('task_id')==self.job['id']:self.request_stop('CANCELED','上层代理取消巡检')
        except ValueError:pass

    def emergency_stop(self,msg):
        self.emergency=msg.data
        if msg.data:self.queued_start=False;self.request_stop('PAUSED','急停，等待解除后明确继续')

    def has_child(self):return self.goal_future is not None or self.nav_handle is not None

    def request_stop(self,target,reason):
        if not self.job:return
        if self.job['state'] in ('SUCCEEDED','PARTIAL','CANCELED','FAILED') and not self.has_child():return
        self.stop_target=target;self.stop_reason=reason;self.stop_deadline=time.monotonic()+12.
        self.stop_requested_wall=time.monotonic()
        if self.has_child():self.transition('STOPPING',reason);self.send_cancel()
        else:self.finish_stop()

    def send_cancel(self):
        if self.nav_handle is not None and not self.cancel_sent:
            self.nav_handle.cancel_goal_async();self.cancel_sent=True

    def finish_stop(self):
        if self.guard_seen and (not self.guard.get('stopped') or self.guard_wall<=self.stop_requested_wall or time.monotonic()-self.guard_wall>1.):
            if self.job['state'] not in ('STOPPING','BLOCKED'):self.transition('STOPPING','等待运动保护节点确认实际停稳')
            return
        target=self.stop_target;reason=self.stop_reason;self.stop_target=None
        self.job['child']=None;self.job['active_region']=None;self.job['current_goal']=None
        self.transition('PLANNING' if target=='REORDERING' else target,reason)
        if self.queued_start and target not in ('REORDERING','FAILED'):
            self.queued_start=False
            try:self.begin()
            except ValueError as exc:self.transition('FAILED',str(exc))

    def child_result(self,status):
        region=self.job['active_region'];point=self.job['current_goal']
        kind=self.job.get('child_kind','navigate');view=self.job.get('active_view')
        self.goal_future=None;self.nav_handle=None;self.result_future=None;self.cancel_sent=False;self.job['child']=None
        if status==4 and kind=='navigate':
            self.journal.save(self.job,dict(type='REGION_ARRIVED',region_id=region,goal=point,stamp=self.now()))
        if self.stop_target:self.finish_stop();return
        failure_reason=self.gateway.get('reason','') if status!=4 else ''
        if status!=4 and ('bounded localization recovery' in failure_reason or 'bounded localizer recovery' in failure_reason or 'manual relocalization required' in failure_reason):
            if view:self.surveys[region].visited(view,self.job.get('coverage_before',0),False,failure_reason)
            self.sync_coverage();self.job['manual_localization_required']=True
            self.request_stop('PAUSED','自动定位恢复未成功，保持停止；重新定位有效后点击继续。'+failure_reason)
            return
        if status==4 and kind=='navigate' and not self.surveys[region].complete:
            self.send_observation(view);return
        if view:
            self.surveys[region].visited(view,self.job.get('coverage_before',0),status==4,failure_reason)
            if status!=4 and kind=='navigate':self.surveys[region].defer_position(view,self.now()+10.)
        self.sync_coverage();self.job['active_region']=None;self.job['current_goal']=None
        self.job.pop('no_view_since',None)
        self.transition('PLANNING','观察点已处理，依据实际覆盖选择补看位置')

    def send_observation(self,view):
        goal=NavigateToPose.Goal();goal.pose.header.frame_id='map';goal.pose.header.stamp=self.get_clock().now().to_msg()
        goal.pose.pose.position.x,goal.pose.pose.position.y=view['point']
        goal.pose.pose.orientation.z=math.sin(view['yaw']/2);goal.pose.pose.orientation.w=math.cos(view['yaw']/2)
        self.job['child_kind']='observe';self.child_deadline=time.monotonic()+40.
        self.goal_future=self.inspect.send_goal_async(goal)
        self.job['child']='pending-observation-accept';self.transition('SENDING','观察朝向进入 MTS 净空与运动许可检查')

    def finish_region(self,rid,reason=None):
        survey=self.surveys[rid]
        if survey.complete:
            if rid not in self.job['completed']:self.job['completed'].append(rid)
        else:
            failures={v['reason'] for v in survey.visit_history if not v['successful'] and v.get('reason')}
            detail='；'.join(f'{name} {count} 个检查采样' for name,count in survey.uncovered_reasons().items())
            if failures:detail+='；运动/观察未完成：'+'；'.join(sorted(failures))
            self.job['failed'].append(dict(region_id=rid,reason=(reason+'；' if reason else '')+detail,
                context=reason or survey.last_reason,execution_failures=sorted(failures),
                covered_samples=int(survey.covered.sum()),total_samples=len(survey.targets)))
        if rid in self.job['remaining']:self.job['remaining'].remove(rid)
        self.job.pop('no_view_since',None);self.job['active_region']=None;self.job['current_goal']=None
        self.sync_coverage(audit=True)
        self.journal.save(self.job,dict(type='REGION_COVERAGE_FINISHED',region_id=rid,coverage=survey.audit()))
        self.transition('PLANNING','区域覆盖要求已满足，继续其余区域' if survey.complete else '区域覆盖不足，保留遗漏原因并继续其余区域')

    def next_goal(self):
        if not self.ready():
            if self.job['state']!='WAITING_DEPENDENCIES':self.transition('WAITING_DEPENDENCIES','等待 MTS、相机或风险地图恢复')
            return
        start=self.pose()
        self.job.pop('pose_wait_since',None)
        if self.job.pop('reorder_pending',False):self.job['remaining']=reorder(self.model,self.job['remaining'],self.scene,start,self.now(),self.navigation_clear)
        if not self.job['remaining']:
            self.transition('PARTIAL' if self.job['failed'] else 'SUCCEEDED',
                '巡检结束，部分区域覆盖不足，请查看遗漏原因' if self.job['failed'] else '所选区域实际观测覆盖已达标，火源事件已记录');return
        rid=self.job['remaining'][0]
        survey=self.surveys[rid]
        if survey.complete:self.finish_region(rid);return
        if len(survey.visit_history)>=self.coverage_max_observations:
            self.finish_region(rid,f'已达到 {self.coverage_max_observations} 次安全补看预算，覆盖仍未达标');return
        options=survey.plan(start,self.scene,self.now(),self.navigation_clear)
        self.sync_coverage()
        self.job.pop('start_blocked_since',None)
        if not options:
            since=self.job.setdefault('no_view_since',time.monotonic())
            if not survey.positions or time.monotonic()-since>=self.coverage_wait:
                self.finish_region(rid,'覆盖不足：禁行、通道阻塞、遮挡或无有效深度；未覆盖范围保留')
            elif self.job['state']!='WAITING_CLEARANCE':self.transition('WAITING_CLEARANCE','等待行人、通道净空或其他补看方向恢复')
            return
        self.job.pop('no_view_since',None)
        selected=options[0];goal=NavigateToPose.Goal();goal.pose.header.frame_id='map';goal.pose.header.stamp=self.get_clock().now().to_msg()
        goal.pose.pose.position.x,goal.pose.pose.position.y=selected['point'];goal.pose.pose.orientation.w=1.
        self.job.update(active_region=rid,current_goal=selected['point'],current_yaw=selected['yaw'],active_view=selected,
            coverage_before=int(survey.covered.sum()),child_kind='navigate',child='pending-mts-accept',
            progress_pose=start,progress_wall=time.monotonic())
        if math.dist(start,selected['point'])<.2:self.send_observation(selected);return
        self.child_deadline=time.monotonic()+self.child_timeout;self.goal_future=self.nav.send_goal_async(goal)
        self.transition('SENDING','目标进入 MTS 拓扑、路径与在线风险校验')

    def tick(self):
        now=self.now()
        if self.last_ros is not None and now<self.last_ros-.01:self.request_stop('FAILED','仿真时钟回退，停止旧巡检')
        self.last_ros=now
        if not self.job:
            if time.monotonic()-self.last_publish>.5:self.publish()
            return
        try:
            if self.cpp_pause_future is not None:
                if self.cpp_pause_future.done():
                    result=self.cpp_pause_future.result();self.cpp_pause_future=None
                    if self.job['state']=='WAITING_OWNERSHIP':
                        if result.success:self.transition('PLANNING','原导航已暂停，开始区域巡检')
                        else:self.request_stop('FAILED','原导航未能暂停：'+result.message)
                elif self.job['state']=='WAITING_OWNERSHIP' and time.monotonic()>self.owner_deadline:
                    self.cpp_pause_future=None;self.request_stop('FAILED','等待原导航暂停超时')
            if self.goal_future is not None and self.goal_future.done():
                handle=self.goal_future.result();self.goal_future=None
                if not handle.accepted:self.child_result(6)
                else:
                    self.nav_handle=handle;self.result_future=handle.get_result_async()
                    self.job['child']=list(bytes(handle.goal_id.uuid))
                    if self.stop_target:self.send_cancel()
                    else:self.transition('INSPECTING' if self.job.get('child_kind')=='observe' else 'EXECUTING',
                        '正在按指定朝向采集实际覆盖证据' if self.job.get('child_kind')=='observe' else '正在前往区域内部观察点')
            if self.result_future is not None and self.result_future.done():self.child_result(self.result_future.result().status)
            if self.stop_target:
                self.send_cancel()
                if not self.has_child():self.finish_stop()
            if self.stop_target:
                if time.monotonic()>self.stop_deadline and self.last_status.get('state')!='BLOCKED':
                    self.transition('BLOCKED','旧目标停止尚未确认，禁止发送下一目标')
            elif not self.has_child() and self.job['state'] in ('PLANNING','WAITING_DEPENDENCIES','WAITING_CLEARANCE','WAITING_LOCALIZATION'):
                self.next_goal()
            elif self.has_child() and time.monotonic()>self.child_deadline:
                region=self.job['active_region'];point=self.job['current_goal']
                self.job['attempted'].setdefault(region,[]).append(point)
                if self.job.get('active_view'):
                    self.surveys[region].visited(self.job['active_view'],self.job.get('coverage_before',0),False,'运动或朝向观察超时')
                    self.surveys[region].defer_position(self.job['active_view'],now+10.)
                self.request_stop('REORDERING','当前区域导航超时，停止后调整目标')
            elif self.has_child() and self.job.get('child_kind')=='navigate':
                if self.gateway.get('state') in ('RELOCALIZING','STOPPING_FOR_RELOCALIZATION','REVALIDATING','WAITING_DEPENDENCIES'):
                    self.job['progress_wall']=time.monotonic()
                else:
                    position=self.pose()
                    self.job.pop('pose_wait_since',None)
                    if self.job['state']=='WAITING_LOCALIZATION':self.transition('EXECUTING','定位 TF 已恢复，继续等待原导航目标结果')
                    if math.dist(position,self.job.get('progress_pose',position))>=.25:
                        self.job.update(progress_pose=position,progress_wall=time.monotonic())
                    elif time.monotonic()-self.job.get('progress_wall',time.monotonic())>self.coverage_stall_timeout:
                        view=self.job['active_view'];survey=self.surveys[self.job['active_region']]
                        survey.visited(view,self.job.get('coverage_before',0),False,'持续无实质平移进展')
                        survey.defer_position(view,now+10.)
                        self.request_stop('REORDERING','观察点前持续无平移进展，确认停稳后换安全补看位置')
        except PoseUnavailable as exc:
            since=self.job.setdefault('pose_wait_since',time.monotonic())
            if time.monotonic()-since>self.child_timeout:self.request_stop('FAILED','定位持续不可用，等待人工重新定位')
            elif self.job['state']!='WAITING_LOCALIZATION':self.transition('WAITING_LOCALIZATION',str(exc))
        except ObservedStartBlocked as exc:
            since=self.job.setdefault('start_blocked_since',time.monotonic())
            if time.monotonic()-since>self.child_timeout:self.request_stop('FAILED','当前位置持续被占据，巡检停止，请检查现场记录与定位')
            elif self.job['state']!='WAITING_CLEARANCE':self.transition('WAITING_CLEARANCE',str(exc))
        except Exception as exc:self.request_stop('FAILED',str(exc))
        if time.monotonic()-self.last_publish>.5:self.publish()

    def history(self,msg):
        try:
            request=json.loads(msg.data);job=self.journal.get(request['task_id'])
            if not job:raise ValueError('未知巡检任务')
            result=dict(ok=True,query_id=request.get('query_id'),task_id=job['id'],job=job,events=self.journal.events(job['id'],200))
        except (ValueError,KeyError,TypeError) as exc:result=dict(ok=False,reason=str(exc))
        self.history_output.publish(String(data=json.dumps(result,ensure_ascii=False)))


def main(args=None):
    rclpy.init(args=args);node=FactoryPatrol()
    try:rclpy.spin(node)
    except (KeyboardInterrupt,ExternalShutdownException):pass
    finally:node.journal.db.close();node.destroy_node();rclpy.try_shutdown()
