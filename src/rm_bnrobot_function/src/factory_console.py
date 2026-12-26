"""Qt controls for region patrol, incident reports and confirmed agent plans."""
import json
import time
import uuid
from datetime import datetime
from zoneinfo import ZoneInfo
from pathlib import Path
from PyQt5 import QtCore,QtWidgets as W
from rclpy.qos import QoSProfile,DurabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger
from rm_interfaces.srv import ConfigurePatrol


class FactoryControls:
    def __init__(self,ui):
        self.ui=ui;node=ui.node;self.regions={};self.map_id=None
        self.last_mode=ui.mode.currentData();self.switching=False;self.saved_route=[];self.saved_regions=[]
        self.status={};self.status_wall=0.;self.reports=[];self.report_ids=set();self.agent={};self.proposal=None
        self.clients={name:node.create_client(Trigger,'/factory_patrol/'+name) for name in ('start','pause','stop')}
        self.configure=node.create_client(ConfigurePatrol,'/factory_patrol/configure')
        self.request_pub=node.create_publisher(String,'/task_agent/request',10)
        self.confirm_pub=node.create_publisher(String,'/task_agent/confirm',10)
        self.cancel_pub=node.create_publisher(String,'/task_agent/cancel',10)
        qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.subs=[node.create_subscription(String,'/factory_patrol/status',self.receive_status,qos),
                   node.create_subscription(String,'/factory_patrol/events',self.receive_event,qos),
                   node.create_subscription(String,'/task_agent/status',self.receive_agent,qos)]

    def update_scene(self,scene):
        self.map_id=scene.get('map_id')
        entries=scene.get('portal_observations',[]);self.ui.entrance_table.setRowCount(len(entries))
        names={'open':'已观测净空','door_closed':'门关闭（几何推断）','clutter_blocked':'杂物堵塞','person_blocked':'行人暂时遮挡','geometry_blocked':'几何阻塞','unknown':'尚未确认'}
        for row,entry in enumerate(entries):
            evidence='当前深度观测' if entry.get('visible') else ('保留阻塞，等待净空复查' if entry.get('blocked') else '等待有效深度观测')
            for col,value in enumerate((entry.get('label',entry['id']),names.get(entry['state'],entry['state']),evidence)):
                self.ui.entrance_table.setItem(row,col,W.QTableWidgetItem(value))
        regions={r['id']:r for r in scene['regions'] if not r.get('dynamic') and 'gate_polygon' not in r}
        if regions==self.regions:return
        self.regions=regions;picker=self.ui.region_picker;current=picker.currentData();picker.blockSignals(True);picker.clear()
        for rid,region in regions.items():picker.addItem(region.get('label',rid),rid)
        if current in regions:picker.setCurrentIndex(picker.findData(current))
        picker.blockSignals(False)
        if self.last_mode=='factory_patrol':
            ids=self.region_ids() or self.defaults();self.set_regions(ids)

    def defaults(self):
        return [rid for rid in ('north_main_aisle','west_transfer_aisle','south_staging') if rid in self.regions]

    def region_ids(self):
        result=[]
        for row in range(self.ui.table.rowCount()):
            item=self.ui.table.item(row,0)
            if item:result.append(item.data(QtCore.Qt.UserRole) or item.text())
        return result

    def set_regions(self,ids):
        ui=self.ui;self.switching=True;ui.table.blockSignals(True);ui.table.setRowCount(0)
        for rid in ids:
            row=ui.table.rowCount();ui.table.insertRow(row)
            item=W.QTableWidgetItem(self.regions.get(rid,{}).get('label',rid));item.setData(QtCore.Qt.UserRole,rid)
            item.setFlags(item.flags() & ~QtCore.Qt.ItemIsEditable);ui.table.setItem(row,0,item)
            for col in (1,2,3):ui.table.setItem(row,col,W.QTableWidgetItem('0'))
        ui.table.blockSignals(False);self.switching=False

    def sync_mode(self):
        ui=self.ui;mode=ui.mode.currentData()
        if mode!=self.last_mode:
            self.switching=True;ui.table.blockSignals(True)
            if mode=='factory_patrol':
                self.saved_route=[[ui.table.item(row,col).text() if ui.table.item(row,col) else '' for col in range(4)] for row in range(ui.table.rowCount())]
                self.set_regions(self.saved_regions or self.defaults())
            elif self.last_mode=='factory_patrol':
                self.saved_regions=self.region_ids();ui.table.setRowCount(0)
                for values in self.saved_route:
                    row=ui.table.rowCount();ui.table.insertRow(row)
                    for col,value in enumerate(values):ui.table.setItem(row,col,W.QTableWidgetItem(value))
            ui.table.blockSignals(False);self.switching=False;self.last_mode=mode
        patrol=mode=='factory_patrol';ui.patrol_region_row.setVisible(patrol)
        for col in (1,2,3):ui.table.setColumnHidden(col,patrol)
        ui.table.setHorizontalHeaderLabels(['巡检区域' if patrol else '点名','X / m','Y / m','Z / m'])
        if patrol:self.render_status()
        else:
            ui.map_view.clear_layer('coverage');ui.map_view.coverage_signature=None

    def add_region(self,rid=None):
        rid=rid or self.ui.region_picker.currentData()
        if not rid or rid not in self.regions:self.ui.note('等待当前厂房的 MTS 区域数据');return
        ids=self.region_ids()
        if rid in ids:self.ui.note('该区域已在巡检列表中');return
        self.set_regions(ids+[rid]);self.ui.changed()

    def points(self):
        ids=self.region_ids()
        if len(ids)!=len(set(ids)) or any(rid not in self.regions for rid in ids):
            raise ValueError('请选择当前厂房中不重复的巡检区域')
        return [(rid,0.,0.,0.) for rid in ids]

    def owns_task(self):
        return bool(self.status.get('task_id') and self.status.get('state') not in
            ('IDLE','SUCCEEDED','PARTIAL','FAILED','CANCELED'))

    def stop_for_handoff(self,done):
        """A point-navigation takeover waits for the owned patrol to stop."""
        ui=self.ui
        if not self.owns_task():done();return
        if time.monotonic()-self.status_wall>2.:
            ui.note('等待厂房巡检状态恢复，再切换导航任务');return
        task_id=self.status['task_id'];revision=ui.editor_revision;mode=ui.mode.currentData();requested=time.monotonic()
        def stopped(response):
            if not response.success:ui.note(response.message);return
            ui.busy=True;timer=QtCore.QTimer(ui);deadline=time.monotonic()+12.
            def poll():
                if ui.editor_revision!=revision or ui.mode.currentData()!=mode or time.monotonic()>deadline:
                    timer.stop();timer.deleteLater();ui.busy=False;ui.note('配置变化或等待旧巡检停稳超时，请重新开始');return
                if self.status.get('task_id')!=task_id:
                    timer.stop();timer.deleteLater();ui.busy=False;ui.note('巡检任务已变化，请检查当前任务');return
                if self.status_wall>requested and self.status.get('state') in ('SUCCEEDED','PARTIAL','FAILED','CANCELED'):
                    timer.stop();timer.deleteLater();ui.busy=False;done()
            timer.timeout.connect(poll);timer.start(50)
        ui.request(self.clients['stop'],Trigger.Request(),stopped)

    def apply_config(self,on_applied=None):
        ui=self.ui
        try:
            ids=[point[0] for point in self.points()]
            if not ids:raise ValueError('请先添加巡检区域')
            if not self.configure.service_is_ready():raise ValueError('厂房巡检代理未启动，请使用 MTS 完整启动入口')
            revision=ui.editor_revision;req=ConfigurePatrol.Request();req.mode='factory_patrol';req.point_names=ids
            def applied(response):
                ui.applied=response.success and revision==ui.editor_revision;ui.note(response.message)
                if ui.applied and on_applied:on_applied()
            def paused(response):
                if not response.success:ui.note(response.message);return
                ui.request(self.configure,req,applied)
            ui.request(ui.clients['pause'],Trigger.Request(),paused)
        except ValueError as exc:ui.note(str(exc))

    def receive_status(self,msg):
        try:
            self.status=json.loads(msg.data);self.status_wall=time.monotonic()
            for event in self.status.get('reports',[]):self.add_report(event)
            if self.ui.mode.currentData()=='factory_patrol':self.render_status()
        except (ValueError,TypeError,KeyError):pass

    def render_status(self):
        data=self.status;state=data.get('state','WAITING')
        names={'IDLE':'巡检就绪','WAITING_OWNERSHIP':'正在暂停原按点导航','PLANNING':'选择区域观察位置','SENDING':'提交 MTS 校验',
            'EXECUTING':'区域巡检中','INSPECTING':'采集区域现场信息','STOPPING':'等待当前目标停止',
            'REORDERING':'根据火源调整巡检顺序','PAUSED':'巡检已暂停','SUCCEEDED':'巡检完成',
            'PARTIAL':'巡检部分完成，存在未覆盖范围','FAILED':'巡检未完成','CANCELED':'巡检已取消',
            'BLOCKED':'停止尚未确认','WAITING_DEPENDENCIES':'等待感知与导航就绪','WAITING_LOCALIZATION':'等待定位恢复',
            'WAITING_CLEARANCE':'等待通道或补看方向恢复'}
        label=names.get(state,state);reason=data.get('reason','')
        mts=self.ui.mts_status or {};goal=data.get('current_goal');mts_goal=mts.get('goal')
        recovery_names={'STOPPING_FOR_RELOCALIZATION':'定位异常，确认停稳','RELOCALIZING':'停稳后重定位中','REVALIDATING':'恢复定位，重新校验路线','OBSERVING':'调整朝向并采集覆盖证据'}
        if state in ('EXECUTING','INSPECTING','SENDING') and time.monotonic()-self.ui.mts_status_wall<2. and mts.get('state') in recovery_names:
            label=recovery_names[mts['state']];reason=mts.get('reason','')
        if (state in ('EXECUTING','SENDING') and time.monotonic()-self.ui.mts_status_wall<2.
            and goal and mts_goal and len(goal)>=2 and len(mts_goal)>=2
            and abs(goal[0]-mts_goal[0])+abs(goal[1]-mts_goal[1])<.02
            and 'localization registration unavailable' in mts.get('reason','')):
            label='定位配准异常，等待恢复';reason=mts['reason']
        self.ui.state_label.setText('任务状态：'+label);self.ui.state_label.setToolTip(reason)
        rid=data.get('active_region');name=self.regions.get(rid,{}).get('label',rid) if rid else '—'
        self.ui.target_label.setText(f"巡检区域：{name}  ·  已完成 {len(data.get('completed',[]))}  ·  剩余 {len(data.get('remaining',[]))}  ·  火源报告 {len(data.get('reports',[]))}")
        order=' → '.join(self.regions.get(rid,{}).get('label',rid) for rid in data.get('remaining',[]))
        if order:self.ui.target_label.setText(self.ui.target_label.text()+'\n接下来：'+order)
        coverage=data.get('coverage',{});self.ui.map_view.show_coverage(coverage,rid)
        self.ui.coverage_table.setRowCount(len(coverage))
        failures={entry['region_id']:entry.get('reason','') for entry in data.get('failed',[])}
        for row,(region,entry) in enumerate(coverage.items()):
            text=(f"已达标（要求 {100*entry['required_fraction']:.0f}%）" if entry.get('complete') else failures.get(region,entry.get('reason','待观察')))
            values=[self.regions.get(region,{}).get('label',region),f"{100*entry.get('coverage_fraction',0):.1f}%",str(entry.get('visits',0)),text]
            for col,value in enumerate(values):self.ui.coverage_table.setItem(row,col,W.QTableWidgetItem(value))
        if rid in coverage:
            entry=coverage[rid]
            self.ui.target_label.setText(self.ui.target_label.text()+f"\n实际覆盖：{100*entry['coverage_fraction']:.1f}%（{entry['covered_samples']}/{entry['total_samples']} 个检查采样；要求 {100*entry['required_fraction']:.0f}%）")

    def receive_event(self,msg):
        try:self.add_report(json.loads(msg.data))
        except (ValueError,TypeError,KeyError):pass

    def add_report(self,event):
        key=event.get('event_id')
        if not key or key in self.report_ids:return
        self.report_ids.add(key);self.reports.append(event)
        table=self.ui.incidents;row=table.rowCount();table.insertRow(row)
        regions='、'.join(self.regions.get(rid,{}).get('label',rid) for rid in event.get('regions',[]))
        event_time=datetime.fromtimestamp(event.get('reported_at_epoch_s',time.time()),ZoneInfo('Asia/Shanghai')).strftime('%H:%M:%S')
        p=event.get('position',[0.,0.]);values=[event_time,'发现火源',f'{regions}  ({p[0]:.2f}, {p[1]:.2f})']
        for col,value in enumerate(values):table.setItem(row,col,W.QTableWidgetItem(value))
        self.ui.note(f'火源事件：{regions} ({p[0]:.2f}, {p[1]:.2f})；已记录并更新巡检顺序')

    def export_reports(self):
        path,_=W.QFileDialog.getSaveFileName(self.ui,'导出巡检事件报告','factory_patrol_report.json','JSON (*.json)')
        if path:
            try:
                Path(path).write_text(json.dumps(dict(map_id=self.map_id,task=self.status,events=self.reports),ensure_ascii=False,indent=2)+'\n')
                self.ui.note('巡检报告已导出到 '+path)
            except OSError as exc:self.ui.note('报告导出失败：'+str(exc))

    def propose(self):
        text=self.ui.agent_instruction.text().strip()
        if not text or not self.map_id:self.ui.note('请输入巡检要求，并等待当前厂房语义就绪');return
        if not self.request_pub.get_subscription_count():self.ui.note('任务规划代理未连接');return
        self.submitted_instruction=text;self.proposal=None;self.ui.agent_confirm.setEnabled(False)
        self.request_pub.publish(String(data=json.dumps(dict(request_id='ui-'+uuid.uuid4().hex,map_id=self.map_id,instruction=text),ensure_ascii=False)))

    def receive_agent(self,msg):
        try:
            data=json.loads(msg.data);self.agent=data;state=data.get('state')
            lines=[];plan=data.get('plan') or {}
            for index,step in enumerate(plan.get('steps',[])):
                rid=step['region_id'];lines.append(f"{index+1}. 巡检{self.regions.get(rid,{}).get('label',rid)}")
            if state=='AWAITING_CONFIRMATION':
                self.proposal=(data['request_id'],data['plan_id']);lines.append('确认后执行；发现火源会调整未完成区域的顺序。')
            else:self.proposal=None
            labels={'IDLE':'等待任务','RETRIEVING':'检索厂房语义','MODELING':'正在生成计划','REVALIDATING':'复核当前地图证据',
                'AWAITING_CONFIRMATION':'请检查计划并确认','EXECUTING':'任务执行中','SUCCEEDED':'任务完成',
                'PARTIAL':'任务部分完成，请查看覆盖遗漏原因','FAILED':'任务失败','CLARIFY':'需要补充任务要求','REJECTED':'请求未通过','CANCELED':'任务已取消','BLOCKED':'停止尚未确认'}
            self.ui.agent_plan.setPlainText(labels.get(state,state or '')+'\n'+'\n'.join(lines)+'\n'+data.get('reason',''))
            self.ui.agent_confirm.setEnabled(self.proposal is not None and self.ui.agent_instruction.text().strip()==getattr(self,'submitted_instruction',''))
        except (ValueError,TypeError,KeyError):pass

    def confirm_plan(self):
        if not self.proposal:return
        proposal=self.proposal;requested=time.monotonic();ui=self.ui
        def stopped(response):
            if not response.success:ui.note(response.message);return
            timer=QtCore.QTimer(ui);deadline=time.monotonic()+12.
            def poll():
                if self.proposal!=proposal or time.monotonic()>deadline:
                    timer.stop();timer.deleteLater();ui.note('计划变化或等待停稳超时，请重新检查任务状态');return
                if self.status_wall>requested and self.status.get('state') in ('IDLE','SUCCEEDED','PARTIAL','FAILED','CANCELED','PAUSED'):
                    timer.stop();timer.deleteLater()
                    def paused(res):
                        if res.success:
                            ui.mode.setCurrentIndex(ui.mode.findData('factory_patrol'))
                            self.set_regions([s['region_id'] for s in self.agent.get('plan',{}).get('steps',[])])
                            ui.applied=True
                            self.confirm_pub.publish(String(data=json.dumps(dict(request_id=proposal[0],plan_id=proposal[1],approve=True))))
                        else:ui.note(res.message)
                    ui.request(ui.clients['pause'],Trigger.Request(),paused)
            timer.timeout.connect(poll);timer.start(50)
        ui.request(self.clients['stop'],Trigger.Request(),stopped)

    def cancel_agent(self):
        rid=self.agent.get('request_id')
        if rid:self.cancel_pub.publish(String(data=json.dumps(dict(request_id=rid))))
