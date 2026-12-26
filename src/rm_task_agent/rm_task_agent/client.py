"""Interactive ROS client: unique requests and explicit approval of displayed plans."""
import argparse
import json
import os
import select
import signal
import sys
import termios
import time
import uuid

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String


TERMINAL = {'SUCCEEDED', 'PARTIAL', 'FAILED', 'CANCELED', 'CLARIFY', 'INTERRUPTED', 'REJECTED'}
NAMES = {'east_workspace': '工作区', 'west_storage': '储物区', 'central_passage': '中央通道'}
STATES = {'RETRIEVING': '查询当前区域', 'MODELING': '等待模型计划',
          'REVALIDATING': '重新校验证据', 'AWAITING_CONFIRMATION': '等待你的确认',
          'EXECUTING': '执行中', 'CANCELING': '正在取消', 'SUCCEEDED': '任务完成',
          'FAILED': '任务失败', 'PARTIAL': '部分完成，存在未覆盖范围', 'CANCELED': '已取消', 'CLARIFY': '需要澄清',
          'INTERRUPTED': '任务中断', 'REJECTED': '请求被拒绝', 'BLOCKED': '停止尚未确认'}


def readable(value):
    return ''.join(c if c == '\n' or c.isprintable() else ' ' for c in str(value))[:4000]


def step_text(step):
    region = step.get('region_id', '?')
    action = {'return_start': '返回采集的起点', 'go_object': '前往物体周边安全点'}.get(step.get('action'), '前往')
    return f'{action} {NAMES.get(region, region)} [{region}]'


class TaskClient(Node):
    def __init__(self, instruction=None, history=None, cancel=None,
                 map_id='custom_room_v1', output=print, before_prompt=lambda: None):
        super().__init__('task_cli_'+uuid.uuid4().hex[:8])
        self.mode = 'history' if history else 'cancel' if cancel else 'request'
        self.rid = history or cancel or 'cli-'+uuid.uuid4().hex
        self.qid = 'history-'+uuid.uuid4().hex
        self.instruction, self.map_id = instruction, map_id
        self.output, self.before_prompt = output, before_prompt
        self.sent, self.ack, self.stopping, self.done = False, False, False, False
        self.pending_plan, self.last_display, self.result_state = None, None, None
        self.confirmed_plan = None
        self.exit_code, self.stop_deadline = 2, None
        self.connect_deadline = time.monotonic()+10.
        self.deadline = self.connect_deadline
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status_sub = self.create_subscription(String, '/task_agent/status', self.status, qos)
        self.history_sub = self.create_subscription(String, '/task_agent/history/answer', self.history_answer, 10)
        self.pubs = {name: self.create_publisher(String, '/task_agent/'+name, 10)
                     for name in ('request', 'confirm', 'cancel', 'history/query')}
        self.create_timer(.1, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.say(f'ROS 域：{os.environ.get("ROS_DOMAIN_ID", "0")}；任务编号：{self.rid}')
        self.say('等待任务代理连接……')

    def say(self, text):
        self.output(readable(text))

    def send(self, channel, data):
        self.pubs[channel].publish(String(data=json.dumps(data, ensure_ascii=False)))

    def finish(self, state, code, text):
        self.pending_plan = None
        self.result_state, self.exit_code, self.done = state, code, True
        self.say(text)

    def tick(self):
        if self.done:
            return
        now = time.monotonic()
        if not self.sent:
            channel = 'history/query' if self.mode == 'history' else self.mode
            counts = [self.pubs[channel].get_subscription_count()]
            publishers = self.count_publishers('/task_agent/status')
            if self.mode != 'history':
                counts.append(self.pubs['cancel'].get_subscription_count())
            if publishers > 1:
                self.finish('DISCONNECTED', 2, '检测到多个任务状态发布者，请只保留一份 task_stack。未提交请求。')
            elif publishers == 1 and all(count >= 1 for count in counts):
                self.sent = True
                self.deadline = now+(8. if self.mode == 'request' else 12.)
                if self.mode == 'request':
                    self.send('request', dict(request_id=self.rid, map_id=self.map_id, instruction=self.instruction))
                    self.say('已提交：'+self.instruction)
                elif self.mode == 'history':
                    self.send('history/query', dict(query_id=self.qid, task_id=self.rid))
                else:
                    self.request_cancel()
            elif now > self.connect_deadline:
                self.finish('DISCONNECTED', 2, '10 秒内未连接任务代理。请检查 task_stack 和 ROS_DOMAIN_ID；未提交请求。')
            return
        if self.stopping:
            if now > self.stop_deadline:
                self.finish('UNCONFIRMED', 3, '未收到任务终止回执，不能确认机器人已停止。请检查任务状态和 Nav2。')
            return
        if now > self.deadline:
            if self.mode == 'history':
                self.finish('TIMEOUT', 2, '历史查询超时。')
            else:
                self.say('等待回执或当前阶段超时；请求取消，不重复提交任务。')
                self.request_cancel()

    def status(self, msg):
        if self.done or self.mode == 'history' or not self.sent:
            return
        try:
            data = json.loads(msg.data)
            if not isinstance(data, dict) or data.get('request_id') != self.rid:
                return
            state = data.get('state')
            if not isinstance(state, str):
                return
            first_ack = not self.ack
            self.ack = True
            signature = (state, data.get('step_index'), data.get('reason'))
            changed = signature != self.last_display
            if changed:
                self.last_display = signature
                count = len(data.get('completed') or [])
                self.say(f'{STATES.get(state, state)}；已完成 {count} 步。{data.get("reason", "")}')
            if state in TERMINAL:
                # REJECTED can also mean a late cancellation missed an already
                # completed task. Do not infer a confirmed stop from that reply.
                if self.stopping and state == 'REJECTED':
                    return
                code = 0 if state == 'SUCCEEDED' else 1 if state in ('CANCELED', 'CLARIFY') else 2
                self.finish(state, code, '结束。查询记录：ros2 run rm_task_agent task_cli --history '+self.rid)
                return
            if state == 'BLOCKED':
                self.finish(state, 3, '执行器尚未确认停止，任务保持锁定；请检查 Nav2。')
                return
            if self.stopping:
                # A cancel may overtake a request on another ROS topic.
                if first_ack:
                    self.send('cancel', dict(request_id=self.rid))
                return
            if state == 'AWAITING_CONFIRMATION':
                pid = data.get('plan_id')
                plan = data.get('plan') or {}
                if pid == self.confirmed_plan and pid is not None:
                    return
                if not isinstance(pid, str) or not pid or not plan.get('steps'):
                    self.say('计划缺少必要字段，取消任务。')
                    self.request_cancel()
                    return
                if self.pending_plan == pid:
                    return
                self.pending_plan = pid
                self.deadline = time.monotonic()+60.
                self.before_prompt()
                self.say('计划：'+str(plan.get('message', '')))
                for i, step in enumerate(plan['steps'], 1):
                    self.say(f'  {i}. {step_text(step)}；证据：{step.get("evidence_id", "?")}')
                self.say('60 秒内输入 yes 或 确认 后回车执行；输入 n 或 取消 放弃。确认后机器人会运动。')
            elif changed:
                self.pending_plan = None
                self.deadline = time.monotonic()+(210. if state == 'EXECUTING' else 45.)
        except (ValueError, TypeError, KeyError, AttributeError):
            self.say('忽略无法解析的状态消息。')

    def accept_input(self, line):
        if self.done:
            return
        choice = line.strip().casefold()
        if choice in ('n', 'no', '取消', 'cancel', 'q'):
            self.request_cancel()
        elif self.pending_plan and choice in ('yes', '确认'):
            if time.monotonic() >= self.deadline:
                self.say('本地确认期限已过，取消本次任务。')
                self.request_cancel()
                return
            pid, self.pending_plan = self.pending_plan, None
            self.confirmed_plan = pid
            self.deadline = time.monotonic()+15.
            self.send('confirm', dict(request_id=self.rid, plan_id=pid, approve=True))
            self.say('已确认当前计划。执行中可输入取消，或按 Ctrl+C 请求取消。')
        elif self.pending_plan:
            self.say('请输入 yes / 确认，或 n / 取消。')
        elif choice:
            self.say('当前没有待确认计划。')

    def request_cancel(self):
        if self.done or self.stopping:
            return
        if not self.sent:
            self.finish('CANCELED', 1, '已退出；尚未提交任务。')
            return
        self.stopping, self.pending_plan = True, None
        self.stop_deadline = time.monotonic()+12.
        self.send('cancel', dict(request_id=self.rid))
        self.say('已请求取消，等待任务代理确认终止……')

    def history_answer(self, msg):
        if self.done or self.mode != 'history' or not self.sent:
            return
        try:
            data = json.loads(msg.data)
            if data.get('query_id') != self.qid:
                return
            if not data.get('ok'):
                self.finish('FAILED', 2, '查询失败：'+str(data.get('reason', '')))
                return
            self.say(data.get('answer', ''))
            for i, item in enumerate(data.get('completed', []), 1):
                self.say(f'  已完成 {i}. {step_text(item["step"])}；结果：{item.get("result")}')
            self.finish(data.get('state'), 0, '以上来自任务日志。')
        except (ValueError, TypeError, KeyError, AttributeError):
            self.finish('FAILED', 2, '历史响应格式异常。')


def main(argv=None):
    parser = argparse.ArgumentParser(description='中文任务终端：展示计划并经人工确认后执行。')
    parser.add_argument('instruction', nargs='?', help='例如：先去工作区，再去储物区')
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--history', metavar='TASK_ID', help='查询已知任务的实际记录')
    mode.add_argument('--cancel', metavar='TASK_ID', help='请求取消指定任务并等待回执')
    parser.add_argument('--map-id', default='custom_room_v1')
    args = parser.parse_args(argv)
    if args.instruction and (args.history or args.cancel):
        parser.error('任务文字与 --history / --cancel 不能同时使用')
    if not (args.history or args.cancel):
        if not sys.stdin.isatty():
            parser.error('执行任务需要交互终端，以便阅读计划后确认')
        if not args.instruction:
            try:
                args.instruction = input('请输入导航任务：').strip()
            except (EOFError, KeyboardInterrupt):
                return 1
        if not args.instruction or len(args.instruction) > 1000:
            parser.error('任务文字需要 1 到 1000 个字符')
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    interrupts = []
    previous = signal.signal(signal.SIGINT, lambda *_: interrupts.append(True))
    node = TaskClient(args.instruction, args.history, args.cancel, args.map_id,
                      output=lambda text: print(text, flush=True),
                      before_prompt=lambda: termios.tcflush(sys.stdin, termios.TCIFLUSH))
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=.1)
            if interrupts:
                interrupts.clear()
                if node.stopping or node.mode == 'history':
                    node.finish('UNCONFIRMED', 3, '已退出；退出客户端不代表机器人已停止。')
                else:
                    node.request_cancel()
            if node.mode == 'request' and not node.done and select.select([sys.stdin], [], [], 0)[0]:
                line = sys.stdin.readline()
                if line:
                    node.accept_input(line)
                else:
                    node.request_cancel()
        return node.exit_code
    finally:
        signal.signal(signal.SIGINT, previous)
        node.destroy_node()
        rclpy.shutdown()
