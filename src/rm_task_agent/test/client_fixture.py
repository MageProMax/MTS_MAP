#!/usr/bin/python3
"""Real client/agent/memory/executor; injected model and fake Nav2, no cloud."""
import importlib.util
import json
import os
import pty
import select
import signal
import subprocess
import time
from pathlib import Path

import rclpy
from rclpy.executors import SingleThreadedExecutor
from std_msgs.msg import String
from rm_task_agent.client import TaskClient
from rm_task_agent.node import TaskAgent
from rm_semantic_memory.node import MemoryNode
from rm_semantic_navigation.node import SemanticNavigation

spec = importlib.util.spec_from_file_location('agent_fixture', Path(__file__).with_name('ros_fixture.py'))
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


def main():
    rclpy.init(args=['--ros-args', '-p', 'require_motion_guard:=false', '-p', 'require_risk_layer:=false', '-p', 'require_alignment_quality:=false', '-p', 'db_path:=":memory:"', '-p', 'task_db_path:=":memory:"'])
    fixture, memory, navigator = module.module.Fixture(), MemoryNode(), SemanticNavigation()
    fixture.truth = module.CatalogPublisher(fixture.truth)
    fixture.x, fixture.y = 2., 2.
    agent = TaskAgent(backend=module.ModelDouble())
    executor = SingleThreadedExecutor()
    nodes = [fixture, memory, navigator, agent]
    for node in nodes:
        executor.add_node(node)
    # Monitoring/recording clients are legitimate extra subscribers.
    fixture.create_subscription(String, '/task_agent/request', lambda _: None, 10)

    def wait(predicate, timeout=15.):
        end = time.monotonic()+timeout
        while time.monotonic() < end:
            executor.spin_once(timeout_sec=.02)
            if predicate():
                return
        raise AssertionError('client fixture timeout')

    def client(**kwargs):
        output = []
        cli = TaskClient(output=output.append, **kwargs)
        executor.add_node(cli)
        nodes.append(cli)
        return cli, output

    try:
        wait(lambda: memory.received > 5 and navigator.grid is not None and navigator.planner.server_is_ready())
        cli, output = client(instruction='先去工作区，再去储物区，最后返回起点')
        wait(lambda: cli.pending_plan is not None)
        assert fixture.nav_calls == 0
        pid = cli.pending_plan
        cli.status(String(data=json.dumps(dict(request_id='unrelated', state='SUCCEEDED'))))
        assert not cli.done
        cli.accept_input('yes')
        cli.status(String(data=json.dumps(dict(request_id=cli.rid, state='AWAITING_CONFIRMATION',
                   plan_id=pid, plan=agent.job['plan'], completed=[], step_index=0))))
        assert cli.pending_plan is None
        cli.accept_input('yes')
        wait(lambda: cli.done)
        assert cli.exit_code == 0 and fixture.nav_calls == 3
        assert len(agent.journal.get(cli.rid)['completed']) == 3
        print('PASS unique request + displayed plan + exact one-time approval + three-step progress', flush=True)

        history, lines = client(history=cli.rid)
        wait(lambda: history.done)
        assert history.exit_code == 0 and any('已完成 3.' in line for line in lines)
        unknown, _ = client(history='unknown-task')
        wait(lambda: unknown.done)
        assert unknown.exit_code == 2
        print('PASS history reads actual completed steps; unknown task rejected', flush=True)

        declined, _ = client(instruction='去工作区')
        wait(lambda: declined.pending_plan is not None)
        assert declined.rid != cli.rid
        declined.accept_input('n')
        wait(lambda: declined.done)
        assert declined.result_state == 'CANCELED' and fixture.nav_calls == 3
        print('PASS declining plan produces no motion and waits for cancellation result', flush=True)

        expired, _ = client(instruction='去工作区')
        wait(lambda: expired.pending_plan is not None)
        expired.deadline = time.monotonic()-.1
        expired.accept_input('yes')
        wait(lambda: expired.done)
        assert expired.result_state == 'CANCELED' and fixture.nav_calls == 3
        print('PASS expired approval cannot confirm a stale plan', flush=True)

        fixture.mode = 'hold'
        active, _ = client(instruction='去工作区')
        wait(lambda: active.pending_plan is not None)
        active.accept_input('确认')
        wait(lambda: fixture.nav_calls == 4)
        cancel, _ = client(cancel=active.rid)
        wait(lambda: cancel.done and active.done)
        assert active.result_state == cancel.result_state == 'CANCELED'
        assert navigator.task is None and agent.job is None
        print('PASS independent cancel command stops owned active goal and observes terminal result', flush=True)

        stalled, lines = client(history='unused')
        stalled.sent = True
        stalled.deadline = time.monotonic()-.1
        wait(lambda: stalled.done)
        assert stalled.result_state == 'TIMEOUT'
        uncertain, lines = client(instruction='unused')
        uncertain.sent = uncertain.stopping = True
        uncertain.stop_deadline = time.monotonic()-.1
        wait(lambda: uncertain.done)
        assert uncertain.result_state == 'UNCONFIRMED' and uncertain.exit_code == 3
        print('PASS absent replies time out; missing stop confirmation never reports stopped', flush=True)

        # Exercise the actual installed-style executable and terminal input,
        # including SIGINT while rclpy remains alive to forward cancellation.
        for interrupt in (False, True):
            fixture.mode = 'hold' if interrupt else 'success'
            count = fixture.nav_calls
            master, slave = pty.openpty()
            process = subprocess.Popen(['/usr/bin/python3', str(Path(__file__).resolve().parents[1]/'scripts/task_cli'),
                                        '去工作区'], stdin=slave, stdout=slave, stderr=slave,
                                       start_new_session=True)
            os.close(slave)
            captured = bytearray()

            def saw_prompt():
                if select.select([master], [], [], 0)[0]:
                    captured.extend(os.read(master, 65536))
                return '60 秒内输入 yes'.encode() in captured

            try:
                wait(saw_prompt)
                assert fixture.nav_calls == count
                os.write(master, b'yes\n')
                if interrupt:
                    wait(lambda: fixture.nav_calls == count+1)
                    process.send_signal(signal.SIGINT)
                wait(lambda: process.poll() is not None)
                assert process.returncode == (1 if interrupt else 0), captured.decode(errors='replace')
                assert fixture.nav_calls == count+(1 if interrupt else 3)
                assert agent.job is None and navigator.task is None
            finally:
                if process.poll() is None:
                    process.terminate()
                    process.wait(timeout=5.)
                os.close(master)
        print('PASS actual terminal executable: yes executes; Ctrl+C forwards cancellation and waits for stop', flush=True)
        print('ALL CLIENT CHECKS PASSED; injected provider/Nav2, no live API or Gazebo movement', flush=True)
    finally:
        executor.shutdown()
        agent.worker.shutdown(wait=True, cancel_futures=True)
        for node in reversed(nodes):
            node.destroy_node()
        agent.journal.db.close()
        memory.store.close()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
