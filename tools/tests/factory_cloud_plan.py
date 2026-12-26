#!/usr/bin/python3
"""Actual cloud plan through the Qt/task-agent/memory interfaces; no confirmation.

Attach to the isolated live factory test. Existing patrol keeps its ownership;
the displayed plan is canceled without submitting navigation goals.
"""
import argparse
import importlib.util
import json
import os
from pathlib import Path
import signal
import subprocess
import time
from PyQt5 import QtWidgets as W
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile,DurabilityPolicy
from std_msgs.msg import String
from rm_task_agent.private_env import load_private_env
ROOT=Path(__file__).resolve().parents[2]


def main():
    assert os.environ.get('ROS_DOMAIN_ID') not in (None,'','0')
    private=load_private_env(ROOT/'.env');assert private.get('DEEPSEEK_API_KEY'),'local private key unavailable'
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,default=ROOT/'artifacts/factory_perception/cloud_plan')
    out=parser.parse_args().output.resolve();out.mkdir(parents=True,exist_ok=True)
    rclpy.init();app=W.QApplication([]);node=Node('factory_cloud_plan_acceptance',parameter_overrides=[Parameter('use_sim_time',value=True)])
    assert 'task_agent' not in node.get_node_names(),'test requires no existing cloud task-agent node'
    spec=importlib.util.spec_from_file_location('factory_cloud_ui',ROOT/'src/rm_bnrobot_function/src/nav_client_ui.py')
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module);ui=module.NavigationConsole(node);ui.show()
    memory=[{}]
    node.create_subscription(String,'/semantic_memory/status',lambda m:memory.__setitem__(0,json.loads(m.data)),
        QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
    log=(out/'node.log').open('w');process=subprocess.Popen(['ros2','run','rm_task_agent','task_agent_node','--ros-args',
        '-p','use_sim_time:=true','-p','execution_backend:=factory_patrol','-p','map_id:=map_fire_factory_v3',
        '-p','task_db_path:='+str(out/'agent.sqlite3')],env=dict(os.environ,**private),stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
    report=dict(passed=False,scope='actual DeepSeek HTTPS plan, real live factory memory and Qt; no navigation confirmation or motion from this test')
    def pump(seconds=.1):
        end=time.monotonic()+seconds
        while time.monotonic()<end:app.processEvents();time.sleep(.005)
        assert process.poll() is None,'task agent exited'
    def until(predicate,seconds):
        deadline=time.monotonic()+seconds
        while not predicate() and time.monotonic()<deadline:pump()
        assert predicate(),ui.agent_plan.toPlainText()
    try:
        until(lambda:ui.factory.map_id and ui.factory.request_pub.get_subscription_count() and ui.factory.status.get('task_id'),20)
        until(lambda:node.get_clock().now().nanoseconds>0,10)
        pump(2.)
        until(lambda:memory[0].get('last_error') is None and
            0<=node.get_clock().now().nanoseconds*1e-9-memory[0].get('last_snapshot_by_map',{}).get('map_fire_factory_v3',-1e9)<.6,20)
        original_task=ui.factory.status['task_id'];ui.agent_instruction.setText('先巡检中央物流交叉口，再巡检西侧转运通道')
        until(lambda:ui.agent_propose.isEnabled(),5);ui.agent_propose.click()
        until(lambda:ui.factory.agent.get('state') in ('AWAITING_CONFIRMATION','FAILED','CLARIFY'),45)
        data=ui.factory.agent;assert data['state']=='AWAITING_CONFIRMATION',data
        assert [(s['action'],s['region_id']) for s in data['plan']['steps']]==[
            ('go_region','central_junction'),('go_region','west_transfer_aisle')],data
        assert ui.agent_confirm.isEnabled() and ui.factory.status['task_id']==original_task
        ui.grab().save(str(out/'reviewed_plan.png'));report['proposal']=data
        ui.factory.cancel_agent();until(lambda:ui.factory.agent.get('state')=='CANCELED',8)
        assert ui.factory.status['task_id']==original_task
        report.update(passed=True,existing_patrol_unchanged=True,model='deepseek-flash')
    finally:
        report['final_status']=ui.factory.agent
        (out/'result.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
        ui.close()
        if process.poll() is None:os.killpg(process.pid,signal.SIGINT)
        try:process.wait(timeout=6)
        except subprocess.TimeoutExpired:os.killpg(process.pid,signal.SIGKILL);process.wait()
        log.close();node.destroy_node();rclpy.try_shutdown()
    print(json.dumps(report,ensure_ascii=False,indent=2),flush=True)


if __name__=='__main__':main()
