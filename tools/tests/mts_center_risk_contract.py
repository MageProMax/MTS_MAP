#!/usr/bin/python3
"""Actual MTS/risk nodes, synthetic camera observations, no robot motion.

Verifies identical center-space constraints and expiration, independently of
the real-image Gazebo evaluation. Run in an isolated ROS domain.
"""
import json
from pathlib import Path
import sys
import tempfile
import time
import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import QoSProfile,DurabilityPolicy
from nav_msgs.msg import OccupancyGrid
from std_msgs.msg import String
from rm_mts_map.bundle import write_bundle
from rm_mts_map.node import MTSNode
from rm_semantic_navigation.risk_node import SemanticRisk
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'src/rm_mts_map/test'))
from test_mts_map import fixture


def main():
    model=fixture();report={}
    with tempfile.TemporaryDirectory(prefix='mts_center_contract_') as folder:
        bundle=Path(folder)/'bundle';write_bundle(model,{'pcd_sha256':'a'*64},bundle)
        # Node constructors read parameters supplied through normal ROS args.
        # Scope CLI arguments by node name to configure each real node.
        rclpy.init(args=['--ros-args','-p','mts_map:bundle:='+str(bundle),
            '-p','mts_map:state_path:='+str(Path(folder)/'closures.json'),
            '-p','mts_map:enable_online_semantics:=true','-p','semantic_risk:map_id:=test_map',
            '-p','semantic_risk:scene_topic:=/mts_map/scene',
            '-p','semantic_risk:mts_bundle:='+str(bundle),'-p','semantic_risk:padding_m:=0.2',
            '-p','semantic_risk:soft_margin_m:=0.35'])
        mts=MTSNode();risk=SemanticRisk();node=rclpy.create_node('center_contract_fixture')
        executor=SingleThreadedExecutor()
        for n in (mts,risk,node):executor.add_node(n)
        qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        maps=node.create_publisher(OccupancyGrid,'/map',qos)
        vision=node.create_publisher(String,'/semantic_vision/observations',10)
        latest={};node.create_subscription(OccupancyGrid,'/semantic_risk/grid',lambda m:latest.update(grid=m),qos)
        node.create_subscription(String,'/semantic_risk/status',lambda m:latest.update(status=json.loads(m.data)),qos)
        msg=OccupancyGrid();msg.header.frame_id='map';msg.info.width=model.grid.width;msg.info.height=model.grid.height
        msg.info.resolution=model.grid.resolution;msg.info.origin.orientation.w=1.;msg.data=model.grid.data.ravel().tolist()
        maps.publish(msg)
        label=[None];emit=[True]
        def images():
            if not emit[0]:return
            stamp=node.get_clock().now().to_msg();now=stamp.sec+stamp.nanosec*1e-9
            entities=[] if label[0] is None else [dict(id='raw_frame',label=label[0],source='rgbd_visual_observation',
                pose={'position':[2.,2.,.5]},observed_at=now,ttl_s=1.,visible=True)]
            vision.publish(String(data=json.dumps(dict(source='rgbd_visual_observation',map_id='test_map',
                frame_id='map',status='ok',stamp={'sec':stamp.sec,'nanosec':stamp.nanosec},entities=entities))))
        timer=node.create_timer(.05,images)
        def spin(seconds):
            end=time.monotonic()+seconds
            while time.monotonic()<end:executor.spin_once(timeout_sec=.02)
        def until(predicate,timeout=10.):
            end=time.monotonic()+timeout
            while not predicate():
                assert time.monotonic()<end,'timeout '+str(latest.get('status'))
                executor.spin_once(timeout_sec=.02)
        def data():return np.asarray(latest['grid'].data).reshape(model.grid.data.shape)==100
        try:
            until(lambda:latest.get('status',{}).get('ready') and 'grid' in latest)
            np.testing.assert_array_equal(data(),~model.mask);report['static_mask_matches_mts']=True
            values=np.asarray(latest['grid'].data)
            assert ((values>0)&(values<100)).any()
            report['soft_margin_does_not_expand_hard_mask']=True
            label[0]='person';until(lambda:bool(mts.online.active(mts.now())))
            spin(.4);dynamic=mts.online.blocked_mask(mts.now())
            assert not (dynamic & ~data()).any();report['dynamic_mask_covers_mts']=True
            label[0]=None;spin(1.5)
            np.testing.assert_array_equal(data(),~model.mask);report['person_expires_without_ghost']=True
            label[0]='fire';until(lambda:bool(mts.online.active(mts.now())))
            spin(.3);observed=mts.online.active(mts.now())[0]['observed_at']
            label[0]=None;spin(1.5)
            record=mts.online.active(mts.now())[0]
            assert record['observed_at']==observed and not record['visible']
            assert not (mts.online.blocked_mask(mts.now()) & ~data()).any()
            report['fire_latches_without_renewing_visual_time']=True
            emit[0]=False;until(lambda:not latest.get('status',{}).get('ready'))
            report['camera_loss_invalidates_risk']=True
            print('PASS '+json.dumps(report),flush=True)
        finally:
            executor.shutdown()
            for n in (node,risk,mts):n.destroy_node()
            rclpy.try_shutdown()
            path=Path('artifacts/mts_online/center_risk_contract.json');path.parent.mkdir(parents=True,exist_ok=True)
            path.write_text(json.dumps(report,indent=2)+'\n')


if __name__=='__main__':main()
