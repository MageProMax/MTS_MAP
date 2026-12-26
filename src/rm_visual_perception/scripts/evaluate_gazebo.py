#!/usr/bin/env python3
"""Read-only geometric diagnostic. Simulator state is NEVER fed to perception.

Only existing static cafe_table box geometry is labelled here. Surface distance
is a geometric proxy, NOT an independent absolute pose/recognition accuracy score.
"""
import argparse
import json
import math
import time
import xml.etree.ElementTree as ET
from collections import Counter
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from std_msgs.msg import String
from gazebo_msgs.msg import ModelStates
from rm_visual_perception.core import transform_point
from rm_visual_perception.evaluation import distribution


def table_boxes(world):
    models = {}
    for model in ET.parse(world).getroot().find('world').findall('model'):
        name = model.attrib['name']
        if not name.startswith('cafe_table'): continue
        boxes = []
        for link in model.findall('link'):
            lp = list(map(float, link.findtext('pose', '0 0 0 0 0 0').split()))
            for collision in link.findall('collision'):
                box = collision.find('geometry/box/size')
                if box is None: continue
                cp = list(map(float, collision.findtext('pose', '0 0 0 0 0 0').split()))
                if any(abs(x)>1e-6 for x in lp[3:]+cp[3:]):
                    raise ValueError('rotated local box geometry not supported by this evaluator')
                boxes.append((np.array(lp[:3])+cp[:3], np.array(list(map(float, box.text.split())))/2))
        if boxes: models[name] = boxes
    if not models: raise ValueError('no labelled table box geometry')
    return models


def surface_distance(point, boxes):
    distances = []
    for center, half in boxes:
        residual = np.abs(point-center)-half
        distances.append(float(np.linalg.norm(np.maximum(residual, 0))) if np.any(residual>0)
                         else float(-np.max(residual)))
    return min(distances)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--world', required=True)
    parser.add_argument('--seconds', type=float, default=30.)
    parser.add_argument('--output', required=True)
    args = parser.parse_args()
    boxes = table_boxes(args.world)
    rclpy.init()
    node = Node('visual_evaluation_only', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    cache, records, unavailable = {}, [], []
    now = lambda:node.get_clock().now().nanoseconds/1e9
    node.create_subscription(String, '/semantic_sim/ground_truth',
                             lambda m:cache.update(truth=json.loads(m.data)), qos)
    node.create_subscription(ModelStates, '/gazebo/model_states',
                             lambda m:cache.update(states=m, states_at=now()), qos_profile_sensor_data)

    def observation(msg):
        data = json.loads(msg.data)
        if data.get('status') != 'ok':
            unavailable.append(data.get('reason') or data.get('status')); return
        record = dict(stamp=data['stamp'], detector=data['detector'], model_sha256=data.get('model_sha256'),
            detections_2d=data.get('detections_2d', []), entity_count=len(data['entities']),
            inference_ms=data.get('inference_ms'), processing_ms=data.get('processing_ms'),
            receipt_age_ros_s=now()-(data['stamp']['sec']+data['stamp']['nanosec']/1e9), geometry=[])
        truth, states = cache.get('truth'), cache.get('states')
        if truth and states:
            ts = truth['stamp']['sec']+truth['stamp']['nanosec']/1e9
            alignment = truth.get('alignment', {})
            if alignment.get('valid') and 0 <= now()-ts < 2. and 0 <= now()-cache['states_at'] < .25:
                tx, ty = alignment['translation_xy']; angle = alignment['yaw']
                c, s = math.cos(angle), math.sin(angle)
                for entity in data['entities']:
                    if entity['label'] != 'dining table': continue
                    x, y, z = entity['pose']['position']
                    world_point = np.array([c*(x-tx)+s*(y-ty), -s*(x-tx)+c*(y-ty), z])
                    candidates = []
                    for name, geometry in boxes.items():
                        if name not in states.name: continue
                        idx = states.name.index(name)
                        pose, twist = states.pose[idx], states.twist[idx]
                        if sum(abs(getattr(v, axis)) for v in (twist.linear, twist.angular) for axis in 'xyz')>.01: continue
                        p, q = pose.position, pose.orientation
                        local = transform_point(world_point-[p.x,p.y,p.z], [0,0,0], [-q.x,-q.y,-q.z,q.w])
                        candidates.append((surface_distance(np.array(local), geometry), name))
                    if candidates:
                        distance, name = min(candidates)
                        record['geometry'].append(dict(entity_id=entity['id'], nearest_same_class_model=name,
                            surface_distance_proxy_m=distance, association='nearest_static_same_class_surface'))
        records.append(record)

    node.create_subscription(String, '/semantic_vision/observations', observation, qos)
    deadline = time.monotonic()+args.seconds
    try:
        while time.monotonic()<deadline: rclpy.spin_once(node, timeout_sec=.1)
    finally:
        node.destroy_node(); rclpy.shutdown()
    errors = [g['surface_distance_proxy_m'] for r in records for g in r['geometry']]
    report = dict(successful_frames=len(records), unavailable_messages=len(unavailable),
        unavailable_reasons=dict(Counter(unavailable)),
        detections_2d=sum(len(r['detections_2d']) for r in records),
        projected_entities=sum(r['entity_count'] for r in records),
        inference_ms=distribution([r['inference_ms'] for r in records if r['inference_ms'] is not None]),
        processing_ms=distribution([r['processing_ms'] for r in records if r['processing_ms'] is not None]),
        receipt_age_ros_s=distribution([r['receipt_age_ros_s'] for r in records]),
        table_surface_distance_proxy_m=distribution(errors),
        precision=None, recall=None,
        limits=['No visibility-labelled 2D boxes: live precision/recall NOT measured.',
                'Only static cafe_table box geometry is labelled; other classes NOT evaluated.',
                'Nearest same-class association and world/map calibration can bias surface distance.',
                'ModelStates has no source stamp: uses recent receipt and stationary models only.',
                'Zero geometry samples means NOT measured, never zero position error.'], records=records)
    with open(args.output, 'x') as stream: json.dump(report, stream, ensure_ascii=False, indent=2, allow_nan=False)
    print(json.dumps({k:v for k,v in report.items() if k!='records'}, ensure_ascii=False, indent=2))


if __name__ == '__main__': main()
