"""Offline descriptive checks on frozen simulator artifacts, not a live benchmark.
Uses existing boxes and depth. Does not run a detector or contact any service.
"""
from collections import Counter
from contextlib import closing
import json
import math
from pathlib import Path
import sqlite3

import numpy as np

from rm_mts_map.metric import file_hash
from rm_visual_perception.core import project_bbox
from rm_visual_perception.evaluation import match_frame

ROOT = Path(__file__).resolve().parents[2]
DATA = ROOT / 'artifacts/factory_perception'
FACTORY = ROOT / 'src/rm_bnrobot_nav/maps/map_fire'
RUNS = ['coverage_receiving_v3', 'coverage_receiving_v4', 'fire_coverage_live_v5',
        'fire_coverage_20261103_fixed', 'fire_sightlines_20261220']


def read(path):
    return json.loads(path.read_text())


def survey_summary(folder, centers):
    result = read(folder / 'result.json')
    final = result['latest']['factory']
    events = {}
    with closing(sqlite3.connect((folder / 'patrol.sqlite3').as_uri() +
                                 '?mode=ro&immutable=1', uri=True)) as db:
        for body, in db.execute('SELECT body FROM events WHERE task_id=? ORDER BY id',
                                (final['task_id'],)):
            event = json.loads(body)
            if event.get('type') != 'REGION_COVERAGE_FINISHED':
                continue
            a = event['coverage']
            region = a['region_id']
            assert region not in events
            hits = np.isfinite(np.array(a['observed_at'], float))
            targets = np.array(a['targets'])
            total, covered = a['total_samples'], a['covered_samples']
            assert len(hits) == total and hits.sum() == covered
            assert a['heights_m'] == [.25, 1.]
            assert np.array_equal(targets[::2, :2], targets[1::2, :2])
            assert np.all(targets[::2, 2] == .25) and np.all(targets[1::2, 2] == 1.)
            both = int(hits.reshape(-1, 2).all(axis=1).sum())
            assert both == sum(cell['covered'] for cell in a['cells'])
            visits = a['visit_history']
            gains = [v['newly_covered'] for v in visits]
            counts = [v['covered_samples'] for v in visits]
            last_count = final['coverage'][region]['covered_samples']
            assert final['coverage'][region]['total_samples'] == total and last_count >= covered
            events[region] = dict(samples=total, at_region_finish=covered, at_last_snapshot=last_count,
                low_hits=int(hits[::2].sum()), high_hits=int(hits[1::2].sum()),
                both_heights_cells=both, total_cells=total//2, attempts=len(gains), zero=gains.count(0),
                gain_at_most_two=sum(g <= 2 for g in gains), unsuccessful=sum(not x['successful'] for x in visits),
                gains=gains, cumulative=counts,
                endpoint_predictions=[v.get('expected_unobserved_samples') for v in visits])
    reports = []
    for r in result.get('reports', []):
        pos = r['position']
        key = min(centers, key=lambda k: math.dist(pos, centers[k]))
        reports.append(dict(track=r['track_id'], nearest_center=key, xy=pos,
                            distance_m=round(math.dist(pos, centers[key]), 4)))
    return dict(last_state=final['state'], script_passed=result.get('passed'),
                max_pose_difference_m=result.get('max_pose_error_m'), reported_tracks=reports,
                regions_with_finish_event=events)


def projection_check(pred, frame, depth):
    # Mirrors geometry gates in rm_visual_perception/node.py lines 185–218.
    k = np.array(frame['intrinsics'])
    box = pred['bbox_xywh']
    point, _ = project_bbox(depth, pred.get('depth_bbox_xywh', box), k)
    w, h = box[2] * point[2]/k[0, 0], box[3] * point[2]/k[1, 1]
    if pred['label'] == 'person' and not (.25 <= w <= 1.4 and .8 <= h <= 2.8):
        raise ValueError('person dimensions')
    if pred['label'] == 'goods' and not (.18 <= w <= 1.8 and .16 <= h <= 1.8):
        raise ValueError('goods dimensions')
    if pred['label'] == 'fire':
        ray = np.array(frame['optical_to_world_rotation']) @ np.linalg.solve(k, [*pred['base_pixel'], 1.])
        t = np.array(frame['camera_world_translation'])
        if ray[2] >= -.02 or not .15 < -t[2]/ray[2] < 10.:
            raise ValueError('fire ray')
        return (t - t[2]/ray[2]*ray)[:2]


def vision_summary(centers):
    dataset = DATA / 'dataset_v1'
    report = read(DATA / 'evaluation_v1.json')
    assert file_hash(dataset / 'manifest.json') == report['dataset_manifest_sha256']
    assert report['model_sha256'] == file_hash(ROOT / 'src/rm_visual_perception/models/factory_six_class_v1.pt')
    frames = read(dataset / 'manifest.json')['frames']
    tests = {f['image']: f for f in frames if f['split'] == 'test'}
    assert len(tests) == len(report['test_records'])
    hashes = {s: {file_hash(dataset / f['image']) for f in frames if f['split'] == s}
              for s in ('train', 'test', 'val')}
    assert not (hashes['train'] & hashes['test'] or hashes['test'] & hashes['val'] or
                hashes['train'] & hashes['val'])
    train_ids = {(a['label'], a['geometry_id']) for f in frames if f['split'] == 'train'
                 for a in f['annotations']}
    test_ids = [(a['label'], a['geometry_id']) for f in tests.values() for a in f['annotations']]
    matched, passed, rejected, errors = Counter(), Counter(), Counter(), []
    for r in report['test_records']:
        f = tests.pop(r['image'])
        assert f['annotations'] == r['annotations']
        depth = np.load(dataset / f['depth_npy'], allow_pickle=False)
        for pi, gi, _ in match_frame(r['predictions'], r['annotations'], .5)[0]:
            pred = r['predictions'][pi]
            label = pred['label']
            matched[label] += 1
            try:
                estimated = projection_check(pred, f, depth)
            except ValueError as exc:
                rejected[label + ' / ' + str(exc)] += 1
                continue
            passed[label] += 1
            if label == 'fire':
                target = r['annotations'][gi]['geometry_id']
                errors.append(dict(image=r['image'], target=target,
                                   distance_m=math.dist(estimated, centers[target])))
    assert not tests
    by_label = {}
    for k, stats in report['test_metrics']['by_class'].items():
        assert matched[k] == stats['tp']
        ids = {pair for pair in test_ids if pair[0] == k}
        by_label[k] = dict(reference_boxes=stats['tp'] + stats['fn'], matched_2d=matched[k],
                           matched_passing_geometry=passed[k], unique_ids=len(ids),
                           also_in_training=len(ids & train_ids))
    return dict(split=report['split_sizes'], threshold=report['confidence'],
                map50=report['standard_test_map50'], map50_95=report['standard_test_map50_95'],
                boxes=len(test_ids), boxes_seen_id=sum(x in train_ids for x in test_ids),
                unique_ids=len(set(test_ids)), ids_in_train=len(set(test_ids) & train_ids),
                by_class=by_label, rejected=rejected, fire_ground_to_center=errors,
                median_fire_offset_m=float(np.median([x['distance_m'] for x in errors])))


if __name__ == '__main__':
    scene = read(FACTORY / 'navigation_scene/navigation_lab_dynamic/scenarios.json')
    centers = {r['id']: r['center'] for r in scene['hazards']}
    output = dict(scope='Selected archives only. Frame-level offline projection diagnostics. No live tracking.',
                  vision=vision_summary(centers), runs={n: survey_summary(DATA / n, centers) for n in RUNS})
    print(json.dumps(output, ensure_ascii=False, indent=2, allow_nan=False))
