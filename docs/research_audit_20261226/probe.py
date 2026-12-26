"""Read-only offline probes. Run with the workspace's system ROS Python.
No nodes, cloud requests, simulator, or motion. JSON goes to stdout.
"""
from contextlib import closing
import json
from pathlib import Path
from types import SimpleNamespace

import numpy as np
from rm_mts_map.bundle import load_bundle
from rm_task_agent.coverage import RegionSurvey
from rm_task_agent.factory_patrol import FactoryPatrol
from rm_task_agent.factory_policy import reachable_distances
from rm_task_agent.planning import catalog, validate_plan, prompt_payload
from rm_semantic_memory.store import SemanticStore
from rm_visual_perception.inspection import conservative_depth


ROOT = Path(__file__).resolve().parents[2]
BUNDLE = ROOT / 'src/rm_bnrobot_nav/maps/map_fire/mts/bundle_factory_v3'
S0 = [-0.8, -17.4]


def check(fn):
    try:
        fn()
    except ValueError as error:
        return str(error)
    return 'accepted'


def probe():
    model, manifest = load_bundle(BUNDLE)
    distances = reachable_distances(model, S0, {}, 10.)
    regions = {}
    for r in model.semantic['regions']:
        rid = r['id']
        survey = RegionSurvey(model, rid)
        reachable = sum(np.isfinite(distances[model.grid.cell(p)]) for p in survey.positions)
        regions[rid] = dict(label=r['label'], samples=len(survey.targets),
                            positions=len(survey.positions), reachable_positions=int(reachable))

    with closing(SemanticStore(':memory:')) as store:
        store.ingest(model.snapshot(10.), 10.)
        answer = store.query(dict(kind='region', map_id=model.map_id, limit=50), 10.)
        rows = catalog(answer, model.map_id, 10.)
    # Fixed proposals using fresh real IDs from a static map snapshot.
    def evaluate(ids):
        steps = [dict(action='go_region', region_id=rid, evidence_id=rows[rid]['evidence_id'])
                 for rid in ids]
        plan = dict(status='plan', message='offline fixture', steps=steps)
        return dict(validate_plan=check(lambda: validate_plan(plan, rows, None)),
                    executor_region_list=check(lambda: FactoryPatrol.validate_regions(
                        SimpleNamespace(model=model), ids)))
    a, b = 'central_junction', 'west_transfer_aisle'
    instruction = '先巡检中央物流交叉口，再巡检西侧转运通道'
    payload = prompt_payload(instruction, rows, None, None)
    cases = {'as_requested': [a, b], 'reversed': [b, a], 'omitted': [a],
             'repeated': [a, a], 'different_task_office': ['warehouse_office']}
    for key in sorted(set(rows) - set(regions)):
        cases['different_task_' + key] = [key]
    results = {name: dict(ids=ids, **evaluate(ids)) for name, ids in cases.items()}

    # Same 1 m segment, inside the south aisle, queried in isolation.
    start, goal = [0., -9.], [0., -8.]
    def path_query(operation, forbidden):
        args = dict(start=start, goal=goal) if operation == 'route' else dict(path=[start, goal])
        if forbidden:
            args['forbidden_regions'] = ['south_main_aisle']
        return check(lambda: model.query(dict(operation=operation, **args)))
    path_tests = {op: dict(default=path_query(op, False),
                           with_forbidden_regions=path_query(op, True))
                  for op in ['route', 'validate_path']}

    # Synthetic constant depth isolates temporal vs geometric diversity.
    survey = RegionSurvey(model, a)
    frame = dict(source_session='synthetic', survey_depth=conservative_depth(np.full((360, 480), 8.)),
                 visibility_camera=dict(intrinsics=[[415.691, 0., 240.5], [0., 415.691, 180.5], [0., 0., 1.]],
                                        translation=[0., 0., .45], quaternion_xyzw=[-.5, .5, -.5, .5],
                                        width=480, height=360))
    covered = []
    for stamp in [10., 10., 10.2]:
        frame['visibility_camera']['observed_at'] = stamp
        survey.observe(frame)
        covered.append(int(survey.covered.sum()))
    return dict(scope='Static factory v3 only. No live observations or motion. Synthetic proposals and frames.',
                revision=manifest['map_version']['revision'], start=S0, nodes=len(model.graph['nodes']),
                edges=len(model.graph['edges']), components=model.graph['components'], regions=regions,
                catalog_size=len(rows), prompt_evidence_fields=sorted(payload['evidence'][0]),
                reference_instruction=instruction, proposals=results,
                path_segment=[start, goal], path_tests=path_tests,
                same_pose_synthetic_frame_stamps=[10., 10., 10.2], cumulative_covered=covered)


if __name__ == '__main__':
    print(json.dumps(probe(), ensure_ascii=False, indent=2))
