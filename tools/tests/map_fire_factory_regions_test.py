#!/usr/bin/python3
"""Validate factory scenario labels, full interior coverage, and true reachability."""
import json
from pathlib import Path
import numpy as np
from matplotlib.path import Path as Polygon
from rm_mts_map.bundle import load_bundle

ROOT = Path(__file__).resolve().parents[2]
BASE = ROOT / 'src/rm_bnrobot_nav/maps/map_fire/mts'
model, manifest = load_bundle(ROOT / 'tools/tests/fixtures/factory/bundle_factory_v2')
previous, _ = load_bundle(ROOT / 'tools/tests/fixtures/factory/bundle_v1')
assert model.grid.revision == previous.grid.revision and model.pcd_hash == previous.pcd_hash
assert model.radius == previous.radius and model.uncertainty == previous.uncertainty
regions = model.semantic['regions']
assert len(regions) == 18 and not model.semantic['entities']
assert model.semantic['scenario']['prior_fire_locations_included'] is False
rows, cols = np.indices(model.grid.data.shape)
x = model.grid.origin[0] + (cols + .5) * model.grid.resolution
y = model.grid.origin[1] + (rows + .5) * model.grid.resolution
points = np.column_stack([x.ravel(), y.ravel()])
coverage = np.zeros(len(points), dtype=np.uint8)
area = 0.
for region in regions:
    poly = region['polygon']
    coverage += Polygon(poly).contains_points(points).astype(np.uint8)
    area += abs(sum(a[0]*b[1]-b[0]*a[1] for a,b in zip(poly, poly[1:]+poly[:1]))) / 2
    assert model.graph['region_nodes'][region['id']]
    assert model.match(region['label'])['id'] == region['id']
    for alias in region['aliases']: assert model.match(alias)['id'] == region['id']
    for adjacent in region['adjacent_to']:
        assert region['id'] in model.records[adjacent]['adjacent_to']
free = model.grid.data.ravel() == 0
assert np.all(coverage[free] == 1), 'Free cell missed or assigned overlapping regions'
assert abs(area - 39.4**2) < 1e-6, area
samples = {
    'south_staging': [-.8,-17.4], 'south_main_aisle': [0.,-8.],
    'central_junction': [0.,0.], 'north_main_aisle': [0.,8.],
    'west_transfer_aisle': [-8.,0.], 'east_transfer_aisle': [8.,0.],
    'warehouse': [-16.,10.], 'warehouse_north_service': [-17.,18.],
    'warehouse_office': [-10.,17.5], 'production_workshop': [10.,9.],
    'production_north_service': [10.,18.], 'production_duty_room': [16.,16.],
    'receiving_inspection': [-18.,-8.], 'sorting_packing': [-8.,-8.],
    'equipment_work_zone': [10.,-6.], 'dispatch_staging': [10.,-12.],
    'loading_level_change': [5.,-16.], 'container_turnover': [12.,-17.],
}
for name, point in samples.items():
    assert model.query({'operation':'locate','point':point})['regions'] == [name]
checks = {}
for region in regions:
    try:
        route = model.query({'operation':'route','start':[-.8,-17.4],'target':region['label']})
        checks[region['id']] = dict(label=region['label'], reachable=True, length_m=route['length_m'])
    except ValueError as exc:
        checks[region['id']] = dict(label=region['label'], reachable=False, reason=str(exc))
assert checks['warehouse']['reachable'] and checks['production_workshop']['reachable']
assert not checks['warehouse_office']['reachable'] and not checks['production_duty_room']['reachable']
report = dict(passed=True, regions=len(regions), area_m2=area,
              known_free_cells=int(free.sum()), uncovered_free_cells=int((coverage[free]==0).sum()),
              overlapping_free_cells=int((coverage[free]>1).sum()),
              metric_and_pcd_unchanged=True, safety_envelope_unchanged=True,
              nodes=len(model.nodes), edges=len(model.graph['edges']), components=model.graph['components'],
              routes=checks)
(BASE / 'factory_v2_validation.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
print(json.dumps({k:v for k,v in report.items() if k!='routes'},indent=2))
