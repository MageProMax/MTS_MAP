#!/usr/bin/env python3
"""Rebuild cleaned geometric reference maps; never execute archive scripts."""
import argparse
from collections import Counter
import hashlib
import importlib.util
import io
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET
import zipfile

import numpy as np
from PIL import Image
from scipy.ndimage import binary_dilation, label
import yaml


OUT = Path(__file__).resolve().parent
ROOT = OUT.parents[3]
RES = 0.05
N = 800


def prior_role(spec):
    """Authored immovable geometry only; Gazebo static=true is not a prior policy.

    Freight_0..3 are the original large fixed loads (footprint >= 1 m²).
    Random pallet loads, drums, boards and support crates are incident debris,
    even where they are large or were exported as static collision objects.
    """
    name = spec['name']
    if name.startswith(('Boundary_', 'Maze_wall_', 'Slalom_partition')):
        return 'wall'
    if name.startswith('ROOM_'):
        return 'doorway' if name.endswith(('_jamb', '_lintel')) else 'wall'
    if name.startswith('Gate_'):
        return 'doorway'
    if name.startswith(('Column_', 'Overhang_support', 'Overhead_beam')):
        return 'fixed_building_structure'
    if name.startswith('Rack_') and name.endswith('_Envelope'):
        return 'fixed_rack'
    if name.startswith('Freight_'):
        return 'fixed_large_cargo' if spec['size'][0]*spec['size'][1] >= 1.0 else None
    if name in ('Ramp_7deg', 'Raised_platform') or name.startswith('Step_'):
        return 'fixed_floor_structure'
    if (name.startswith('Loose_box_') or name in (
            'Offset_stacked_carton', 'Drum', 'Loose_drum', 'Pallet_base', 'Pallet_load',
            'Dropped_board', 'Support_crate', 'Leaning_panel_collision',
            'Low_block_80mm', 'Low_block_160mm')):
        return None
    raise ValueError('Unclassified source obstacle: '+name)


def raster(obstacles):
    y, x = np.mgrid[:N, :N]
    x, y = -20 + (x + .5) * RES, -20 + (y + .5) * RES
    mask = np.zeros((N, N), bool)
    for s in obstacles:
        if s['kind'] == 'box' and s['loc'][2] - s['size'][2] / 2 > .6:
            continue
        dx, dy = x - s['loc'][0], y - s['loc'][1]
        c, a = math.cos(s['yaw']), math.sin(s['yaw'])
        if s['kind'] == 'cylinder':
            mask |= dx * dx + dy * dy <= s['radius'] ** 2
        else:
            mask |= ((np.abs(c * dx + a * dy) <= s['size'][0] / 2) &
                     (np.abs(-a * dx + c * dy) <= s['size'][1] / 2))
    return mask


def same_box(element, spec):
    size = element.findtext('geometry/box/size')
    if size is None:
        return False
    p = np.fromstring(element.findtext('pose'), sep=' ')
    return (np.allclose(p[:3], spec['loc'], atol=1e-8, rtol=0) and
            np.allclose(p[3:], [0, 0, spec['yaw']], atol=1e-8, rtol=0) and
            np.allclose(np.fromstring(size, sep=' '), spec['size'], atol=1e-8, rtol=0))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--archive', type=Path,
                        required=True)
    args = parser.parse_args()
    helper_path = ROOT / 'tools/rebuild_custom_room_maps.py'
    module = importlib.util.spec_from_file_location('room_geometry', helper_path)
    helper = importlib.util.module_from_spec(module)
    module.loader.exec_module(helper)
    with zipfile.ZipFile(args.archive) as archive:
        def read(name):
            return archive.read('navigation_lab_dynamic/' + name)
        source = json.loads(read('scenarios.json'))
        obstacles = source['obstacles']
        retained = [s for s in obstacles if prior_role(s) is not None]
        removed = [s for s in obstacles if prior_role(s) is None]
        cartons = [s for s in removed if s['name'].startswith('Loose_box_') or s['name']=='Offset_stacked_carton']
        assert len(cartons) == 116 and len(retained) == 66
        scene = OUT / 'scene'
        scene.mkdir(exist_ok=True)
        cleaned_counts = {}
        for filename in ['model.sdf', 'navigation_classic.world', 'navigation_fortress.world']:
            root = ET.fromstring(read(filename))
            world = root.find('world')
            parent = world if world is not None else root
            for model in list(parent.findall('model')):
                if model.get('name', '').startswith('person_'):
                    parent.remove(model)
            model = next(m for m in parent.findall('model') if m.get('name') == 'navigation_lab_dynamic')
            model.set('name', 'map_fire_scene')
            link = model.find('link')
            visuals = link.findall('visual')
            first_flame = next(i for i, v in enumerate(visuals)
                               if v.findtext('geometry/mesh/uri', '').endswith('/F1_Flame_0.dae'))
            fire_start = first_flame - 49
            # Each fire: zone + 48 perimeter markers + 18 flames/cores + 7 smoke + 4 poles/beacons.
            fire_visuals = visuals[fire_start:fire_start + 156]
            assert fire_visuals[0].find('geometry/cylinder') is not None
            assert sum(v.find('geometry/mesh') is not None for v in fire_visuals) == 36
            # All random incident clutter is appended after the first loose box.
            # Remove its complete visual block, including tape, pallet slats and
            # tilted panels whose visual pose differs from their collision proxy.
            first_clutter = next(i for i,v in enumerate(visuals) if same_box(v,cartons[0]))
            clutter_visuals = visuals[first_clutter:]
            assert len(clutter_visuals)>268
            small_base_boxes = [s for s in removed if s['name'].startswith(('Freight_', 'Low_block_'))]
            base_drums = [s for s in removed if s['name']=='Drum']
            small_base_visuals = []
            for v in visuals[:first_clutter]:
                cylinder = v.find('geometry/cylinder')
                xyz = np.fromstring(v.findtext('pose'),sep=' ')[:3]
                drum_part = cylinder is not None and any(
                    np.allclose(xyz[:2],s['loc'][:2],atol=1e-8,rtol=0) and
                    math.isclose(float(cylinder.findtext('radius')),radius,abs_tol=1e-8)
                    for s in base_drums for radius in (s['radius'],s['radius']+.01))
                if drum_part or any(same_box(v,s) for s in small_base_boxes):small_base_visuals.append(v)
            assert len(small_base_visuals)==12
            for v in fire_visuals + clutter_visuals + small_base_visuals:
                link.remove(v)
            for i, s in enumerate(obstacles, start=1):
                if s in removed:
                    c = link.find(f"collision[@name='c{i}']")
                    assert c is not None
                    if s['kind']=='box':assert same_box(c,s)
                    else:
                        assert s['kind']=='cylinder'
                        assert math.isclose(float(c.findtext('geometry/cylinder/radius')),s['radius'])
                    link.remove(c)
            for uri in root.findall('.//uri'):
                assert uri.text.endswith('/Ramp_7deg.dae')
                uri.text = 'file://' + str(scene / 'Ramp_7deg.dae')
            ET.indent(root)
            ET.ElementTree(root).write(scene / filename, encoding='utf-8', xml_declaration=True)
            cleaned_counts[filename] = dict(collisions=len(root.findall('.//collision')),
                                           visuals=len(root.findall('.//visual')),
                                           models=[m.get('name') for m in parent.findall('model')])
        (scene / 'Ramp_7deg.dae').write_bytes(read('Ramp_7deg.dae'))
        (scene / 'model.config').write_text(
            '<?xml version="1.0"?><model><name>map_fire_scene</name><version>1.0</version>'
            '<sdf version="1.7">model.sdf</sdf><description>Cleaned mapping scene</description></model>\n')
        motion = json.loads(read('motion_config.json'))
        motion['people'] = []
        (scene / 'motion_config.json').write_text(json.dumps(motion, indent=2) + '\n')
        original = np.asarray(Image.open(io.BytesIO(read('map_structural.pgm'))))
        original_mask = raster(obstacles)
        assert np.array_equal(original_mask[::-1], original == 0), 'Source raster mismatch'

    mask = raster(retained)
    image = Image.fromarray(np.where(mask[::-1], 0, 254).astype(np.uint8))
    image.save(OUT / 'map.pgm')
    image.save(OUT / 'map.png')
    (OUT / 'map.yaml').write_text(yaml.safe_dump(dict(
        image='map.pgm', mode='trinary', resolution=RES, origin=[-20., -20., 0.],
        negate=0, occupied_thresh=.65, free_thresh=.196), sort_keys=False))

    # Paired surface map in world coordinates, including floor and overhead geometry.
    point_parts, normal_parts = [], []
    for s in [dict(kind='box', size=[40, 40, .3], loc=[0, 0, -.15], yaw=0)] + retained:
        kind = s['kind']
        if kind in ('box', 'cylinder'):
            size = s['size'] if kind == 'box' else [s['radius'], s['height']]
            points, normals = helper.surface(kind, size, RES)
        else:
            assert kind == 'ramp'
            length, width, height = s['size']
            vertices = np.array([[-length/2, -width/2, 0], [-length/2, width/2, 0],
                                 [length/2, -width/2, 0], [length/2, width/2, 0],
                                 [length/2, -width/2, height], [length/2, width/2, height]])
            pp, nn = [], []
            for face in [(1, 3, 2, 0), (2, 4, 0), (5, 3, 1), (3, 5, 4, 2), (4, 5, 1, 0)]:
                for i in range(1, len(face)-1):
                    a, b, c = vertices[[face[0], face[i], face[i+1]]]
                    count = math.ceil(max(np.linalg.norm(b-a), np.linalg.norm(c-a), np.linalg.norm(c-b)) / RES)
                    u, v = np.mgrid[:count+1, :count+1] / count
                    valid = u + v <= 1
                    p = a + u[valid, None] * (b-a) + v[valid, None] * (c-a)
                    n = np.cross(b-a, c-a); n /= np.linalg.norm(n)
                    pp.append(p); nn.append(np.tile(n, (len(p), 1)))
            points, normals = np.concatenate(pp), np.concatenate(nn)
        c, a = math.cos(s['yaw']), math.sin(s['yaw'])
        rotation = np.array([[c, -a, 0], [a, c, 0], [0, 0, 1]])
        point_parts.append(points @ rotation.T + s['loc'])
        normal_parts.append(normals @ rotation.T)
    xyz, normals = np.concatenate(point_parts), np.concatenate(normal_parts)
    helper.write_pcd(OUT / 'map.pcd', xyz, normals)

    dy, dx = np.mgrid[-8:9, -8:9]
    inflated = binary_dilation(mask, structure=(dx*RES)**2 + (dy*RES)**2 <= (.35 + RES*math.sqrt(2)/2)**2)
    components, _ = label(~inflated)
    def component(name):
        x, y, _ = source['checkpoint_poses_xyz'][name]
        return int(components[int((y+20)/RES), int((x+20)/RES)])
    routes = []
    for route in source['connectivity_tests']:
        start, goal = route['start'], route['goal']
        routes.append(dict(start=start, goal=goal, reachable=bool(component(start) and component(start) == component(goal))))
    assert all(r['reachable'] for r in routes)
    assert np.all(mask <= original_mask)
    report = dict(method='geometric reference reconstruction, not SLAM',
                  archive=str(args.archive), archive_sha256=hashlib.sha256(args.archive.read_bytes()).hexdigest(),
                  frame='map = source Gazebo world', resolution_m=RES, size_px=[N,N], origin=[-20,-20,0],
                  removed_people=['P1','P2','P3'], removed_fires=['F1','F2'], fire_keepout_included=False,
                  mapping_policy=dict(version='structural_prior_v3',
                      retained='walls, doorways, fixed building/floor structures, racks and original large fixed freight',
                      excluded='all incident clutter, small cargo, drums, pallets, loose boards, leaning panels, people and fire',
                      fixed_freight_min_footprint_m2=1.0,
                      retained_roles=dict(Counter(prior_role(s) for s in retained))),
                  removed_collision_primitives=len(removed),
                  removed_by_name=dict(Counter(s['name'] for s in removed)),
                  removed_loose_carton_groups=76, removed_carton_collision_primitives=len(cartons),
                  removed_carton_visuals_including_tape=268, removed_fire_visuals=156,
                  removed_incident_clutter_visuals=len(clutter_visuals),
                  removed_small_base_visuals=len(small_base_visuals),
                  retained_static_collision_primitives=len(retained), removed_obstacles=removed,
                  retained_obstacles=retained, scene=cleaned_counts,
                  source_structural_raster_reproduced_exactly=True,
                  freed_structural_cells=int((original_mask & ~mask).sum()),
                  occupied_cells=int(mask.sum()), pcd_points=len(xyz), pcd_surface_spacing_m=RES,
                  robot_test_radius_m=.35, connectivity=routes,
                  doors='excluded from static maps; cleaned worlds retain default open doors',
                  runtime_slam_tested=False)
    (OUT / 'metadata.json').write_text(json.dumps(report, ensure_ascii=False, indent=2) + '\n')
    print(json.dumps({k:v for k,v in report.items() if k not in ['removed_obstacles','retained_obstacles']}, ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
