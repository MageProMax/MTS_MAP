#!/usr/bin/env python3
"""Build paired simulation maps from SDF collision geometry in world coordinates.

This is a geometric reference map, not a SLAM trajectory reconstruction. The
ground plane is cropped to the room bounds; boxes and cylinders are sampled
with analytic normals. The occupancy map uses the same solids, projected over
the navigation height band. No initial robot pose is applied to either map.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
from PIL import Image
from scipy.ndimage import label
from scipy.spatial.transform import Rotation
import yaml


def pose(element):
    if element is None:
        return np.eye(4)
    if element.get('relative_to'):
        raise ValueError('Named SDF pose frames are not supported')
    values = np.fromstring(element.text, sep=' ')
    if len(values) != 6:
        raise ValueError('SDF pose must contain x y z roll pitch yaw')
    transform = np.eye(4)
    transform[:3, :3] = Rotation.from_euler('xyz', values[3:]).as_matrix()
    transform[:3, 3] = values[:3]
    return transform


def collisions(world):
    solids = []
    if world.findall('include'):
        raise ValueError('Resolve included models before generating the map')
    for model in world.findall('model'):
        model_pose = pose(model.find('pose'))
        for link in model.findall('link'):
            link_pose = model_pose @ pose(link.find('pose'))
            for collision in link.findall('collision'):
                geometry = collision.find('geometry')
                transform = link_pose @ pose(collision.find('pose'))
                name = '/'.join(e.get('name') for e in (model, link, collision))
                if geometry.find('plane') is not None:
                    if model.get('name') != 'ground_plane':
                        raise ValueError(f'Unexpected plane: {name}')
                    continue
                if geometry.find('box') is not None:
                    kind = 'box'
                    size = np.fromstring(geometry.findtext('box/size'), sep=' ')
                elif geometry.find('cylinder') is not None:
                    kind = 'cylinder'
                    size = np.array([float(geometry.findtext('cylinder/radius')),
                                     float(geometry.findtext('cylinder/length'))])
                else:
                    raise ValueError(f'Unsupported collision geometry: {name}')
                solids.append((name, kind, size, transform))
    return solids


def linspace(length, step):
    return np.linspace(-length / 2, length / 2, math.ceil(length / step) + 1)


def surface(kind, size, step):
    points, normals = [], []
    if kind == 'box':
        for axis in range(3):
            other = [i for i in range(3) if i != axis]
            a, b = np.meshgrid(linspace(size[other[0]], step),
                               linspace(size[other[1]], step), indexing='ij')
            for sign in (-1, 1):
                p = np.zeros((a.size, 3))
                p[:, axis] = sign * size[axis] / 2
                p[:, other[0]], p[:, other[1]] = a.ravel(), b.ravel()
                n = np.zeros_like(p)
                n[:, axis] = sign
                points.append(p)
                normals.append(n)
    else:
        radius, height = size
        theta = np.linspace(0, 2 * np.pi,
                            math.ceil(2 * np.pi * radius / step), endpoint=False)
        t, z = np.meshgrid(theta, linspace(height, step), indexing='ij')
        p = np.column_stack((radius * np.cos(t.ravel()),
                             radius * np.sin(t.ravel()), z.ravel()))
        n = np.column_stack((np.cos(t.ravel()), np.sin(t.ravel()), np.zeros(t.size)))
        points.append(p)
        normals.append(n)
        a, b = np.meshgrid(linspace(2 * radius, step), linspace(2 * radius, step))
        mask = a * a + b * b <= radius * radius
        for sign in (-1, 1):
            p = np.column_stack((a[mask], b[mask], np.full(mask.sum(), sign * height / 2)))
            n = np.zeros_like(p)
            n[:, 2] = sign
            points.append(p)
            normals.append(n)
    return np.concatenate(points), np.concatenate(normals)


def write_pcd(path, xyz, normals):
    # PCL localizer loads PointXYZI; normal fields also support downstream tools.
    data = np.column_stack((xyz, np.ones(len(xyz)), normals, np.zeros(len(xyz))))
    header = ('# .PCD v0.7 - Point Cloud Data file format\nVERSION 0.7\n'
              'FIELDS x y z intensity normal_x normal_y normal_z curvature\n'
              'SIZE 4 4 4 4 4 4 4 4\nTYPE F F F F F F F F\n'
              'COUNT 1 1 1 1 1 1 1 1\n'
              f'WIDTH {len(xyz)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\n'
              f'POINTS {len(xyz)}\nDATA binary\n')
    with path.open('wb') as stream:
        stream.write(header.encode('ascii'))
        stream.write(data.astype('<f4').tobytes())


def rebuild(args):
    world = ET.parse(args.world).getroot().find('world')
    solids = collisions(world)
    point_parts, normal_parts = [], []
    for _, kind, size, transform in solids:
        local_points, local_normals = surface(kind, size, args.spacing)
        point_parts.append(local_points @ transform[:3, :3].T + transform[:3, 3])
        normal_parts.append(local_normals @ transform[:3, :3].T)
    xyz = np.concatenate(point_parts)
    normals = np.concatenate(normal_parts)
    resolution = args.resolution
    lower = np.floor((xyz[:, :2].min(axis=0) - args.padding) / resolution) * resolution
    upper = np.ceil((xyz[:, :2].max(axis=0) + args.padding) / resolution) * resolution
    width, height = np.rint((upper - lower) / resolution).astype(int)
    x, y = np.meshgrid(lower[0] + (np.arange(width) + 0.5) * resolution,
                       lower[1] + (np.arange(height) + 0.5) * resolution)
    occupied = np.zeros((height, width), dtype=bool)
    for name, kind, size, transform in solids:
        rotation, center = transform[:3, :3], transform[:3, 3]
        if not np.allclose(rotation[2], [0, 0, 1], atol=1e-6):
            raise ValueError(f'2D projection requires upright solids: {name}')
        extent_z = size[2] / 2 if kind == 'box' else size[1] / 2
        if center[2] + extent_z < args.z_min or center[2] - extent_z > args.z_max:
            continue
        dx, dy = x - center[0], y - center[1]
        local_x = rotation[0, 0] * dx + rotation[1, 0] * dy
        local_y = rotation[0, 1] * dx + rotation[1, 1] * dy
        if kind == 'box':
            # Any intersecting cell is occupied, including very thin furniture.
            margin = resolution / 2 * np.abs(rotation[:2, :2]).sum(axis=0)
            occupied |= ((np.abs(local_x) <= size[0] / 2 + margin[0]) &
                         (np.abs(local_y) <= size[1] / 2 + margin[1]))
        else:
            # Exact circle/square intersection for an upright cylinder.
            qx = np.maximum(np.abs(dx) - resolution / 2, 0)
            qy = np.maximum(np.abs(dy) - resolution / 2, 0)
            occupied |= qx * qx + qy * qy <= size[0] ** 2
    components, _ = label(~occupied)
    spawn_cell = np.floor((np.array(args.spawn) - lower) / resolution).astype(int)
    if not (0 <= spawn_cell[0] < width and 0 <= spawn_cell[1] < height):
        raise ValueError('Spawn pose is outside the map')
    interior = components[spawn_cell[1], spawn_cell[0]]
    if interior == 0:
        raise ValueError('Spawn pose intersects an obstacle')
    if interior in np.concatenate((components[0], components[-1], components[:, 0], components[:, -1])):
        raise ValueError('Room boundary is open; cannot mark its exterior unknown')
    grid = np.full((height, width), 205, dtype=np.uint8)
    grid[components == interior] = 254
    grid[occupied] = 0

    # The floor provides horizontal surfaces for ICP; never project it as an obstacle.
    floor_mask = components == interior
    floor_xyz = np.column_stack((x[floor_mask], y[floor_mask], np.zeros(floor_mask.sum())))
    xyz = np.concatenate((xyz, floor_xyz))
    normals = np.concatenate((normals, np.tile([0., 0., 1.], (len(floor_xyz), 1))))
    args.output.mkdir(parents=True, exist_ok=True)
    (args.output / 'pcd').mkdir(exist_ok=True)
    write_pcd(args.output / 'pcd/simmap_normal.pcd', xyz, normals)
    Image.fromarray(np.flipud(grid)).save(args.output / 'room.pgm')
    metadata = {'image': 'room.pgm', 'mode': 'trinary', 'resolution': resolution,
                'origin': [float(lower[0]), float(lower[1]), 0.0],
                'negate': 0, 'occupied_thresh': 0.65, 'free_thresh': 0.25}
    (args.output / 'room.yaml').write_text(yaml.safe_dump(metadata, sort_keys=False))
    sliced = xyz[(xyz[:, 2] >= args.z_min) & (xyz[:, 2] <= args.z_max)]
    indices = np.floor((sliced[:, :2] - lower) / resolution).astype(int)
    on_occupied = occupied[indices[:, 1], indices[:, 0]]
    if not on_occupied.all():
        raise ValueError('PCD obstacle projection does not agree with the occupancy map')
    report = {'source_world': str(args.world.resolve()),
              'world_sha256': hashlib.sha256(args.world.read_bytes()).hexdigest(),
              'method': 'SDF collision geometry; world axes equal map axes',
              'frame': 'map', 'surface_spacing_m': args.spacing,
              'resolution_m': resolution, 'origin': metadata['origin'],
              'size_pixels': [int(width), int(height)], 'collision_solids': len(solids),
              'pcd_points': len(xyz), 'obstacle_height_band_m': [args.z_min, args.z_max],
              'pcd_obstacle_points_in_occupied_cells': int(on_occupied.sum()),
              'pcd_obstacle_projection_agreement': float(on_occupied.mean()),
              'occupied_cells': int(occupied.sum()), 'free_cells': int(floor_mask.sum()),
              'spawn_xy': args.spawn, 'spawn_cell_free': True}
    (args.output / 'custom_room_map_metadata.json').write_text(json.dumps(report, indent=2) + '\n')
    print(json.dumps(report, indent=2))


if __name__ == '__main__':
    root = Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--world', type=Path, default=root / 'src/rm_bnrobot_sim/world/custom_room.world')
    parser.add_argument('--output', type=Path, default=root / 'src/rm_bnrobot_nav/maps')
    parser.add_argument('--spacing', type=float, default=0.025)
    parser.add_argument('--resolution', type=float, default=0.05)
    parser.add_argument('--padding', type=float, default=0.5)
    parser.add_argument('--z-min', type=float, default=0.10)
    parser.add_argument('--z-max', type=float, default=1.50)
    parser.add_argument('--spawn', type=float, nargs=2, default=[-1.96, -1.85])
    args = parser.parse_args()
    if args.spacing <= 0 or args.resolution <= 0 or args.padding < 0 or args.z_min <= 0 or args.z_max < args.z_min:
        parser.error('Invalid spacing, resolution, padding, or obstacle height band')
    rebuild(args)
