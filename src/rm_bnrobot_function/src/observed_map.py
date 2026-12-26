#!/usr/bin/env python3
"""Conservative PGO keyframe ray map; never infer free space from absent returns."""
import argparse
import json
import math
from pathlib import Path
import numpy as np
import cv2
import yaml


def read_pcd(path):
    """Read the PCL binary/ascii XYZ float files produced by this workspace."""
    with open(path, 'rb') as stream:
        header = {}
        for _ in range(40):
            line = stream.readline().decode('ascii').strip().split()
            if not line or line[0].startswith('#'):
                continue
            header[line[0]] = line[1:]
            if line[0] == 'DATA':
                break
        else:
            raise ValueError('invalid PCD header')
        fields = header['FIELDS']
        if any(t != 'F' for t in header['TYPE']) or any(s != '4' for s in header['SIZE']):
            raise ValueError('only float32 PGO PCD supported')
        if any(c != '1' for c in header.get('COUNT', ['1']*len(fields))):
            raise ValueError('unsupported PCD count')
        count = int(header['POINTS'][0])
        if not 0 < count <= 10000000:
            raise ValueError('invalid PCD size')
        if header['DATA'] == ['binary']:
            data = np.frombuffer(stream.read(count*len(fields)*4), dtype='<f4').reshape(count, len(fields))
        elif header['DATA'] == ['ascii']:
            data = np.loadtxt(stream).reshape(count, len(fields))
        else:
            raise ValueError('compressed PCD unsupported; save PGO binary keyframes')
    xyz = data[:, [fields.index(k) for k in ('x', 'y', 'z')]].astype(float)
    if not np.isfinite(xyz).all():
        raise ValueError('non-finite point')
    return xyz


def rotation(q):
    w, x, y, z = np.asarray(q, dtype=float)/np.linalg.norm(q)
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


def ray_cells(a, b):
    """Conservative integer Bresenham; corner-adjacent cells remain unknown."""
    x, y = a; bx, by = b
    dx, dy = abs(bx-x), -abs(by-y)
    sx, sy = 1 if x < bx else -1, 1 if y < by else -1
    error = dx+dy
    while True:
        yield x, y
        if (x, y) == (bx, by):
            return
        e2 = 2*error
        if e2 >= dy:
            error += dy; x += sx
        if e2 <= dx:
            error += dx; y += sy


def build(directory, output, res=.05, z_min=.1, z_max=.5, lidar_origin=(.221571, 0., .330181)):
    if not all(math.isfinite(v) for v in (res,z_min,z_max,*lidar_origin)) or res <= 0 or z_min >= z_max:
        raise ValueError('invalid resolution/height/origin')
    directory, output = Path(directory), Path(output)
    if output.exists():
        raise ValueError('output already exists; choose a new directory to preserve previous maps')
    frames = []
    for line in (directory/'poses.txt').read_text().splitlines():
        fields = line.split()
        if len(fields) != 8 or Path(fields[0]).name != fields[0]:
            raise ValueError('invalid PGO pose row')
        pose = np.asarray(list(map(float, fields[1:])))
        if not np.isfinite(pose).all() or not .99 < np.linalg.norm(pose[3:]) < 1.01:
            raise ValueError('invalid keyframe pose')
        r = rotation(pose[3:]); t = pose[:3]
        pts = read_pcd(directory/'patches'/fields[0]) @ r.T+t
        origin = r @ np.asarray(lidar_origin)+t
        frames.append((pts, origin))
    if not frames:
        raise ValueError('no keyframes')
    points = np.concatenate([p for p, _ in frames])
    low = np.floor(points[:,:2].min(axis=0)/res)*res-res
    high = np.ceil(points[:,:2].max(axis=0)/res)*res+res
    width,height = np.ceil((high-low)/res).astype(int)
    if width*height > 4000000:
        raise ValueError('map exceeds 4 million cells')
    occupied = np.zeros((height,width), dtype=bool)
    free = np.zeros_like(occupied)
    def cell(p):
        return tuple(np.floor((p[:2]-low)/res).astype(int))
    # All obstacle endpoints win, including endpoints from other keyframes.
    for pts, _ in frames:
        for p in pts[(pts[:,2] >= z_min) & (pts[:,2] <= z_max)]:
            x,y = cell(p); occupied[y,x] = True
    rays = 0
    for pts, origin in frames:
        # Only beams entirely within the collision-height band can clear XY.
        # Ceiling/floor returns MUST NOT carve through a low obstacle.
        if not z_min <= origin[2] <= z_max:
            continue
        start = cell(origin)
        if not (0 <= start[0] < width and 0 <= start[1] < height):
            continue
        for p in pts[(pts[:,2] >= z_min) & (pts[:,2] <= z_max)]:
            for x,y in ray_cells(start, cell(p)):
                if occupied[y,x]:
                    break
                free[y,x] = True
            rays += 1
    grid = np.full((height,width),205,np.uint8)
    grid[free] = 254; grid[occupied] = 0
    output.mkdir(parents=True)
    if not cv2.imwrite(str(output/'map.pgm'), np.flipud(grid)):
        raise OSError('map image write failed')
    (output/'map.yaml').write_text(yaml.safe_dump(dict(image='map.pgm',resolution=res,
        origin=[float(low[0]),float(low[1]),0.],negate=0,occupied_thresh=.65,free_thresh=.196),sort_keys=False))
    report = dict(keyframes=len(frames),rays=rays,resolution=res,height_band=[z_min,z_max],
        lidar_origin_base=list(lidar_origin),width=int(width),height=int(height),
        free_cells=int((grid==254).sum()),occupied_cells=int(occupied.sum()),unknown_cells=int((grid==205).sum()),
        limitations='2D collision-band evidence, not full-volume clearance or independent localization accuracy')
    (output/'coverage_report.json').write_text(json.dumps(report,indent=2)+'\n')
    return report


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--keyframes',required=True)
    parser.add_argument('--output',required=True)
    parser.add_argument('--resolution',type=float,default=.05)
    parser.add_argument('--z-min',type=float,default=.1)
    parser.add_argument('--z-max',type=float,default=.5)
    parser.add_argument('--lidar-origin',type=float,nargs=3,default=[.221571,0.,.330181])
    args = parser.parse_args()
    print(json.dumps(build(args.keyframes,args.output,args.resolution,args.z_min,args.z_max,args.lidar_origin),indent=2))
