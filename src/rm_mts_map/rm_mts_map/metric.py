"""Conservative known-free geometry, in ROS occupancy-grid coordinates."""
import hashlib
import json
import math
from pathlib import Path

import numpy as np
from PIL import Image
from scipy import ndimage
import yaml


def digest(value):
    return hashlib.sha256(json.dumps(value, sort_keys=True, separators=(',', ':'),
                                    ensure_ascii=False, allow_nan=False).encode()).hexdigest()


def file_hash(path):
    result = hashlib.sha256()
    with open(path, 'rb') as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b''):
            result.update(block)
    return result.hexdigest()


def finite(value):
    if isinstance(value, bool):
        raise ValueError('boolean is not a coordinate')
    value = float(value)
    if not math.isfinite(value):
        raise ValueError('nonfinite value')
    return value


def polygon_margin(x, y, polygon):
    inside, distance = False, float('inf')
    for (ax, ay), (bx, by) in zip(polygon, polygon[1:] + polygon[:1]):
        if (ay > y) != (by > y) and x < (bx-ax)*(y-ay)/(by-ay)+ax:
            inside = not inside
        dx, dy = bx-ax, by-ay
        u = max(0., min(1., ((x-ax)*dx+(y-ay)*dy)/(dx*dx+dy*dy))) if dx or dy else 0.
        distance = min(distance, math.hypot(x-ax-u*dx, y-ay-u*dy))
    return distance if inside else -distance


def validate_polygon(value):
    if not isinstance(value, list) or not 3 <= len(value) <= 128:
        raise ValueError('polygon requires 3..128 XY vertices')
    polygon = []
    for point in value:
        if not isinstance(point, (list, tuple)) or len(point) != 2:
            raise ValueError('polygon vertices must be XY pairs')
        polygon.append([finite(v) for v in point])
    area = sum(a[0]*b[1]-b[0]*a[1] for a, b in zip(polygon, polygon[1:]+polygon[:1]))
    if abs(area) < 1e-8 or len(set(map(tuple, polygon))) != len(polygon):
        raise ValueError('degenerate polygon')
    # Reject self-intersections, including nonadjacent touching/collinear edges.
    def cross(a, b, c):
        return (b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0])
    def intersects(a, b, c, d):
        if max(a[0], b[0]) < min(c[0], d[0]) or max(c[0], d[0]) < min(a[0], b[0]) or max(a[1], b[1]) < min(c[1], d[1]) or max(c[1], d[1]) < min(a[1], b[1]):
            return False
        return cross(a,b,c)*cross(a,b,d) <= 0 and cross(c,d,a)*cross(c,d,b) <= 0
    for i in range(len(polygon)):
        for j in range(i+1, len(polygon)):
            if j == i+1 or (i == 0 and j == len(polygon)-1):
                continue
            if intersects(polygon[i], polygon[(i+1)%len(polygon)], polygon[j], polygon[(j+1)%len(polygon)]):
                raise ValueError('self-intersecting polygon')
    return polygon


class MetricGrid:
    def __init__(self, data, resolution, origin):
        raw = np.asarray(data)
        if raw.ndim != 2 or not raw.size or raw.size > 4_000_000:
            raise ValueError('grid requires 1..4000000 cells')
        if not np.isin(raw, [-1, 0, 100]).all():
            raise ValueError('only trinary occupancy (-1,0,100) is accepted')
        self.data = raw.astype(np.int8, copy=True)
        self.height, self.width = self.data.shape
        self.resolution = finite(resolution)
        if self.resolution <= 0 or len(origin) != 3:
            raise ValueError('invalid map resolution/origin')
        self.origin = [finite(v) for v in origin]
        self.c, self.s = math.cos(self.origin[2]), math.sin(self.origin[2])
        # Padding treats map boundaries as obstacles. EDT measures center to
        # center; subtracting the half diagonal bounds occupied cell surfaces.
        distance = ndimage.distance_transform_edt(np.pad(self.data == 0, 1))[1:-1,1:-1]
        self.clearance = np.maximum(0., distance*self.resolution-self.resolution/math.sqrt(2))
        self.revision = hashlib.sha256(json.dumps(self.metadata(), sort_keys=True).encode()+self.data.tobytes()).hexdigest()

    def metadata(self):
        return dict(width=self.width, height=self.height, resolution=self.resolution,
                    origin=self.origin, frame_id='map')

    def world(self, cell):
        row, col = cell
        x, y = (col+.5)*self.resolution, (row+.5)*self.resolution
        return [self.origin[0]+self.c*x-self.s*y, self.origin[1]+self.s*x+self.c*y]

    def cell(self, point):
        if len(point) != 2:
            raise ValueError('point must be XY')
        dx, dy = finite(point[0])-self.origin[0], finite(point[1])-self.origin[1]
        col = math.floor((self.c*dx+self.s*dy)/self.resolution+1e-10)
        row = math.floor((-self.s*dx+self.c*dy)/self.resolution+1e-10)
        if not 0 <= row < self.height or not 0 <= col < self.width:
            raise ValueError('point outside map')
        return row, col

    def safe_mask(self, radius):
        radius = finite(radius)
        if not 0 < radius <= 3.:
            raise ValueError('robot radius must be in (0,3]')
        # The additional half diagonal accounts for any point within a cell,
        # not just its center. Thus whole cell-to-cell segments stay clear.
        return (self.data == 0) & (self.clearance >= radius+self.resolution/math.sqrt(2))

    def segment_cells(self, a, b):
        """Supercover DDA: include both side cells at exact corner crossings."""
        start, end = self.cell(a), self.cell(b)
        def local(p):
            dx, dy = p[0]-self.origin[0], p[1]-self.origin[1]
            return ((self.c*dx+self.s*dy)/self.resolution,
                    (-self.s*dx+self.c*dy)/self.resolution)
        x0,y0 = local(a); x1,y1 = local(b)
        row,col = start; er,ec = end
        yield row,col
        dx,dy = x1-x0,y1-y0
        sx,sy = (1 if dx>0 else -1),(1 if dy>0 else -1)
        tx = ((col+1-x0)/dx if dx>0 else (col-x0)/dx) if dx else float('inf')
        ty = ((row+1-y0)/dy if dy>0 else (row-y0)/dy) if dy else float('inf')
        stepx,stepy = abs(1/dx) if dx else float('inf'),abs(1/dy) if dy else float('inf')
        for _ in range(self.width+self.height+3):
            if (row,col) == (er,ec):
                return
            crossing=min(tx,ty)
            if crossing>1.+1e-9:
                yield er,ec
                return
            if abs(tx-ty) < 1e-10:
                yield row,col+sx
                yield row+sy,col
                col+=sx;row+=sy;tx+=stepx;ty+=stepy
            elif tx<ty:
                col+=sx;tx+=stepx
            else:
                row+=sy;ty+=stepy
            yield row,col
            # A segment ending exactly at a grid corner can have its end
            # cell among the two side cells rather than the diagonal cell
            # (e.g. travel northwest). Never continue beyond that endpoint.
            if crossing>=1.-1e-9:
                yield er,ec
                return
        raise ValueError('segment traversal exceeded map bounds')

    def validate_path(self, path, mask):
        if not isinstance(path, list) or not 1 <= len(path) <= 20000:
            raise ValueError('path requires 1..20000 XY points')
        for a,b in zip(path, path[1:] or path):
            for r,c in self.segment_cells(a,b):
                if not 0 <= r < self.height or not 0 <= c < self.width or not mask[r,c]:
                    raise ValueError('path crosses unknown, blocked, or insufficient-clearance space')
        return True


def load_map(path):
    path = Path(path).resolve()
    config = yaml.safe_load(path.read_text())
    if not isinstance(config, dict) or config.get('mode', 'trinary') != 'trinary':
        raise ValueError('only Nav2 trinary map YAML is supported')
    image = (path.parent / config['image']).resolve()
    with Image.open(image) as opened:
        if opened.mode not in ('L','RGB','RGBA'):
            opened = opened.convert('L')
        pixels = np.asarray(opened).astype(float)
    if pixels.ndim == 3:
        if pixels.shape[2] == 4 and not (pixels[:,:,3] == 255).all():
            raise ValueError('transparent map pixels are not supported')
        pixels = pixels[:,:,:3].mean(axis=2)
    if pixels.size > 4_000_000:
        raise ValueError('map too large')
    negate = config.get('negate', 0)
    if negate not in (0,1):
        raise ValueError('invalid negate flag')
    occupied = pixels/255. if negate else (255.-pixels)/255.
    low,high = finite(config['free_thresh']),finite(config['occupied_thresh'])
    if not 0 <= low < high <= 1:
        raise ValueError('invalid occupancy thresholds')
    data = np.full(pixels.shape,-1,dtype=np.int8)
    data[occupied<low] = 0; data[occupied>high] = 100
    grid = MetricGrid(np.flipud(data),config['resolution'],config['origin'])
    sources = dict(map_yaml=str(path),map_yaml_sha256=file_hash(path),
                   image=str(image),image_sha256=file_hash(image))
    return grid,sources
