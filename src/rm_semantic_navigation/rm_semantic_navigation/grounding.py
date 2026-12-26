"""Pure, bounded geometry and evidence validation (no ROS dependencies)."""
import math
import re
import hashlib
import json


def region_signature(row):
    fact = row['fact']
    data = {k: fact.get(k) for k in ('id', 'polygon', 'pose', 'radius', 'risk', 'traversability', 'dynamic', 'visible', 'confidence')}
    data['alignment'] = row.get('alignment')
    for field in ('map_version', 'source_session'):
        if field in row:
            data[field] = row[field]
    return hashlib.sha256(json.dumps(data, sort_keys=True, allow_nan=False).encode()).hexdigest()


def finite(value):
    value = float(value)
    if not math.isfinite(value):
        raise ValueError('non-finite number')
    return value


def parse_task(data):
    if not isinstance(data, dict):
        raise ValueError('task must be a JSON object')
    if set(data) - {'task_id', 'map_id', 'instruction', 'execute', 'fixed_goal',
                   'expected_session_id', 'expected_region_signature', 'target_kind'}:
        raise ValueError('unsupported task fields')
    for key in ('expected_session_id', 'expected_region_signature'):
        if key in data and (not isinstance(data[key], str) or not data[key]):
            raise ValueError(key+' must be a nonempty string')
    if data.get('target_kind', 'region') not in ('region', 'entity'):
        raise ValueError('target_kind must be region or entity')
    if data.get('target_kind') == 'entity' and 'fixed_goal' in data:
        raise ValueError('fixed_goal cannot be used for entity targets')
    if 'fixed_goal' in data:
        goal = data['fixed_goal']
        if not isinstance(goal, dict) or set(goal) != {'x', 'y', 'yaw'}:
            raise ValueError('fixed_goal must contain only x, y, yaw')
        if any(isinstance(v, bool) or abs(finite(v)) > 10000 for v in goal.values()):
            raise ValueError('fixed_goal is outside bounded map coordinates')
    for key in ('task_id', 'map_id', 'instruction'):
        if not isinstance(data.get(key), str) or not 0 < len(data[key]) <= 128:
            raise ValueError(f'{key} must be a nonempty string of at most 128 characters')
    if type(data.get('execute', False)) is not bool:
        raise ValueError('execute must be a JSON boolean')
    match = re.fullmatch(r'(?:前往|去)([^，。！？,;；\n]+)', data['instruction'].strip())
    if not match:
        raise ValueError('only 去<区域名称> or 前往<区域名称> is supported')
    target = match.group(1).strip()
    if not target or any(s in target for s in ('避开', '然后', '途经', '绕过', '不要', '再去', '并且')):
        raise ValueError('risk avoidance and multi-step instructions are not supported')
    return target


def select_evidence(response, target, map_id, now, kind='region'):
    if not response.get('ok') or response.get('status') != 'ok':
        raise ValueError('semantic query has no usable evidence')
    if response.get('map_id') != map_id or response.get('frame_id') != 'map' or response.get('historical'):
        raise ValueError('evidence map/frame/history mismatch')
    if not response.get('session_id'):
        raise ValueError('missing semantic session')
    if len(response.get('results', [])) >= 50:
        raise ValueError('query reached result limit; uniqueness cannot be confirmed')
    matches = []
    for row in response.get('results', []):
        fact = row.get('fact', {})
        names = [fact.get('id', ''), fact.get('label', '')] + fact.get('aliases', [])
        if row.get('kind') == kind and target.casefold() in [n.casefold() for n in names]:
            matches.append(row)
    if len(matches) != 1:
        raise ValueError('target must match exactly one target name/id/alias')
    row = matches[0]
    fact = row['fact']
    if not -0.5 <= now - finite(row['observed_at']) <= 2.0 or finite(row['valid_until']) <= now:
        raise ValueError('evidence is stale')
    alignment_margin(row.get('alignment', {}))
    if kind == 'entity':
        if not fact.get('visible') or fact.get('dynamic', True):
            raise ValueError('entity goal requires a visible static object')
        position = fact.get('pose', {}).get('position', [])
        if len(position) != 3 or any(abs(finite(v)) > 10000 for v in position):
            raise ValueError('invalid object position')
        if not 0 < finite(fact.get('radius', 0)) <= 2.:
            raise ValueError('object radius must be known and bounded')
        if not 0 <= finite(fact.get('risk', 1)) <= 1 or fact.get('label') in ('person','crowd'):
            raise ValueError('people are not object navigation goals')
        if 'confidence' in fact and finite(fact['confidence']) < .8:
            raise ValueError('object confidence too low')
        return row
    if fact.get('dynamic') or fact.get('traversability') not in ('normal', 'preferred', 'cautious'):
        raise ValueError('only traversable static regions are supported')
    if not 0 <= finite(fact.get('risk', 1)) < 0.65:
        raise ValueError('target region risk is too high')
    polygon = fact.get('polygon', [])
    if not 3 <= len(polygon) <= 128:
        raise ValueError('invalid region polygon')
    for p in polygon:
        if len(p) != 2:
            raise ValueError('polygon vertices must be XY pairs')
        for x in p:
            finite(x)
    return row


def interior_margin(x, y, polygon):
    inside, distance = False, float('inf')
    for a, b in zip(polygon, polygon[1:] + polygon[:1]):
        ax, ay = a; bx, by = b
        if (ay > y) != (by > y) and x < (bx - ax) * (y - ay) / (by - ay) + ax:
            inside = not inside
        dx, dy = bx - ax, by - ay
        u = max(0., min(1., ((x - ax) * dx + (y - ay) * dy) / (dx * dx + dy * dy))) if dx or dy else 0.
        distance = min(distance, math.hypot(x - ax - u * dx, y - ay - u * dy))
    return distance if inside else -distance


class Grid:
    def __init__(self, width, height, resolution, origin, yaw, data, inflated=False):
        self.width, self.height = int(width), int(height)
        self.resolution = finite(resolution)
        self.ox, self.oy = map(finite, origin)
        self.c, self.s = math.cos(finite(yaw)), math.sin(yaw)
        self.data = data
        self.inflated, self.blocker = inflated, None
        if self.width <= 0 or self.height <= 0 or self.resolution <= 0 or len(data) != width * height:
            raise ValueError('invalid costmap')

    def cost(self, x, y):
        dx, dy = x-self.ox, y-self.oy
        ix = math.floor((self.c*dx+self.s*dy)/self.resolution)
        iy = math.floor((-self.s*dx+self.c*dy)/self.resolution)
        if not 0 <= ix < self.width or not 0 <= iy < self.height:
            return -1
        return self.data[iy*self.width+ix]

    def clear(self, x, y, radius=0.45):
        # A published Nav2 costmap encodes INSCRIBED_INFLATED_OBSTACLE as 99.
        # Check 99 at the center, then lethal/unknown over the footprint; checking
        # inflated 99 throughout the footprint would inflate the robot twice.
        self.blocker = None
        if self.inflated and self.cost(x,y) >= 99:
            self.blocker = ('center',self.cost(x,y))
            return False
        # Circular footprint envelope plus half-cell diagonal: conservative check.
        dx, dy = x - self.ox, y - self.oy
        gx, gy = self.c * dx + self.s * dy, -self.s * dx + self.c * dy
        r, res = radius + self.resolution / math.sqrt(2), self.resolution
        ix0, ix1 = math.floor((gx-r)/res), math.floor((gx+r)/res)
        iy0, iy1 = math.floor((gy-r)/res), math.floor((gy+r)/res)
        if ix0 < 0 or iy0 < 0 or ix1 >= self.width or iy1 >= self.height:
            self.blocker = ('outside', -1)
            return False
        for iy in range(iy0, iy1+1):
            for ix in range(ix0, ix1+1):
                if math.hypot((ix+.5)*res-gx, (iy+.5)*res-gy) <= r:
                    value = self.data[iy*self.width+ix]
                    if value < 0 or value >= (100 if self.inflated else 99):
                        self.blocker = (ix,iy,value)
                        return False
        return True


def candidates(polygon, grid, robot, margin=0.70, step=0.30, limit=12):
    xmin, xmax = min(p[0] for p in polygon), max(p[0] for p in polygon)
    ymin, ymax = min(p[1] for p in polygon), max(p[1] for p in polygon)
    nx, ny = math.ceil((xmax-xmin)/step), math.ceil((ymax-ymin)/step)
    if nx * ny > 20000:
        raise ValueError('region too large for bounded candidate search')
    result = []
    for ix in range(nx):
        for iy in range(ny):
            x, y = xmin+(ix+.5)*step, ymin+(iy+.5)*step
            if interior_margin(x, y, polygon) >= margin and grid.clear(x, y):
                result.append((x, y))
    result.sort(key=lambda p: math.hypot(p[0]-robot[0], p[1]-robot[1]))
    return diverse_candidates(result, robot, limit)


def alignment_margin(alignment, require_quality=False):
    """Sampling spread is an uncertainty margin, not independent registration accuracy."""
    if not alignment.get('valid'):
        raise ValueError('target is not aligned')
    if alignment.get('method') == 'map_native_annotations':
        # Map-authored labels have a declared uncertainty, not fabricated
        # stationary calibration samples or independently measured accuracy.
        if alignment.get('binding_verified') is not True or not re.fullmatch(r'[0-9a-f]{64}', str(alignment.get('metric_revision', ''))):
            raise ValueError('map-native annotation binding is not verified')
        quality = alignment.get('quality', {})
        if quality.get('type') != 'declared_map_frame_uncertainty':
            raise ValueError('map-native annotation uncertainty is missing')
        spread = finite(quality.get('position_uncertainty_m', 1.))
        if not 0 <= spread <= .30:
            raise ValueError('map-native annotation uncertainty exceeds limit')
        return spread
    quality = alignment.get('quality')
    if quality is None:
        if require_quality:
            raise ValueError('alignment quality measurements missing')
        return 0.
    spread = finite(quality.get('max_translation_deviation_m', 1.))
    angle = finite(quality.get('max_yaw_deviation_rad', 1.))
    if quality.get('sample_count', 0) < 3 or not 0 <= spread <= .30 or not 0 <= angle <= math.radians(5):
        raise ValueError('alignment sample quality below threshold')
    if 'held_out_rmse_m' in quality and not 0 <= finite(quality['held_out_rmse_m']) <= .30:
        raise ValueError('held-out registration error exceeds threshold')
    return spread


def object_candidates(row, grid, robot, limit=12):
    fact = row['fact']; x,y = fact['pose']['position'][:2]
    distance = finite(fact['radius']) + .45 + .25 + alignment_margin(row['alignment']) + .3
    points = []
    for ring in (distance,distance+.3,distance+.6):
        for i in range(24):
            angle = 2*math.pi*i/24
            p = (x+ring*math.cos(angle), y+ring*math.sin(angle))
            if grid.clear(*p):
                points.append(p)
    points.sort(key=lambda p: math.hypot(p[0]-robot[0],p[1]-robot[1]) + grid.cost(*p)*.02)
    return diverse_candidates(points, robot, limit)


def goal_is_safe(row, grid, point, arrival=False):
    x,y = map(finite, point)
    extra = alignment_margin(row['alignment'])
    if row['kind'] == 'region':
        shape_ok = interior_margin(x,y,row['fact']['polygon']) >= (.45 if arrival else .7)+extra
    else:
        ox,oy = row['fact']['pose']['position'][:2]
        d = math.hypot(x-ox,y-oy)
        minimum = finite(row['fact']['radius'])+.45+.25+extra
        shape_ok = minimum <= d <= minimum+1.2
    return shape_ok and grid.clear(x,y)


def path_score(points, grid):
    """Sample segments at half-cell spacing; reject obstacles/unknown in footprint."""
    if not points or len(points)>10000:
        raise ValueError('invalid path size')
    points = [(finite(p[0]),finite(p[1])) for p in points]
    length, costs, samples = 0., [], 0
    pairs = list(zip(points,points[1:])) or [(points[0],points[0])]
    for a,b in pairs:
        distance = math.hypot(b[0]-a[0],b[1]-a[1]); length += distance
        n = max(1,math.ceil(distance/(grid.resolution*.5)))
        samples += n+1
        if samples>50000:
            raise ValueError('path sampling bound exceeded')
        for i in range(n+1):
            x,y = a[0]+(b[0]-a[0])*i/n, a[1]+(b[1]-a[1])*i/n
            if not grid.clear(x,y):
                raise ValueError(f'path crosses unknown or obstructed footprint at ({x:.3f}, {y:.3f}); center_cost={grid.cost(x,y)}, blocker={grid.blocker}')
            costs.append(grid.cost(x,y))
    mean = sum(costs)/len(costs)
    return dict(length_m=length, mean_cost=mean, score=length*(1+mean/25.)+mean/100.)


def diverse_candidates(points, robot, limit):
    """Keep the nearest point and sample spatial coverage, then order by distance."""
    if not points or limit <= 0:
        return []
    ordered = sorted(points, key=lambda p: math.hypot(p[0]-robot[0],p[1]-robot[1]))
    selected = [ordered.pop(0)]
    while ordered and len(selected)<limit:
        index = max(range(len(ordered)), key=lambda i: min(math.dist(ordered[i],p) for p in selected))
        selected.append(ordered.pop(index))
    return sorted(selected, key=lambda p: math.hypot(p[0]-robot[0],p[1]-robot[1]))
