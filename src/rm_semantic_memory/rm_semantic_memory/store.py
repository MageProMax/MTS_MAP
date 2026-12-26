"""SQLite snapshots; explicit simulation sessions prevent time-reset leakage."""
import json
import math
import re
import sqlite3
import uuid
from pathlib import Path


def number(value):
    value = float(value)
    if not math.isfinite(value):
        raise ValueError('numeric values must be finite')
    return value


def polygon_distance(x, y, polygon):
    """Distance to a polygon, zero inside it; no centroid approximation."""
    inside, distance = False, float('inf')
    for a, b in zip(polygon, polygon[1:] + polygon[:1]):
        ax, ay = a[:2]; bx, by = b[:2]
        if (ay > y) != (by > y) and x < (bx - ax) * (y - ay) / (by - ay) + ax:
            inside = not inside
        dx, dy = bx - ax, by - ay
        u = max(0., min(1., ((x - ax) * dx + (y - ay) * dy) / (dx * dx + dy * dy))) if dx or dy else 0.
        distance = min(distance, math.hypot(x - ax - u * dx, y - ay - u * dy))
    return 0. if inside else distance


class SemanticStore:
    def __init__(self, path, max_age=2.0, max_query_limit=50):
        if type(max_query_limit) is not int or not 1<=max_query_limit<=512:
            raise ValueError('query capacity must be in 1..512')
        self.max_query_limit=max_query_limit
        if path != ':memory:':
            Path(path).expanduser().parent.mkdir(parents=True, exist_ok=True)
            path = str(Path(path).expanduser())
        self.db = sqlite3.connect(path)
        self.db.execute('PRAGMA journal_mode=WAL')
        self.db.executescript('''
            CREATE TABLE IF NOT EXISTS sessions (
                id TEXT PRIMARY KEY, created_at TEXT DEFAULT CURRENT_TIMESTAMP);
            CREATE TABLE IF NOT EXISTS snapshots (
                id INTEGER PRIMARY KEY, session TEXT NOT NULL, map TEXT NOT NULL,
                stamp REAL NOT NULL, payload TEXT NOT NULL,
                UNIQUE(session, map, stamp));
            CREATE INDEX IF NOT EXISTS snapshot_lookup ON snapshots(session, map, stamp);
        ''')
        self.max_age = number(max_age)
        if self.max_age <= 0:
            raise ValueError('max_age must be positive')
        self.new_session()

    def new_session(self):
        self.session = uuid.uuid4().hex
        self.last_stamp = {}
        self.alignment_blocks = {}
        self.map_versions = {}
        self.source_sessions = {}
        self.db.execute('INSERT INTO sessions(id) VALUES (?)', (self.session,))
        self.db.commit()

    def ingest(self, scene, now):
        now = number(now)
        if scene.get('frame_id') != 'map':
            raise ValueError('only aligned map-frame snapshots are accepted')
        map_id = scene.get('map_id')
        if not isinstance(map_id, str) or not map_id:
            raise ValueError('map_id is required')
        stamp = number(scene['stamp']['sec']) + number(scene['stamp']['nanosec']) / 1e9
        if now - stamp > self.max_age or stamp - now > 0.5:
            raise ValueError('snapshot is stale or ahead of simulation time')
        if stamp < max(self.last_stamp.get(map_id, -float('inf')),
                       self.alignment_blocks.get(map_id, {}).get('stamp', -float('inf'))):
            raise ValueError('out-of-order snapshot')
        alignment = scene.get('alignment', {})
        if alignment.get('valid') is not True:
            # A fresh explicit invalidation immediately blocks current queries.
            # Keep accepted snapshots for historical queries before the fault.
            if alignment.get('valid') is False:
                block = dict(stamp=stamp, latched_fault=alignment.get('latched_fault') is True,
                             reason=str(alignment.get('reason', 'semantic alignment unavailable'))[:256])
                for key in ('position_residual_m', 'yaw_residual_rad'):
                    if key in alignment:
                        block[key] = number(alignment[key])
                self.alignment_blocks[map_id] = block
            raise ValueError('only aligned map-frame snapshots are accepted: '+
                             self.alignment_blocks.get(map_id, {}).get('reason', 'alignment invalid'))
        version = scene.get('map_version')
        source_session = scene.get('source_session')
        if ((version is not None and map_id in self.map_versions and self.map_versions[map_id] != version) or
                (source_session is not None and map_id in self.source_sessions and self.source_sessions[map_id] != source_session)):
            # Keep evidence IDs immutable even if a gate changes while /clock
            # is paused and the new snapshot has the exact same ROS stamp.
            self.new_session()
        for kind in ('regions', 'entities'):
            ids = set()
            if not isinstance(scene.get(kind, []), list):
                raise ValueError(f'{kind} must be a list')
            for record in scene.get(kind, []):
                if not isinstance(record.get('id'), str) or record['id'] in ids:
                    raise ValueError('records require unique string ids per kind')
                ids.add(record['id'])
                if not 0 <= number(record.get('risk', 0)) <= 1:
                    raise ValueError('risk must be in [0,1]')
                if 'ttl_s' in record and number(record['ttl_s']) <= 0:
                    raise ValueError('ttl_s must be positive')
                if 'observed_at' in record and number(record['observed_at']) > stamp:
                    raise ValueError('record observation cannot be newer than its snapshot')
                if kind == 'regions':
                    p = record.get('polygon', [])
                    if len(p) < 3 or any(len(v) != 2 for v in p):
                        raise ValueError('regions require polygons of at least three XY vertices')
                    for v in p:
                        for n in v:
                            number(n)
                elif record.get('visible'):
                    p = record['pose']['position']
                    if len(p) != 3:
                        raise ValueError('entity position must be XYZ')
                    for n in p:
                        number(n)
        with self.db:
            self.db.execute('INSERT OR IGNORE INTO snapshots(session,map,stamp,payload) VALUES (?,?,?,?)',
                            (self.session, map_id, stamp, json.dumps(scene, ensure_ascii=False, allow_nan=False)))
        self.last_stamp[map_id] = stamp
        if version is not None:
            self.map_versions[map_id] = version
        if source_session is not None:
            self.source_sessions[map_id] = source_session
        self.alignment_blocks.pop(map_id, None)

    def retain_recent(self, count):
        if type(count) is not int or count < 1:
            raise ValueError('retention count must be a positive integer')
        with self.db:
            self.db.execute('DELETE FROM snapshots WHERE id NOT IN '
                            '(SELECT id FROM snapshots ORDER BY id DESC LIMIT ?)', (count,))

    def query(self, request, now):
        now = number(now)
        session = request.get('session_id', self.session)
        map_id = request.get('map_id')
        if not isinstance(map_id, str) or not map_id:
            raise ValueError('map_id is required')
        historical = 'at_time' in request
        if session != self.session and not historical:
            raise ValueError('older sessions require explicit at_time')
        at = number(request.get('at_time', now))
        if session == self.session and at > now:
            raise ValueError('cannot query future simulation time')
        limit = int(request.get('limit', 5))
        if not 1 <= limit <= self.max_query_limit:
            raise ValueError(f'limit must be between 1 and {self.max_query_limit}')
        kind_filter = request.get('kind', 'all')
        if kind_filter not in ('all', 'region', 'entity'):
            raise ValueError('kind must be all, region or entity')
        low, high = number(request.get('risk_min', 0)), number(request.get('risk_max', 1))
        if not 0 <= low <= high <= 1:
            raise ValueError('risk range must be within [0,1]')
        near = request.get('near')
        if near is not None:
            x, y, radius = number(near['x']), number(near['y']), number(near['radius_m'])
            if radius < 0:
                raise ValueError('radius_m must not be negative')
        text = request.get('text', '')
        if not isinstance(text, str):
            raise ValueError('text must be a string')
        terms = re.findall(r'[\w]+', text.casefold())
        result = {'request_id': request.get('request_id', ''), 'ok': True,
                  'session_id': session, 'map_id': map_id, 'frame_id': 'map',
                  'query_time': at, 'historical': historical,
                  'retrieval_method': 'lexical_and_spatiotemporal_filters', 'results': []}
        block = self.alignment_blocks.get(map_id) if session == self.session else None
        if block and (not historical or at >= block['stamp']):
            result.update(status='invalid_alignment', alignment_fault=dict(block))
            return result
        row = self.db.execute('''SELECT id,stamp,payload FROM snapshots
            WHERE session=? AND map=? AND stamp<=? ORDER BY stamp DESC LIMIT 1''',
                              (session, map_id, at)).fetchone()
        if row is None:
            result['status'] = 'no_snapshot'
            return result
        sid, stamp, payload = row
        age = at - stamp
        result.update(snapshot_time=stamp, snapshot_age_s=age)
        if age > self.max_age:
            result['status'] = 'stale'
            return result
        scene = json.loads(payload)
        if 'map_version' in scene:
            result['map_version'] = scene['map_version']
        if request.get('expected_map_version') is not None and request['expected_map_version'] != scene.get('map_version'):
            result['status'] = 'map_version_changed'
            return result
        for key, kind in (('regions', 'region'), ('entities', 'entity')):
            if kind_filter not in ('all', kind):
                continue
            for record in scene.get(key, []):
                retained_object=(kind=='entity' and scene.get('source')=='mts_map_online_semantic_knowledge'
                    and 'map_version' in scene and scene.get('source_session')
                    and record.get('source')=='rgbd_visual_observation'
                    and record.get('label') in ('goods','drum','pallet','board')
                    and record.get('persistence_policy')=='observed_free_space'
                    and record.get('knowledge_semantics')=='retained_occupied_object_not_current_camera_visibility')
                if kind == 'entity' and not record.get('visible', False) and not retained_object:
                    continue
                ttl = min(self.max_age, float(record.get('ttl_s', self.max_age)))
                observed = float(record.get('observed_at', stamp))
                # A fire-hazard latch is a current map knowledge assertion,
                # not a renewed camera observation. Preserve last_observed_at
                # while its authoritative MTS snapshot remains fresh.
                persistent=(kind=='region' and scene.get('source')=='mts_map_online_semantic_knowledge'
                    and 'map_version' in scene and scene.get('source_session')
                    and ((record.get('source')=='mts_latched_visual_hazard'
                          and record.get('persistence_policy')=='explicit_clear')
                         or (record.get('source')=='registered_rgbd_entrance_geometry'
                             and record.get('persistence_policy')=='observed_free_space'
                             and record.get('traversability')=='blocked')))
                if persistent or retained_object:ttl=max(0.,stamp+self.max_age-observed)
                if not 0 <= at - observed < ttl or not low <= float(record.get('risk', 0)) <= high:
                    continue
                fields = [str(record.get(k, '')) for k in ('id', 'label', 'model_name', 'traversability')]
                fields += list(record.get('aliases', []))
                haystack = ' '.join(fields).casefold()
                matches = sum(t in haystack for t in terms)
                if terms and matches == 0:
                    continue
                distance = None
                if near is not None:
                    if kind == 'region':
                        distance = polygon_distance(x, y, record['polygon'])
                    else:
                        px, py = record['pose']['position'][:2]
                        distance = max(0., math.hypot(x-px, y-py) - float(record.get('radius', 0)))
                    if distance > radius:
                        continue
                evidence = {
                    'evidence_id': f'{session}:{sid}:{kind}:{record["id"]}',
                    'kind': kind, 'score': matches / max(1, len(terms)),
                    'distance_m': distance, 'observed_at': observed, 'valid_until': observed + ttl,
                    'source': record.get('source', scene.get('source', 'unknown')),
                    'alignment': scene['alignment'], 'fact': record,
                }
                for field in ('map_version', 'source_session'):
                    if field in scene:
                        evidence[field] = scene[field]
                result['results'].append(evidence)
        result['results'].sort(key=lambda r: (-r['score'], r['distance_m'] or 0., r['evidence_id']))
        result['results'] = result['results'][:limit]
        result['status'] = 'ok' if result['results'] else 'no_match'
        return result

    def close(self):
        self.db.close()
