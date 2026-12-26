"""Image decoding, registered RGB-D projection, and provenance-preserving merge."""
import copy
import math
import numpy as np


def stamp_seconds(stamp):
    return stamp.sec + stamp.nanosec / 1e9


def decode_image(msg):
    types = {'rgb8': ('u1', 3), 'bgr8': ('u1', 3), '32FC1': ('f4', 1), '16UC1': ('u2', 1)}
    if msg.encoding not in types:
        raise ValueError('unsupported image encoding '+msg.encoding)
    dtype, channels = types[msg.encoding]
    dtype = np.dtype(('>' if msg.is_bigendian else '<') + dtype)
    row_bytes = msg.width*channels*dtype.itemsize
    if msg.width <= 0 or msg.height <= 0 or msg.step < row_bytes or len(msg.data) < msg.step*msg.height:
        raise ValueError('invalid image dimensions/stride/data')
    array = np.ndarray((msg.height, msg.width, channels), dtype=dtype, buffer=bytes(msg.data),
                       strides=(msg.step, channels*dtype.itemsize, dtype.itemsize)).copy()
    if channels == 1:
        array = array[:, :, 0].astype(np.float32)
        if msg.encoding == '16UC1':
            array *= .001
    elif msg.encoding == 'rgb8':
        array = array[:, :, ::-1].copy()  # OpenCV expects BGR.
    return array


def registered_camera(rgb, depth, color_info, depth_info):
    msgs = (rgb, depth, color_info, depth_info)
    if len({m.header.frame_id for m in msgs}) != 1 or not rgb.header.frame_id:
        raise ValueError('RGB, depth and calibration must share an optical frame')
    # CameraInfo is calibration, not a second exposure. Gazebo republishes
    # unchanged intrinsics at different timestamps for its RGB/depth callbacks.
    stamps = [stamp_seconds(m.header.stamp) for m in (rgb, depth)]
    if max(stamps)-min(stamps) > .03:
        raise ValueError('RGB-D synchronization exceeds 30 ms')
    if len({(m.width, m.height) for m in msgs}) != 1:
        raise ValueError('registered RGB-D dimensions differ')
    k = np.asarray(color_info.k).reshape(3, 3)
    if not np.all(np.isfinite(k)) or k[0, 0] <= 0 or k[1, 1] <= 0 or not np.allclose(k, np.asarray(depth_info.k).reshape(3, 3)):
        raise ValueError('invalid or unequal RGB-D intrinsics')
    if not np.allclose(k[2], [0, 0, 1]) or abs(k[0, 1])+abs(k[1, 0]) > 1e-8:
        raise ValueError('unsupported camera matrix')
    if any(abs(v) > 1e-8 for info in (color_info, depth_info) for v in info.d):
        raise ValueError('rectified/undistorted images required')
    return k


def project_bbox(depth, bbox, k):
    x, y, w, h = map(float, bbox)
    if not all(math.isfinite(v) for v in (x, y, w, h)) or w <= 0 or h <= 0:
        raise ValueError('invalid detection box')
    if x < 0 or y < 0 or x+w > depth.shape[1] or y+h > depth.shape[0]:
        raise ValueError('box outside image')
    u, v = x+w/2, y+h/2
    # Central 20% ROI reduces (but cannot eliminate) background contamination.
    patch = depth[max(0, int(v-.1*h)):min(depth.shape[0], math.ceil(v+.1*h)),
                  max(0, int(u-.1*w)):min(depth.shape[1], math.ceil(u+.1*w))]
    valid = patch[np.isfinite(patch) & (patch >= .15) & (patch <= 10.)]
    if valid.size < 16 or valid.size < patch.size*.5:
        raise ValueError('insufficient valid central depth')
    spread = float(np.percentile(valid, 75)-np.percentile(valid, 25))
    if spread > .6:
        raise ValueError('ambiguous central depth distribution')
    z = float(np.median(valid))
    return [(u-k[0, 2])*z/k[0, 0], (v-k[1, 2])*z/k[1, 1], z], spread


def transform_point(point, translation, quaternion):
    q = np.asarray(quaternion, dtype=float)
    p, t = np.asarray(point, dtype=float), np.asarray(translation, dtype=float)
    if q.shape != (4,) or p.shape != (3,) or t.shape != (3,) or not all(np.isfinite(a).all() for a in (q, p, t)):
        raise ValueError('invalid transform')
    if abs(float(np.linalg.norm(q))-1) > 1e-3:
        raise ValueError('non-unit transform quaternion')
    xyz, w = q[:3], q[3]
    return (p+2*np.cross(xyz, np.cross(xyz, p)+w*p)+t).tolist()


def compose_scene(truth, vision, map_id, now):
    stamp = truth['stamp']['sec']+truth['stamp']['nanosec']/1e9
    if truth.get('map_id') != map_id or truth.get('frame_id') != 'map' or not truth.get('alignment', {}).get('valid'):
        raise ValueError('static region source is not aligned to the selected map')
    if not 0 <= now-stamp < 2.:
        raise ValueError('static region source is stale or from the future')
    result = copy.deepcopy(truth)
    sec = math.floor(now)
    result.update(source='manual_regions_and_visual_entities',
                  stamp={'sec': sec, 'nanosec': int((now-sec)*1e9)}, entities=[])
    result['regions'] = [r for r in result.get('regions', []) if not r.get('dynamic', False)]
    for region in result['regions']:
        region['observed_at'] = stamp
        region['source'] = 'manual_simulation_region'
    result['vision_status'] = 'missing_or_stale'
    if vision is not None:
        vs = vision['stamp']['sec']+vision['stamp']['nanosec']/1e9
        if (vision.get('map_id') == map_id and vision.get('frame_id') == 'map'
                and vision.get('source') == 'rgbd_visual_observation' and 0 <= now-vs < 1.):
            result['vision_status'] = vision.get('status', 'unknown')
            if vision.get('status') == 'ok':
                for entity in vision.get('entities', []):
                    observed = float(entity['observed_at'])
                    ttl = min(1., float(entity.get('ttl_s', 1.)))
                    if entity.get('source') == 'rgbd_visual_observation' and 0 <= now-observed < ttl:
                        entity = copy.deepcopy(entity)
                        entity['ttl_s'] = ttl
                        result['entities'].append(entity)
    return result
