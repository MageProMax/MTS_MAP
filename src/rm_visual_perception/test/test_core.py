import copy
import math
import unittest
from types import SimpleNamespace as NS
import numpy as np
from rm_visual_perception.core import decode_image, project_bbox, registered_camera, transform_point, compose_scene


def message(encoding, array, padding=0, big=False):
    data = b''.join(row.tobytes()+b'\x00'*padding for row in array)
    return NS(encoding=encoding, width=array.shape[1], height=array.shape[0], data=data,
              step=len(data)//array.shape[0], is_bigendian=big)


def truth():
    return dict(map_id='test', frame_id='map', alignment={'valid': True}, stamp={'sec': 10, 'nanosec': 0},
                regions=[dict(id='work', dynamic=False), dict(id='crowd', dynamic=True)],
                entities=[dict(id='gazebo_box')])


def vision():
    return dict(map_id='test', frame_id='map', source='rgbd_visual_observation', status='ok',
                stamp={'sec': 10, 'nanosec': 0}, entities=[dict(id='seen', observed_at=10., ttl_s=1.,
                    source='rgbd_visual_observation')])


class CoreTests(unittest.TestCase):
    def test_padded_rgb(self):
        array = np.array([[[1, 2, 3], [4, 5, 6]]], dtype=np.uint8)
        result = decode_image(message('rgb8', array, padding=2))
        np.testing.assert_equal(result, array[:, :, ::-1])

    def test_depth_units_endian_stride(self):
        for enc, dtype, raw in [('32FC1', '>f4', 2.), ('16UC1', '>u2', 2000)]:
            data = np.full((3, 5), raw, dtype=dtype)
            np.testing.assert_equal(decode_image(message(enc, data, padding=4, big=True)), np.full((3, 5), 2.))
        msg = message('32FC1', np.ones((3, 5), dtype='<f4'))
        msg.data = b''
        with self.assertRaises(ValueError):
            decode_image(msg)

    def test_projection_known_point(self):
        k = np.array([[100., 0., 50.], [0., 100., 50.], [0., 0., 1.]])
        point, spread = project_bbox(np.full((100, 100), 2.), [40, 30, 40, 40], k)
        np.testing.assert_allclose(point, [.2, 0, 2])
        self.assertEqual(spread, 0)

    def test_invalid_depth_and_bbox(self):
        k = np.eye(3)
        for value in (0, float('nan'), float('inf'), 11):
            with self.assertRaises(ValueError):
                project_bbox(np.full((100, 100), value), [20, 20, 50, 50], k)
        with self.assertRaises(ValueError):
            project_bbox(np.ones((100, 100)), [-1, 20, 50, 50], k)
        with self.assertRaises(ValueError):
            project_bbox(np.ones((100, 100)), [20, 20, 1, 1], k)

    def test_transform(self):
        p = transform_point([1, 0, 2], [3, 4, 5], [0, 0, math.sqrt(.5), math.sqrt(.5)])
        np.testing.assert_allclose(p, [3, 5, 7])
        with self.assertRaises(ValueError):
            transform_point([1, 2, 3], [0, 0, 0], [0, 0, 0, 0])

    def test_registered_camera_validation(self):
        msg = NS(header=NS(frame_id='optical', stamp=NS(sec=10, nanosec=0)), width=640, height=480,
                 k=[100., 0., 320., 0., 100., 240., 0., 0., 1.], d=[0.]*5)
        registered_camera(msg, msg, msg, msg)
        for change in ('frame', 'intrinsics', 'distortion', 'size'):
            bad = copy.deepcopy(msg)
            if change == 'frame': bad.header.frame_id = 'other'
            if change == 'intrinsics': bad.k[0] = 101.
            if change == 'distortion': bad.d[0] = .1
            if change == 'size': bad.width = 320
            with self.assertRaises(ValueError):
                registered_camera(msg, msg, msg, bad)
        # CameraInfo can be cached independently; the image acquisition times
        # themselves still have to match within the registration tolerance.
        bad = copy.deepcopy(msg)
        bad.header.stamp.nanosec = 40000000
        registered_camera(msg, msg, msg, bad)
        with self.assertRaises(ValueError):
            registered_camera(msg, bad, msg, msg)

    def test_source_separation_and_no_rejuvenation(self):
        mixed = compose_scene(truth(), vision(), 'test', 10.5)
        self.assertEqual([r['id'] for r in mixed['regions']], ['work'])
        self.assertEqual([e['id'] for e in mixed['entities']], ['seen'])
        self.assertEqual(mixed['entities'][0]['observed_at'], 10.)
        self.assertEqual(mixed['regions'][0]['source'], 'manual_simulation_region')
        self.assertEqual(compose_scene(truth(), vision(), 'test', 11.)['entities'], [])
        self.assertEqual(compose_scene(truth(), None, 'test', 10.5)['entities'], [])
        self.assertEqual(truth()['entities'][0]['id'], 'gazebo_box')

    def test_empty_unavailable_wrong_map(self):
        for changes in ({'entities': []}, {'status': 'unavailable'}, {'map_id': 'other'},
                        {'source': 'simulation_ground_truth'}):
            self.assertEqual(compose_scene(truth(), dict(vision(), **changes), 'test', 10.5)['entities'], [])
        for now in (9., 12.):
            with self.assertRaises(ValueError):
                compose_scene(truth(), vision(), 'test', now)


if __name__ == '__main__':
    unittest.main()
