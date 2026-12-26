import copy
import math
import unittest

from rm_semantic_navigation.grounding import (
    Grid, candidates, interior_margin, parse_task, select_evidence)


def evidence():
    return dict(ok=True, status='ok', map_id='test', frame_id='map', historical=False,
                session_id='session1', results=[dict(kind='region', evidence_id='ev1',
                    observed_at=10., valid_until=12., alignment={'valid': True},
                    fact=dict(id='workspace', label='workspace', aliases=['工作区'], risk=.1,
                              traversability='normal', polygon=[[0, 0], [4, 0], [4, 4], [0, 4]]))])


class GroundingTests(unittest.TestCase):
    def test_fixed_start_pose_is_bounded_and_cannot_bypass_task_schema(self):
        task = dict(task_id='return', map_id='test', instruction='去工作区', execute=True,
                    fixed_goal={'x':1.,'y':2.,'yaw':0.}, expected_session_id='session')
        self.assertEqual(parse_task(task), '工作区')
        for goal in ({'x':float('nan'),'y':2.,'yaw':0.}, {'x':True,'y':2.,'yaw':0.}, {'x':1.,'y':2.}):
            with self.assertRaises(ValueError): parse_task(dict(task, fixed_goal=goal))

    def test_task_is_bounded_and_explicit(self):
        task = dict(task_id='one', map_id='test', instruction='去工作区')
        self.assertEqual(parse_task(task), '工作区')
        for field, value in [('instruction', '去工作区并且避开人群'), ('execute', 'false'),
                             ('instruction', '去工作区，然后去走廊'), ('task_id', '')]:
            with self.assertRaises(ValueError):
                parse_task(dict(task, **{field: value}))
        with self.assertRaises(ValueError):
            parse_task(dict(task, avoidance='crowd'))

    def test_exact_unique_evidence(self):
        self.assertEqual(select_evidence(evidence(), '工作区', 'test', 11)['evidence_id'], 'ev1')
        with self.assertRaises(ValueError):
            select_evidence(evidence(), '工作', 'test', 11)
        duplicate = evidence()
        duplicate['results'] += copy.deepcopy(duplicate['results'])
        with self.assertRaises(ValueError):
            select_evidence(duplicate, '工作区', 'test', 11)
        truncated = evidence()
        truncated['results'] *= 50
        with self.assertRaisesRegex(ValueError, 'result limit'):
            select_evidence(truncated, '工作区', 'test', 11)

    def test_stale_wrong_map_history_alignment(self):
        for changes in ({'map_id': 'other'}, {'historical': True}, {'session_id': ''}, {'ok': False}):
            with self.assertRaises(ValueError):
                select_evidence(dict(evidence(), **changes), '工作区', 'test', 11)
        for now in (12, 8, float('nan')):
            with self.assertRaises(ValueError):
                select_evidence(evidence(), '工作区', 'test', now)
        data = evidence()
        data['results'][0]['alignment']['valid'] = False
        with self.assertRaises(ValueError):
            select_evidence(data, '工作区', 'test', 11)

    def test_unsafe_dynamic_invalid_polygons(self):
        for changes in ({'risk': .8}, {'dynamic': True}, {'traversability': 'avoid'},
                        {'polygon': [[0, 0], [1, 1]]}, {'risk': float('nan')}):
            data = evidence()
            data['results'][0]['fact'].update(changes)
            with self.assertRaises(ValueError):
                select_evidence(data, '工作区', 'test', 11)

    def test_concave_region(self):
        polygon = [[0, 0], [5, 0], [5, 1], [1, 1], [1, 5], [0, 5]]
        self.assertLess(interior_margin(2, 2, polygon), 0)
        self.assertGreater(interior_margin(.5, 2, polygon), 0)
        grid = Grid(80, 80, .1, (-1, -1), 0, [0]*6400)
        points = candidates(polygon, grid, (2, 2), margin=.3)
        self.assertTrue(points)
        self.assertTrue(all(interior_margin(*p, polygon) >= .3 for p in points))

    def test_footprint_unknown_obstacles_and_boundary(self):
        for value in (-1, 99, 100):
            data = [0]*1600
            data[20*40+20] = value
            grid = Grid(40, 40, .1, (0, 0), 0, data)
            self.assertFalse(grid.clear(2.05, 2.05))
            self.assertFalse(grid.clear(2.4, 2.05))
            self.assertTrue(grid.clear(1, 1))
            self.assertFalse(grid.clear(.1, .1))

    def test_rotated_grid(self):
        grid = Grid(40, 40, .1, (10, 20), math.pi/2, [0]*1600)
        self.assertTrue(grid.clear(8, 22))
        self.assertFalse(grid.clear(12, 22))

    def test_candidate_limit_and_margin(self):
        polygon = evidence()['results'][0]['fact']['polygon']
        grid = Grid(60, 60, .1, (-1, -1), 0, [0]*3600)
        points = candidates(polygon, grid, (0, 0))
        self.assertEqual(len(points), 12)
        self.assertTrue(all(interior_margin(*p, polygon) >= .7 for p in points))
        self.assertEqual(points, sorted(points, key=lambda p: math.hypot(*p)))
        with self.assertRaises(ValueError):
            candidates([[0, 0], [1000, 0], [1000, 1000]], grid, (0, 0))


if __name__ == '__main__':
    unittest.main()
