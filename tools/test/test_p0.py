import json
import math
import tempfile
import unittest
from pathlib import Path
import cv2
import numpy as np
from observed_map import build
from alignment_quality import evaluate
from alignment_monitor import consistency


class P0Tests(unittest.TestCase):
    def test_occlusion_unknown_endpoint_and_preserved_output(self):
        with tempfile.TemporaryDirectory() as folder:
            root=Path(folder); (root/'patches').mkdir()
            (root/'poses.txt').write_text('a.pcd 0 0 0 1 0 0 0\n')
            (root/'patches/a.pcd').write_text('FIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nPOINTS 3\nDATA ascii\n1 0 0.3\n2 0 0.3\n0 2 2\n')
            report=build(root,root/'out',res=.1,lidar_origin=(0,0,.3))
            grid=np.flipud(cv2.imread(str(root/'out/map.pgm'),cv2.IMREAD_GRAYSCALE))
            import yaml
            info=yaml.safe_load((root/'out/map.yaml').read_text()); ox,oy=info['origin'][:2]
            def at(x,y):return grid[math.floor((y-oy)/.1),math.floor((x-ox)/.1)]
            self.assertEqual(at(.5,0),254)
            self.assertEqual(at(1,0),0)
            self.assertEqual(at(1.5,0),205)
            self.assertEqual(at(0,1),205)
            self.assertGreater(report['unknown_cells'],0)
            with self.assertRaises(ValueError):build(root,root/'out')

    def test_held_out_residual(self):
        data={'translation_xy':[1,2],'yaw':0.,'checkpoints':[{'world':[i,0],'map':[i+1.1,2]} for i in range(3)]}
        self.assertAlmostEqual(evaluate(data)['rmse_m'],.1)
        with self.assertRaises(ValueError):evaluate(dict(data,checkpoints=[]))
        data['checkpoints'][0]['map'][0]=float('nan')
        with self.assertRaises(ValueError):evaluate(data)

    def test_observed_artifact_contains_all_three_states(self):
        grid=cv2.imread('tools/tests/fixtures/observed/map.pgm',0)
        self.assertEqual(set(np.unique(grid)),{0,205,254})
        report=json.loads(Path('tools/tests/fixtures/observed/expected.json').read_text())
        self.assertEqual(int((grid==205).sum()),report['unknown_cells'])

    def test_live_alignment_jump_and_angle_wrap(self):
        self.assertTrue(consistency((1,2,0),(3,4,math.pi),(4,6,-math.pi))['valid'])
        self.assertFalse(consistency((1,2,0),(3,4,0),(5,6,0))['valid'])
        self.assertFalse(consistency((1,2,0),(3,4,0),(4,6,.5))['valid'])
        with self.assertRaises(ValueError):consistency((float('nan'),2,0),(0,0,0),(0,0,0))
