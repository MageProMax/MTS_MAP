#!/usr/bin/env python3
"""Regression tests for map origin, occupancy semantics, and CLI zero values."""
import importlib.util
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

import cv2
import numpy as np
import open3d as o3d
import yaml

ROOT = Path(__file__).resolve().parents[2]
SOURCE = ROOT / 'src/rm_bnrobot_function/src'
spec = importlib.util.spec_from_file_location('pcd2map', SOURCE / 'pcd2map.py')
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


class MapToolsTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.folder = Path(self.tmp.name)
        self.pcd = self.folder / 'input.pcd'
        # Non-integral extent exposes the previous top-edge quantization error.
        self.points = np.array([[0, 0, 0], [0.1, 0.09, 0], [0.2, 0.21, 0],
                                [0.3, 0.23, 0], [4, 4, -0.2]], dtype=float)
        cloud = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(self.points))
        self.assertTrue(o3d.io.write_point_cloud(str(self.pcd), cloud))

    def test_grid_origin_and_unknown_background(self):
        module.pcd2occupancy_grid(self.pcd, self.folder, 0.1, 0, 0)
        grid = cv2.imread(str(self.folder / 'map.pgm'), cv2.IMREAD_GRAYSCALE)
        config = yaml.safe_load((self.folder / 'map.yaml').read_text())
        for x, y, _ in self.points[:4]:
            row = grid.shape[0] - 1 - int((y-config['origin'][1])/0.1)
            col = int((x-config['origin'][0])/0.1)
            self.assertEqual(grid[row, col], 0)
        self.assertIn(205, grid)
        probability = (255-205)/255
        self.assertGreater(probability, config['free_thresh'])
        self.assertLess(probability, config['occupied_thresh'])

    def test_cli_zero_overrides_yaml(self):
        config = self.folder / 'config.yaml'
        config.write_text(yaml.safe_dump({'pcd_path': str(self.pcd),
                                          'save_dir': str(self.folder),
                                          'z_min': -0.5, 'z_max': 1.5}))
        subprocess.run([sys.executable, str(SOURCE/'pcd2map.py'), '--params', str(config),
                        '--res', '0.1', '--z-min', '0', '--z-max', '0', '--assume-free'],
                       check=True, capture_output=True)
        grid = cv2.imread(str(self.folder/'map.pgm'), cv2.IMREAD_GRAYSCALE)
        self.assertLess(grid.shape[0], 5)  # Negative-height outlier was excluded.
        self.assertIn(254, grid)
        self.assertNotIn(205, grid)

    def test_invalid_resolution(self):
        for resolution in (0, -1, float('nan')):
            with self.assertRaises(ValueError):
                module.pcd2occupancy_grid(self.pcd, self.folder, resolution)

    def test_normals_explicit_paths(self):
        output = self.folder/'normals.pcd'
        subprocess.run([sys.executable, str(SOURCE/'add_normal.py'), str(self.pcd), str(output)],
                       check=True, capture_output=True)
        cloud = o3d.io.read_point_cloud(str(output))
        self.assertEqual(len(cloud.points), len(self.points))
        self.assertTrue(cloud.has_normals())


if __name__ == '__main__':
    unittest.main()
