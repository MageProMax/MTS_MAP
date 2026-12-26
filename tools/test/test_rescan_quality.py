import math
import sys
import unittest
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from check_rescan import fit_planar
from alignment_quality import evaluate


class RescanQualityTests(unittest.TestCase):
    def test_frozen_calibration_exposes_held_out_displacement(self):
        world=np.array([[0,0],[1,0],[0,1],[2,2.]])
        angle=.4;c,s=math.cos(angle),math.sin(angle)
        mapped=world@np.array([[c,s],[-s,c]])+[2.,3.]
        transform=fit_planar(world,mapped)
        self.assertAlmostEqual(transform['yaw'],angle)
        self.assertAlmostEqual(transform['translation_xy'][0],2.)
        checkpoints=[dict(world=world[i].tolist(),map=(mapped[i]+[.25,0]).tolist()) for i in range(3)]
        self.assertAlmostEqual(evaluate(dict(**transform,checkpoints=checkpoints))['rmse_m'],.25)
    def test_degenerate_calibration_is_rejected(self):
        with self.assertRaises(ValueError):fit_planar([[0,0],[1,0],[2,0]],[[0,0],[1,0],[2,0]])
