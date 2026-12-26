import math
import sys
import unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from survey_geometry import SurveyGrid


class SurveyGeometryTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):cls.grid=SurveyGrid('src/rm_bnrobot_sim/world/custom_room.world')
    def test_route_stays_clear_and_returns_to_start(self):
        start=(-1.96,-1.85);targets,route=self.grid.route(start)
        self.assertGreater(len(targets),10)
        self.assertLess(math.dist(route[-1],start),.1)
        for a,b in zip([start]+route,route):
            for i in range(21):
                p=(a[0]+(b[0]-a[0])*i/20,a[1]+(b[1]-a[1])*i/20)
                self.assertTrue(self.grid.safe(p),p)
    def test_obstacle_center_cannot_be_a_survey_goal(self):
        self.assertFalse(self.grid.safe((-.96,.717)))
        self.assertEqual(self.grid.path((-1.96,-1.85),(-.96,.717)),[])
