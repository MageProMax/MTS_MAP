import unittest
import numpy as np
from scene_geometry_quality import evaluate,compose


class GeometryQualityTests(unittest.TestCase):
    def test_fixed_transform_residual_is_not_refitted(self):
        faces=[dict(id='a',wall='a',center=[0,2],tangent=[0,1],normal=[1,0],length=4,z_bounds=[0,2.5]),
               dict(id='b',wall='b',center=[5,2],tangent=[0,1],normal=[1,0],length=4,z_bounds=[0,2.5]),
               dict(id='c',wall='c',center=[2.5,0],tangent=[1,0],normal=[0,1],length=5,z_bounds=[0,2.5])]
        world=np.array([[.1,y,2.] for y in np.linspace(.5,3.5,40)]+[[5.1,y,2.] for y in np.linspace(.5,3.5,40)]+[[x,.2,2.] for x in np.linspace(.5,4.5,40)])
        cloud=world.copy();cloud[:,:2]+=[1.,2.]
        report=evaluate(cloud,faces,{'translation_xy':[1,2],'yaw':0.},min_points=10)
        self.assertFalse(report['transform_fitted'])
        self.assertAlmostEqual(report['point_to_surface_rmse_m'],np.sqrt((.01+.01+.04)/3))
        self.assertIsNone(report['independent_landmark_rmse_m'])
        self.assertEqual(report['matched_points'],120)
    def test_rotated_world_to_map_is_inverted_without_fitting(self):
        angle=.6;c,s=np.cos(angle),np.sin(angle)
        faces=[dict(id=str(i),wall=str(i),center=[i*5.,2.],tangent=[0,1],normal=[1,0],length=4,z_bounds=[0,2.5]) for i in range(3)]
        world=np.array([[i*5.+.1,y,2.] for i in range(3) for y in np.linspace(.5,3.5,40)])
        cloud=world.copy();cloud[:,:2]=world[:,:2]@np.array([[c,s],[-s,c]])+[1.,2.]
        report=evaluate(cloud,faces,{'translation_xy':[1,2],'yaw':angle},min_points=10)
        self.assertAlmostEqual(report['point_to_surface_rmse_m'],.1)
        self.assertEqual(report['matched_points'],120)
    def test_missing_coverage_is_rejected(self):
        with self.assertRaises(ValueError):evaluate(np.array([[0.,0.,0.]]),[],{'translation_xy':[0,0],'yaw':0.})
    def test_planar_pose_composition(self):
        p=compose([1,2,0,0,0,np.pi/2],[2,0,0,0,0,0])
        self.assertAlmostEqual(p[0],1.);self.assertAlmostEqual(p[1],4.)
