#!/usr/bin/env python3
"""Test pose ordering, paired coordinate frames, observed free space and unknown cells."""
import importlib.util,tempfile,unittest
from pathlib import Path
import numpy as np
import open3d as o3d
import yaml
ROOT=Path(__file__).resolve().parents[2]
spec=importlib.util.spec_from_file_location('builder',ROOT/'tools/build_prior_map.py');builder=importlib.util.module_from_spec(spec);spec.loader.exec_module(builder)
class PriorMapTest(unittest.TestCase):
 def setUp(self):
  self.tmp=tempfile.TemporaryDirectory();self.addCleanup(self.tmp.cleanup);self.folder=Path(self.tmp.name);self.source=self.folder/'pgo';(self.source/'patches').mkdir(parents=True)
  points=np.array([[2.,0.,.4],[2.,.5,.4],[1.,0.,0.],[1.,-.5,0.]])
  o3d.io.write_point_cloud(str(self.source/'patches/0.pcd'),o3d.geometry.PointCloud(o3d.utility.Vector3dVector(points)))
  self.points=points;self.pose=np.array([3.,-2.,0.,np.cos(np.pi/4),0.,0.,np.sin(np.pi/4)])
  (self.source/'poses.txt').write_text('0.pcd '+' '.join(map(str,self.pose))+'\n')
 def cell(self,grid,meta,x,y):return grid[int(np.floor((y-meta['origin'][1])/meta['resolution'])),int(np.floor((x-meta['origin'][0])/meta['resolution']))]
 def test_rotated_pgo_pair(self):
  grid,meta=builder.build(self.source,self.folder/'prior',resolution=.1)
  cloud=o3d.io.read_point_cloud(str(self.folder/'prior/map.pcd'));expected=self.points@o3d.geometry.get_rotation_matrix_from_quaternion(self.pose[3:]).T+self.pose[:3]
  for point in expected:self.assertLess(np.min(np.linalg.norm(np.asarray(cloud.points)-point,axis=1)),1e-5)
  self.assertEqual(self.cell(grid,meta,3.,0.),0)
  self.assertEqual(self.cell(grid,meta,3.,-1.5),254)
  self.assertIn(205,grid);self.assertTrue(cloud.has_normals())
  self.assertIn('NAV_INITIAL_YAW=1.570796327',(self.folder/'prior/start_pose.env').read_text())
 def test_hba_replaces_both_maps(self):
  pose=np.array([10.,4.,0.,1.,0.,0.,0.]);refined=self.folder/'refined.txt';np.savetxt(refined,pose[None,:])
  grid,meta=builder.build(self.source,self.folder/'refined',poses=refined,resolution=.1)
  self.assertEqual(self.cell(grid,meta,12.,4.),0)
  cloud=o3d.io.read_point_cloud(str(self.folder/'refined/map.pcd'));self.assertGreater(np.asarray(cloud.points)[:,0].min(),10.9)
 def test_bad_pose_count_rejected(self):
  file=self.folder/'bad.txt';np.savetxt(file,np.zeros((2,7)))
  with self.assertRaises(ValueError):builder.build(self.source,self.folder/'bad',poses=file)
if __name__=='__main__':unittest.main()
