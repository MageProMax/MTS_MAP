import copy
import json
import math
from pathlib import Path
import tempfile
import unittest

import numpy as np
from PIL import Image
import yaml

from rm_mts_map.bundle import load_bundle,write_bundle
from rm_mts_map.metric import MetricGrid,load_map,validate_polygon
from rm_mts_map.model import MTSMap


def fixture(disconnected=False,angle=0.):
    data=np.zeros((40,70),dtype=np.int8)
    data[[0,-1],:]=100;data[:,[0,-1]]=100
    data[:,34:36]=100
    if not disconnected:data[14:27,34:36]=0
    grid=MetricGrid(data,.1,[0.,0.,angle])
    def polygon(vertices):
        return [[math.cos(angle)*x-math.sin(angle)*y,math.sin(angle)*x+math.cos(angle)*y] for x,y in vertices]
    portal=dict(id='door',label='door',aliases=['门口'],position=grid.world((20,35)),
        polygon=polygon([[2.5,1.3],[4.5,1.3],[4.5,2.7],[2.5,2.7]]),
        gate_polygon=polygon([[3.4,1.3],[3.6,1.3],[3.6,2.7],[3.4,2.7]]))
    semantic=dict(map_id='test_map',frame_id='map',binding=dict(method='map_native_annotations',
        metric_revision=grid.revision,pcd_sha256='a'*64,position_uncertainty_m=0.),
        regions=[dict(id='left',label='left',aliases=['左室'],polygon=polygon([[.3,.3],[3.1,.3],[3.1,3.7],[.3,3.7]])),
                 dict(id='right',label='right',aliases=['右室'],polygon=polygon([[3.9,.3],[6.7,.3],[6.7,3.7],[3.9,3.7]]))],
        portals=[] if disconnected else [portal])
    return MTSMap(grid,semantic,'a'*64,.2,.8)


class MetricTests(unittest.TestCase):
    def test_map_yaml_pixel_orientation_thresholds_and_unknown(self):
        with tempfile.TemporaryDirectory() as folder:
            root=Path(folder)
            Image.fromarray(np.array([[0,205,254],[254,254,0]],dtype=np.uint8)).save(root/'map.pgm')
            config=dict(image='map.pgm',resolution=.1,origin=[1.,2.,.2],negate=0,free_thresh=.196,occupied_thresh=.65)
            (root/'map.yaml').write_text(yaml.safe_dump(config))
            grid,_=load_map(root/'map.yaml')
            np.testing.assert_array_equal(grid.data,[[0,0,100],[100,-1,0]])
            self.assertEqual(grid.cell(grid.world((1,1))),(1,1))

    def test_rotated_grid_roundtrip(self):
        model=fixture(angle=.73)
        for cell in ((0,0),(20,35),(39,69)):
            self.assertEqual(model.grid.cell(model.grid.world(cell)),cell)

    def test_unknown_and_boundary_reduce_clearance(self):
        data=np.zeros((20,20),dtype=np.int8);data[:,10]=-1
        grid=MetricGrid(data,.1,[0,0,0]);mask=grid.safe_mask(.2)
        self.assertFalse(mask[10,10]);self.assertFalse(mask[10,9]);self.assertFalse(mask[0,5])
        self.assertTrue(mask[10,5])

    def test_supercover_rejects_diagonal_corner_shortcut(self):
        grid=MetricGrid(np.zeros((10,10),dtype=np.int8),.1,[0,0,0])
        mask=np.ones((10,10),dtype=bool);mask[3,4]=False
        with self.assertRaises(ValueError):grid.validate_path([grid.world((3,3)),grid.world((4,4))],mask)

    def test_path_checks_segments_not_only_vertices(self):
        model=fixture()
        with self.assertRaises(ValueError):model.grid.validate_path([[1.,.8],[6.,.8]],model.mask)

    def test_terminal_corner_does_not_trace_beyond_goal(self):
        grid=MetricGrid(np.zeros((800,800),dtype=np.int8),.05,[-20.,-20.,0.])
        a=[.05000029876828194,8.750000428408384];b=[0.,8.8]
        cells=list(grid.segment_cells(a,b))
        self.assertIn(grid.cell(b),cells)
        self.assertLessEqual(len(cells),8)
        self.assertTrue(all(574<=r<=576 and 399<=c<=401 for r,c in cells))
        # Apply the same requirement in each direction at a terminal corner.
        for dx,dy in ((.049,.049),(.049,-.049),(-.049,.049),(-.049,-.049)):
            cells=list(grid.segment_cells([dx,dy],[0.,0.]))
            self.assertLessEqual(len(cells),8)

    def test_invalid_geometry(self):
        for polygon in ([[[0,0],[1,1],[0,1],[1,0]]],):
            with self.assertRaises(ValueError):validate_polygon(polygon[0])
        with self.assertRaises(ValueError):MetricGrid([[2]],.1,[0,0,0])
        with self.assertRaises(ValueError):MetricGrid([[0]],float('nan'),[0,0,0])


class TopologyTests(unittest.TestCase):
    def test_every_edge_has_safe_real_path_and_connected_endpoints(self):
        model=fixture()
        self.assertGreater(len(model.graph['edges']),0)
        for edge in model.graph['edges']:
            self.assertEqual(edge['path'][0],model.nodes[edge['source']]['position'])
            self.assertEqual(edge['path'][-1],model.nodes[edge['target']]['position'])
            self.assertTrue(model.grid.validate_path(edge['path'],model.mask))
            self.assertGreater(edge['available_width_lower_bound_m'],.4)

    def test_extraction_is_deterministic(self):
        a,b=fixture(),fixture()
        self.assertEqual(a.version,b.version);self.assertEqual(a.graph,b.graph)

    def test_disconnected_components_not_linked_by_nearness(self):
        model=fixture(disconnected=True)
        self.assertEqual(model.graph['components'],2)
        with self.assertRaisesRegex(ValueError,'disconnected'):model.route([1.,2.],'右室')

    def test_route_respects_wall_and_uses_graph_edges(self):
        model=fixture()
        route=model.route([.6,.6],goal=[6.4,.6])
        self.assertTrue(route['reachable']);self.assertGreater(route['length_m'],5.8)
        self.assertTrue(any(p[1]>1.4 for p in route['path']))
        self.assertTrue(model.grid.validate_path(route['path'],model.mask))

    def test_closing_gate_disconnects_room_and_invalidates_old_version(self):
        model=fixture();old=copy.deepcopy(model.version)
        original=model.route([1.,2.],'right')
        model.close_portal('door',True,old)
        self.assertNotEqual(old,model.version)
        self.assertEqual(model.graph['components'],2)
        with self.assertRaisesRegex(ValueError,'disconnected'):model.route([1.,2.],'right')
        with self.assertRaisesRegex(ValueError,'version changed'):
            model.query(dict(operation='validate_path',path=original['path'],expected_version=old))
        with self.assertRaises(ValueError):model.query(dict(operation='validate_path',path=original['path']))
        model.close_portal('door',False,copy.deepcopy(model.version))
        self.assertTrue(model.route([1.,2.],'right')['reachable'])

    def test_gate_update_is_idempotent_and_requires_boolean(self):
        model=fixture();version=copy.deepcopy(model.version)
        model.close_portal('door',False,version)
        self.assertEqual(version,model.version)
        with self.assertRaises(ValueError):model.close_portal('door',1,version)
        with self.assertRaises(ValueError):model.close_portal('door',True,None)

    def test_avoidance_constraint_is_physical_not_name_matching(self):
        model=fixture()
        with self.assertRaisesRegex(ValueError,'disconnected'):
            model.route([1.,2.],'right',forbidden_regions=['门口'])

    def test_region_arrival_uses_current_location_in_region(self):
        model=fixture()
        route=model.route([1.,2.],'left')
        self.assertEqual(route['length_m'],0.)

    def test_rotation_preserves_route_clearance(self):
        model=fixture(angle=.73)
        route=model.route(model.grid.world((8,8)),'right')
        self.assertTrue(model.grid.validate_path(route['path'],model.mask))


class SemanticsTests(unittest.TestCase):
    def test_ambiguous_aliases_require_clarification(self):
        model=fixture();raw=copy.deepcopy(model.semantic)
        raw['regions'][0]['aliases'].append('同名');raw['regions'][1]['aliases'].append('同名')
        model=MTSMap(model.grid,raw,'a'*64,.2,.8)
        with self.assertRaisesRegex(ValueError,'ambiguous'):model.match('同名')

    def test_map_and_pcd_binding_must_match(self):
        model=fixture()
        with self.assertRaisesRegex(ValueError,'PCD binding'):MTSMap(model.grid,model.semantic,'b'*64,.2,.8)
        raw=copy.deepcopy(model.semantic);raw['binding']['metric_revision']='b'*64
        with self.assertRaisesRegex(ValueError,'metric_revision'):MTSMap(model.grid,raw,'a'*64,.2,.8)

    def test_queries_locate_neighbors_relations_and_near(self):
        model=fixture()
        self.assertEqual(model.query(dict(operation='locate',point=[1.,2.]))['regions'],['left'])
        self.assertTrue(model.query(dict(operation='neighbors',target='left'))['node_id'])
        self.assertTrue(model.query(dict(operation='relations',target='门口'))['note'])
        self.assertTrue(model.query(dict(operation='near',target='门口'))['candidates'])

    def test_snapshot_does_not_fabricate_calibration_measurements(self):
        model=fixture();snapshot=model.snapshot(10.25)
        self.assertEqual(snapshot['alignment']['method'],'map_native_annotations')
        self.assertNotIn('sample_count',snapshot['alignment']['quality'])
        self.assertEqual(snapshot['stamp'],dict(sec=10,nanosec=250000000))
        self.assertFalse(snapshot['entities'])

    def test_registered_object_approach_and_containment(self):
        model=fixture();raw=copy.deepcopy(model.semantic)
        raw['entities']=[dict(id='table',label='table',aliases=['桌子'],position=[5.,2.,.5],radius=.3)]
        model=MTSMap(model.grid,raw,'a'*64,.2,.8)
        self.assertEqual(model.query(dict(operation='relations',target='table'))['inside'],['right'])
        route=model.route([1.,2.],'table')
        self.assertGreaterEqual(math.dist(route['path'][-1],[5.,2.]),.75)
        self.assertEqual(model.snapshot(10)['entities'][0]['visibility_semantics'],'registered_static_knowledge_not_camera_visibility')

    def test_bundle_integrity_portability_and_no_overwrite(self):
        model=fixture()
        with tempfile.TemporaryDirectory() as folder:
            root=Path(folder)/'bundle';sources=dict(pcd_sha256='a'*64)
            write_bundle(model,sources,root)
            restored,_=load_bundle(root)
            self.assertEqual(restored.version,model.version)
            with self.assertRaises(ValueError):write_bundle(model,sources,root)
            (root/'graph.json').write_text('{}')
            with self.assertRaisesRegex(ValueError,'integrity'):load_bundle(root)

    def test_closed_gate_bundle_keeps_the_closure(self):
        model=fixture();model.close_portal('door',True,copy.deepcopy(model.version))
        with tempfile.TemporaryDirectory() as folder:
            root=Path(folder)/'closed'
            write_bundle(model,dict(pcd_sha256='a'*64),root)
            restored,_=load_bundle(root)
            self.assertEqual(restored.closed,{'door'})
            self.assertEqual(restored.version,model.version)
            with self.assertRaises(ValueError):restored.route([1.,2.],'right')


if __name__=='__main__':unittest.main()
