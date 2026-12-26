import copy
import math
import unittest
from test_grounding import evidence
from rm_semantic_navigation.grounding import (Grid,select_evidence,alignment_margin,object_candidates,goal_is_safe,path_score,region_signature,candidates)
from rm_semantic_navigation.risk import rasterize
from rm_semantic_memory.store import SemanticStore


def object_row():
    row=evidence()['results'][0]
    row.update(kind='entity',source='fixture',fact=dict(id='box',label='box',aliases=['箱子'],visible=True,dynamic=False,radius=.5,risk=.7,pose={'position':[2.,2.,0.]}))
    return row


class EnhancementTests(unittest.TestCase):
    def test_object_standoff_unknown_and_moving_evidence(self):
        row=object_row(); response=evidence();response['results']=[row]
        self.assertEqual(select_evidence(response,'箱子','test',11.,'entity'),row)
        grid=Grid(100,100,.1,(-2,-2),0,[0]*10000)
        pts=object_candidates(row,grid,(0,0))
        self.assertEqual(len(pts),12)
        self.assertTrue(all(goal_is_safe(row,grid,p) for p in pts))
        self.assertFalse(goal_is_safe(row,grid,(2.,2.)))
        row['fact']['dynamic']=True
        with self.assertRaises(ValueError):select_evidence(response,'箱子','test',11.,'entity')
        row['fact']['dynamic']=False;row['fact']['confidence']=.3
        with self.assertRaises(ValueError):select_evidence(response,'箱子','test',11.,'entity')

    def test_alignment_quality_rejection_and_margin(self):
        quality=dict(sample_count=10,max_translation_deviation_m=.2,max_yaw_deviation_rad=.01)
        a={'valid':True,'quality':quality}
        self.assertEqual(alignment_margin(a),.2)
        with self.assertRaises(ValueError):alignment_margin({'valid':True},require_quality=True)
        for k,v in [('sample_count',1),('max_translation_deviation_m',.31),('max_yaw_deviation_rad',.2),('held_out_rmse_m',.5)]:
            with self.assertRaises(ValueError):alignment_margin(dict(a,quality=dict(quality,**{k:v})))

    def test_path_sampling_and_risk_scoring(self):
        grid=Grid(100,100,.1,(-2,-2),0,[0]*10000)
        clear=path_score([(0,0),(4,0)],grid)
        self.assertAlmostEqual(clear['length_m'],4.)
        ix,iy=40,20;grid.data[iy*100+ix]=100
        with self.assertRaises(ValueError):path_score([(0,0),(4,0)],grid)
        grid.data[iy*100+ix]=-1
        with self.assertRaises(ValueError):path_score([(0,0),(4,0)],grid)
        grid.data=[40]*10000
        self.assertGreater(path_score([(0,0),(4,0)],grid)['score'],clear['score'])

    def test_raster_overlap_and_rotated_origin(self):
        row=object_row();low=evidence()['results'][0]
        data=rasterize([low,row],80,80,.1,(-2,-2))
        self.assertEqual(data[40*80+40],100)
        self.assertEqual(data[5*80+5],0)
        rotated=rasterize([row],80,80,.1,(6,-2),math.pi/2)
        self.assertEqual(rotated[40*80+40],100)
        self.assertEqual(rasterize([],80,80,.1,(-2,-2)),[0]*6400)

    def test_ttl_republish_does_not_restore_risk(self):
        store=SemanticStore(':memory:')
        try:
            scene=dict(map_id='test',frame_id='map',stamp={'sec':10,'nanosec':0},alignment={'valid':True},regions=[],entities=[object_row()['fact']])
            scene['entities'][0].update(observed_at=10.,ttl_s=1.)
            store.ingest(scene,10.)
            self.assertEqual(len(store.query({'map_id':'test','limit':50},10.5)['results']),1)
            scene['stamp']['sec']=11;store.ingest(scene,11.)
            self.assertEqual(store.query({'map_id':'test','limit':50},11.)['results'],[])
        finally:store.close()

    def test_object_geometry_change_signature(self):
        a=object_row();b=copy.deepcopy(a);b['fact']['pose']['position'][0]+=.2
        self.assertNotEqual(region_signature(a),region_signature(b))

    def test_bounded_region_candidates_cover_far_side(self):
        grid=Grid(120,100,.1,(-2,-2),0,[0]*12000)
        points=candidates([[0,0],[8,0],[8,6],[0,6]],grid,(-1,0))
        self.assertEqual(len(points),12)
        self.assertTrue(any(x>6 and y>4 for x,y in points))

    def test_nav2_inflation_is_not_applied_twice(self):
        data=[0]*1600;data[20*40+20]=99
        grid=Grid(40,40,.1,(0,0),0,data,inflated=True)
        self.assertFalse(grid.clear(2.05,2.05))
        self.assertTrue(grid.clear(2.4,2.05))
        grid.data[20*40+20]=100
        self.assertFalse(grid.clear(2.4,2.05))
        grid.data[20*40+20]=-1
        self.assertFalse(grid.clear(2.4,2.05))
