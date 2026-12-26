"""Actual depth-evidence functions + actual MTS memory, synthetic camera frames."""
import copy
import unittest
import numpy as np
from test_mts_map import fixture
from rm_mts_map.online import OnlineSemantics
from rm_visual_perception.surface_evidence import clearance_evidence
from rm_semantic_memory.store import SemanticStore


class RetainedObjects(unittest.TestCase):
    def setUp(self):
        self.model=fixture();self.memory=OnlineSemantics(self.model,'mts-one')
        self.k=np.array([[100.,0.,320.],[0.,100.,240.],[0.,0.,1.]])
        self.samples=[[2.+x,2.+y,2.] for x in (-.08,0.,.08) for y in (-.08,0.,.08)]
        self.record=dict(label='goods',source='rgbd_visual_observation',pose={'position':[2.,2.,2.]},
            ttl_s=1.,surface_samples_map=self.samples,depth_iqr_m=0.)
        self.observe(10.,[self.record]);self.observe(10.2,[self.record])
        self.key=self.memory.active(10.2)[0]['id']

    def observe(self,t,entities=(),depth=None,session='mts-one',mutate=None):
        msg=dict(source='rgbd_visual_observation',source_session='camera-one',map_id='test_map',
            frame_id='map',status='ok',stamp=dict(sec=int(t),nanosec=round((t%1)*1e9)),entities=[])
        for raw in entities:
            obj=copy.deepcopy(raw);obj['observed_at']=t;msg['entities'].append(obj)
        if depth is not None:
            msg['visibility_camera']=dict(intrinsics=self.k.tolist(),translation=[0.,0.,0.],
                quaternion_xyzw=[0.,0.,0.,1.],width=640,height=480,observed_at=t)
            msg['clearance_evidence']=clearance_evidence(depth,self.k,[0.,0.,0.],[0.,0.,0.,1.],
                self.memory.active(t),session,t)
        if mutate:mutate(msg)
        self.memory.ingest(msg,t,100.+t)

    def test_leaving_view_or_missing_detections_never_clears_goods(self):
        version=copy.deepcopy(self.model.version)
        for t in (12.,30.,100.):self.observe(t)
        track=self.memory.active(100.)[0]
        self.assertEqual(track['observed_at'],10.2)
        self.assertFalse(track['visible']);self.assertEqual(track['persistence_policy'],'observed_free_space')
        self.assertTrue(self.memory.blocked_mask(100.).any());self.assertEqual(self.model.version,version)

    def test_three_clear_depth_views_remove_old_occupied_surfaces(self):
        depth=np.full((480,640),4.,dtype=float)
        self.observe(12.,depth=depth);self.observe(12.2,depth=depth)
        self.assertTrue(self.memory.active(12.2))
        self.observe(12.4,depth=depth)
        self.assertEqual(self.memory.active(12.4),[])
        self.assertEqual(self.memory.cleared[-1]['id'],self.key)

    def test_lidar_policy_retains_cargo_as_soft_cost_and_clears_with_depth(self):
        from rm_semantic_navigation.risk import rasterize
        self.memory=OnlineSemantics(self.model,'mts-one','lidar')
        for index,label in enumerate(('goods','drum','pallet','board')):
            record={**self.record,'label':label}
            self.observe(10.+index*.4,[record]);self.observe(10.2+index*.4,[record])
        self.observe(30.)
        records=self.memory.active(30.)
        self.assertEqual(len(records),4)
        self.assertTrue(all(r['risk']==.55 and not r['visible'] for r in records))
        self.assertFalse(self.memory.blocked_mask(30.).any())
        rows=[dict(kind='entity',fact=r,alignment={'valid':True}) for r in records]
        costs=rasterize(rows,100,100,.1,(0.,0.),padding=.5)
        self.assertGreater(max(costs),0);self.assertLess(max(costs),100)
        for t in (31.,31.2,31.4):self.observe(t,depth=np.full((480,640),4.))
        self.assertEqual(self.memory.active(31.4),[])

    def test_lidar_policy_keeps_fire_and_people_hard(self):
        self.memory=OnlineSemantics(self.model,'mts-one','lidar')
        self.observe(10.,[{**self.record,'label':'fire'},{**self.record,'label':'person'}])
        self.observe(10.2,[{**self.record,'label':'fire'},{**self.record,'label':'person'}])
        records=self.memory.active(10.2)
        self.assertEqual({r['label']:r['risk'] for r in records},{'fire':1.,'person':.85})
        self.assertTrue(self.memory.blocked_mask(10.2).any())

    def test_occluders_invalid_depth_and_wrong_session_do_not_clear(self):
        for depth in (np.full((480,640),np.nan),np.ones((480,640)),np.full((480,640),2.)):
            for t in (12.,12.2,12.4):self.observe(t,depth=depth)
            self.assertTrue(self.memory.active(12.4))
        for t in (14.,14.2,14.4):self.observe(t,depth=np.full((480,640),4.),session='old-mts')
        self.assertTrue(self.memory.active(14.4))

    def test_reobserved_object_resets_negative_evidence(self):
        depth=np.full((480,640),4.)
        self.observe(12.,depth=depth);self.observe(12.2,depth=depth)
        self.observe(12.3,[self.record],depth=depth)
        self.observe(12.4,depth=depth);self.observe(12.6,depth=depth)
        self.assertTrue(self.memory.active(12.6))
        self.observe(12.8,depth=depth);self.assertEqual(self.memory.active(12.8),[])

    def test_unmeasured_clear_counts_and_forged_pixels_cannot_clear(self):
        def forge(msg):
            msg['clearance_evidence'][0]['clear_count']=999
            for ray in msg['clearance_evidence'][0]['rays']:ray['pixel']=[10,10]
        for t in (12.,12.2,12.4):self.observe(t,depth=np.full((480,640),4.),mutate=forge)
        self.assertTrue(self.memory.active(12.4))

    def test_people_move_and_expire_but_each_cargo_class_is_retained(self):
        self.memory=OnlineSemantics(self.model,'mts-one')
        for index,label in enumerate(('goods','drum','pallet','board')):
            record={**self.record,'label':label}
            start=10.+3*index
            self.observe(start,[record]);self.observe(start+.2,[record]);self.observe(start+2.)
            self.assertEqual(self.memory.active(start+2.)[-1]['label'],label)
        human={**self.record,'label':'person'}
        self.observe(23.,[human]);human['pose']={'position':[2.2,2.,2.]}
        self.observe(23.2,[human]);track=[r for r in self.memory.active(23.2) if r['label']=='person'][0]
        self.assertEqual(track['motion_state'],'moving')
        self.observe(25.)
        self.assertEqual({r['label'] for r in self.memory.active(25.)},{'goods','drum','pallet','board'})

    def test_retained_risk_is_queryable_without_renewing_visual_timestamp(self):
        regions,entities=self.memory.scene_records(50.)
        scene=self.model.snapshot(50.);scene.update(source='mts_map_online_semantic_knowledge',
            source_session='mts-one',entities=entities,regions=scene['regions']+regions)
        store=SemanticStore(':memory:',max_query_limit=512)
        try:
            store.ingest(scene,50.)
            result=store.query(dict(map_id='test_map',kind='entity',limit=512),50.1)
            self.assertEqual(len(result['results']),1)
            self.assertEqual(result['results'][0]['observed_at'],10.2)
            self.assertGreater(result['results'][0]['valid_until'],50.1)
            self.assertNotEqual(store.query(dict(map_id='test_map'),53.)['status'],'ok')
        finally:store.close()


if __name__=='__main__':unittest.main()
