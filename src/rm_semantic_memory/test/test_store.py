import copy
import tempfile
import unittest
from pathlib import Path
from rm_semantic_memory.store import SemanticStore, polygon_distance


def scene(stamp=10):
    return {'map_id': 'room', 'frame_id': 'map', 'stamp': {'sec': stamp, 'nanosec': 0},
            'alignment': {'valid': True}, 'source': 'simulation_ground_truth',
            'regions': [
                {'id': 'work', 'label': 'workspace', 'aliases': ['工作区'], 'risk': .1,
                 'polygon': [[0,0],[4,0],[4,4],[0,4]]},
                {'id': 'crowd', 'label': 'crowd', 'ttl_s': 1., 'dynamic': True, 'risk': .9,
                 'polygon': [[8,0],[9,0],[9,1],[8,1]]}],
            'entities': [{'id': 'box', 'visible': True, 'risk': .7,
                          'pose': {'position': [2,2,0]}}]}


class StoreTests(unittest.TestCase):
    def setUp(self):
        self.store = SemanticStore(':memory:')
        self.store.ingest(scene(), 10)

    def tearDown(self):
        self.store.close()

    def query(self, **kwargs):
        return self.store.query({'map_id': 'room', **kwargs}, 11.5)

    def test_alias_evidence_and_provenance(self):
        r = self.query(text='工作区')['results'][0]
        self.assertEqual(r['fact']['id'], 'work')
        self.assertIn(':region:work', r['evidence_id'])
        self.assertEqual(r['source'], 'simulation_ground_truth')

    def test_bounded_retention_survives_scene_arriving_before_clock(self):
        future=scene();future['stamp']['nanosec']=26_000_000
        self.store.ingest(future,10.)
        self.store.retain_recent(32)
        current=self.store.query({'map_id':'room'},10.)
        self.assertEqual(current['status'],'ok')
        self.assertEqual(current['snapshot_time'],10.)
        self.assertEqual(self.store.query({'map_id':'room'},10.1)['snapshot_time'],10.026)
        self.assertEqual(self.store.query({'map_id':'room'},13.)['status'],'stale')
        for second in range(11,60):self.store.ingest(scene(second),second)
        self.store.retain_recent(32)
        self.assertEqual(self.store.db.execute('SELECT count(*) FROM snapshots').fetchone()[0],32)

    def test_expiration_and_history(self):
        self.assertEqual(self.query(risk_min=.8)['results'], [])
        self.assertEqual(len(self.query(at_time=10.5, risk_min=.8)['results']), 1)
        self.assertEqual(self.store.query({'map_id':'room'}, 13)['status'], 'stale')

    def test_polygon_interior_and_edge_distance(self):
        self.assertEqual(polygon_distance(.1,.1,scene()['regions'][0]['polygon']), 0)
        self.assertEqual(polygon_distance(5,2,scene()['regions'][0]['polygon']), 1)
        r = self.query(kind='region', near={'x':.1,'y':.1,'radius_m':.01})
        self.assertEqual(r['results'][0]['fact']['id'], 'work')

    def test_per_observation_expiry_survives_snapshot_republish(self):
        s = scene(11)
        s['entities'][0].update(observed_at=10.5, ttl_s=1., source='rgbd_visual_observation')
        self.store.ingest(s, 11)
        result = self.store.query({'map_id': 'room', 'kind': 'entity'}, 11.2)['results'][0]
        self.assertEqual(result['observed_at'], 10.5)
        self.assertEqual(result['valid_until'], 11.5)
        self.assertEqual(self.query(kind='entity')['results'], [])
        newer = copy.deepcopy(s)
        newer['stamp']['sec'] = 12
        self.store.ingest(newer, 12)
        self.assertEqual(self.store.query({'map_id': 'room', 'kind': 'entity'}, 12)['results'], [])

    def test_latched_hazard_is_knowledge_not_renewed_camera_evidence(self):
        s=scene(30)
        s.update(source='mts_map_online_semantic_knowledge',map_version={'revision':'v1'},source_session='mts1')
        fire=dict(id='hazard',label='fire_hazard',risk=1.,source='mts_latched_visual_hazard',
            persistence_policy='explicit_clear',observed_at=10.,last_observed_at=10.,
            knowledge_asserted_at=30.,polygon=[[0,0],[1,0],[1,1],[0,1]])
        s['regions']=[fire];s['entities']=[]
        self.store.ingest(s,30.)
        row=self.store.query({'map_id':'room'},30.5)['results'][0]
        self.assertEqual(row['observed_at'],10.)
        self.assertEqual(row['fact']['last_observed_at'],10.)
        self.assertEqual(row['valid_until'],32.)
        self.assertEqual(self.store.query({'map_id':'room'},33.)['status'],'stale')
        s['source']='rgbd_visual_observation';s['stamp']['sec']=34
        self.store.ingest(s,34.)
        self.assertEqual(self.store.query({'map_id':'room'},34.)['results'],[])

    def test_retained_measured_entrance_is_current_knowledge_until_reopened(self):
        s=scene(30)
        s.update(source='mts_map_online_semantic_knowledge',map_version={'revision':'v1'},source_session='mts1')
        entrance=dict(id='blocked_entry',label='杂物堵塞入口',risk=1.,source='registered_rgbd_entrance_geometry',
            persistence_policy='observed_free_space',traversability='blocked',observed_at=10.,
            polygon=[[0,0],[1,0],[1,1],[0,1]])
        s['regions']=[entrance];self.store.ingest(s,30.)
        found=self.store.query({'map_id':'room','kind':'region'},30.)['results']
        self.assertEqual(len(found),1)
        s['regions']=[];s['stamp']['sec']=31;self.store.ingest(s,31.)
        self.assertEqual(self.store.query({'map_id':'room','kind':'region'},31.)['results'],[])

    def test_future_nonfinite_observation_rejected(self):
        for observed in (12., float('nan')):
            s = scene(11)
            s['entities'][0]['observed_at'] = observed
            with self.assertRaises(ValueError):
                self.store.ingest(s, 11)

    def test_removed_and_invisible_entities_do_not_resurface(self):
        s = scene(11); s['entities'][0]['visible'] = False
        self.store.ingest(s,11)
        self.assertEqual(self.query(kind='entity')['results'], [])
        s = scene(12); s['entities'] = []
        self.store.ingest(s,12)
        self.assertEqual(self.store.query({'map_id':'room','kind':'entity'},12)['results'], [])

    def test_map_and_session_isolation(self):
        self.assertEqual(self.query(map_id='other')['status'],'no_snapshot')
        old = self.store.session
        self.store.new_session()
        self.assertEqual(self.query()['status'], 'no_snapshot')
        self.assertTrue(self.query(session_id=old, at_time=10.5)['results'])
        with self.assertRaises(ValueError):
            self.query(session_id=old)

    def test_alignment_invalidation_blocks_unexpired_current_evidence(self):
        invalid = scene(11)
        invalid['alignment'] = dict(valid=False, latched_fault=True,
            reason='live alignment residual exceeds limits; restart required', position_residual_m=.573)
        with self.assertRaises(ValueError):
            self.store.ingest(invalid, 11)
        result = self.store.query({'map_id':'room'}, 11.1)
        self.assertEqual(result['status'], 'invalid_alignment')
        self.assertEqual(result['results'], [])
        self.assertTrue(result['alignment_fault']['latched_fault'])
        self.assertEqual(result['alignment_fault']['position_residual_m'], .573)
        self.assertEqual(self.query(at_time=10.5)['status'], 'ok')
        self.assertEqual(self.query(at_time=11.1)['status'], 'invalid_alignment')
        with self.assertRaisesRegex(ValueError, 'out-of-order'):
            self.store.ingest(scene(10), 11)
        self.store.ingest(scene(12), 12)
        self.assertEqual(self.store.query({'map_id':'room'},12)['status'], 'ok')

    def test_alignment_invalidation_is_fresh_map_and_session_scoped(self):
        invalid = scene(11); invalid['alignment']['valid'] = False
        invalid['map_id'] = 'other'
        with self.assertRaises(ValueError):
            self.store.ingest(invalid, 11)
        self.assertEqual(self.query()['status'], 'ok')
        self.assertEqual(self.store.query({'map_id':'other'},11)['status'], 'invalid_alignment')
        self.store.new_session()
        self.assertEqual(self.store.query({'map_id':'other'},11)['status'], 'no_snapshot')
        invalid['map_id'] = 'room'
        with self.assertRaisesRegex(ValueError, 'stale'):
            self.store.ingest(invalid, 14)
        self.assertFalse(self.store.alignment_blocks)

    def test_invalid_and_reordered_data(self):
        with self.assertRaises(ValueError):
            self.store.ingest(scene(9),10)
        s = scene(11); s['alignment']['valid'] = False
        with self.assertRaises(ValueError):
            self.store.ingest(s,11)
        with self.assertRaises(ValueError):
            self.query(near={'x':float('nan'),'y':0,'radius_m':1})

    def test_persistence_requires_explicit_historical_session(self):
        with tempfile.TemporaryDirectory() as d:
            path = str(Path(d)/'memory.sqlite3')
            first = SemanticStore(path); first.ingest(scene(),10)
            old = first.session; first.close()
            second = SemanticStore(path)
            self.assertEqual(second.query({'map_id':'room'},10)['status'],'no_snapshot')
            self.assertTrue(second.query({'map_id':'room','session_id':old,'at_time':10},10)['results'])
            second.close()


if __name__ == '__main__':
    unittest.main()
