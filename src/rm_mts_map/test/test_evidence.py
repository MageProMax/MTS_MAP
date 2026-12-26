import copy
import unittest

from rm_semantic_memory.store import SemanticStore
from rm_semantic_navigation.grounding import alignment_margin,region_signature
from rm_task_agent.planning import catalog,refresh_check
from test_mts_map import fixture


class EvidenceTests(unittest.TestCase):
    def test_mts_scene_roundtrips_through_existing_memory_and_catalog(self):
        model=fixture();store=SemanticStore(':memory:')
        try:
            snapshot=model.snapshot(10.);snapshot['source_session']='source-one'
            store.ingest(snapshot,10.)
            result=store.query(dict(map_id=model.map_id,limit=50),10.)
            rows=catalog(result,model.map_id,10.)
            self.assertIn('left',rows);self.assertIn('right',rows)
            self.assertEqual(rows['left']['map_version'],model.version)
            self.assertEqual(rows['left']['source_session'],'source-one')
            self.assertEqual(alignment_margin(rows['left']['alignment'],True),0.)
        finally:store.close()

    def test_closure_version_invalidates_planned_steps_even_without_time_advance(self):
        model=fixture();store=SemanticStore(':memory:')
        try:
            store.ingest(model.snapshot(10.),10.)
            original=store.query(dict(map_id=model.map_id,limit=50),10.)
            old=catalog(original,model.map_id,10.)
            model.close_portal('door',True,copy.deepcopy(model.version))
            store.ingest(model.snapshot(10.),10.)
            current=store.query(dict(map_id=model.map_id,limit=50),10.)
            new=catalog(current,model.map_id,10.)
            self.assertNotEqual(original['session_id'],current['session_id'])
            self.assertNotEqual(old['right']['evidence_id'],new['right']['evidence_id'])
            with self.assertRaises(ValueError):refresh_check(old,new,[dict(region_id='right')])
            self.assertEqual(store.query(dict(map_id=model.map_id,expected_map_version=original['map_version']),10.)['status'],'map_version_changed')
            self.assertEqual(store.query(dict(map_id=model.map_id,session_id=original['session_id'],at_time=10.),10.)['status'],'ok')
        finally:store.close()

    def test_unavailable_live_map_immediately_blocks_old_current_evidence(self):
        model=fixture();store=SemanticStore(':memory:')
        try:
            store.ingest(model.snapshot(10.),10.)
            with self.assertRaises(ValueError):store.ingest(model.snapshot(10.1,False,'geometry changed'),10.1)
            self.assertEqual(store.query(dict(map_id=model.map_id),10.1)['status'],'invalid_alignment')
        finally:store.close()

    def test_source_restart_changes_signature(self):
        model=fixture();store=SemanticStore(':memory:')
        try:
            snapshot=model.snapshot(10.);snapshot['source_session']='one';store.ingest(snapshot,10.)
            first=store.query(dict(map_id=model.map_id,kind='region'),10.)['results'][0]
            snapshot=model.snapshot(10.);snapshot['source_session']='two';store.ingest(snapshot,10.)
            second=store.query(dict(map_id=model.map_id,kind='region'),10.)['results'][0]
            self.assertNotEqual(region_signature(first),region_signature(second))
            self.assertNotEqual(first['evidence_id'],second['evidence_id'])
        finally:store.close()

    def test_unverified_map_native_binding_is_rejected(self):
        alignment=fixture().snapshot(10.)['alignment']
        alignment['binding_verified']=False
        with self.assertRaises(ValueError):alignment_margin(alignment,True)


if __name__=='__main__':unittest.main()
