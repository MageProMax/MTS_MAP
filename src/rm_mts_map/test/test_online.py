import copy
import unittest
import numpy as np
import json
from types import SimpleNamespace
from std_msgs.msg import String
from test_mts_map import fixture
from rm_mts_map.online import OnlineSemantics
from rm_mts_map.node import MTSNode


def observation(t,label='person',point=(2.,2.,.6)):
    return dict(source='rgbd_visual_observation',map_id='test_map',frame_id='map',status='ok',
        stamp=dict(sec=int(t),nanosec=round((t-int(t))*1e9)),entities=[dict(id='single_frame',label=label,
        source='rgbd_visual_observation',pose={'position':list(point)},observed_at=t,ttl_s=1.,visible=True)])


class OnlineTests(unittest.TestCase):
    def setUp(self):
        self.model=fixture();self.live=OnlineSemantics(self.model)

    def confirm(self,label='person',point=(2.,2.,.6)):
        self.live.ingest(observation(10.,label,point),10.,100.)
        self.assertEqual(self.live.active(10.),[])
        self.live.ingest(observation(10.2,label,point),10.2,100.2)
        return self.live.active(10.2)[0]

    def test_provenance_and_freshness(self):
        for field,value in [('source','gazebo_truth'),('map_id','other'),('frame_id','odom')]:
            msg=observation(10.);msg[field]=value
            with self.assertRaises(ValueError):self.live.ingest(msg,10.)
        with self.assertRaises(ValueError):self.live.ingest(observation(10.),12.)
        self.assertFalse(self.live.ready(10.,100.))

    def test_rejected_old_packet_never_renews_or_poisons_fresh_valid_evidence(self):
        self.confirm();stamp=self.live.frame_stamp;receipt=self.live.received_wall
        fake=SimpleNamespace(online=self.live,now=lambda:10.4,decode=lambda m:json.loads(m.data))
        MTSNode.on_vision(fake,String(data=json.dumps(observation(7.))))
        self.assertTrue(self.live.ready(10.4,100.4))
        self.assertEqual((self.live.frame_stamp,self.live.received_wall),(stamp,receipt))
        self.assertEqual(self.live.rejected_frame_count,1)
        self.assertFalse(self.live.ready(12.,103.))
        bad=observation(10.4);bad['map_id']='other'
        MTSNode.on_vision(fake,String(data=json.dumps(bad)))
        self.assertFalse(self.live.ready(10.4,100.4),'wrong-map source must still fail closed')

    def test_tracking_ttl_and_no_republication_renewal(self):
        record=self.confirm();key=record['id'];version=copy.deepcopy(self.model.version)
        self.live.ingest(observation(10.3,point=(2.1,2.,.6)),10.3,100.3)
        self.assertEqual(self.live.active(10.3)[0]['id'],key)
        self.assertEqual(self.live.active(10.3)[0]['region_ids'],['left'])
        self.assertTrue(self.live.ready(10.4,100.4))
        self.live.ingest(observation(10.3),11.2,101.2)
        self.assertEqual(self.live.active(11.31),[])
        self.assertFalse(self.live.blocked_mask(11.31).any())
        self.assertEqual(self.model.version,version)
        self.assertFalse(self.live.ready(12.,103.))

    def test_fire_latch_preserves_observation_time_and_explicit_clear(self):
        record=self.confirm('fire');key=record['id']
        regions,entities=self.live.scene_records(100.)
        self.assertEqual(entities,[])
        self.assertEqual(regions[0]['last_observed_at'],10.2)
        self.assertEqual(regions[0]['knowledge_asserted_at'],100.)
        self.assertTrue(self.live.blocked_mask(100.).any())
        self.assertFalse(self.live.active(100.)[0]['visible'])
        self.live.clear_hazard(key)
        self.assertEqual(self.live.active(100.),[])

    def test_masks_reject_live_collision_without_mutating_static_map(self):
        self.confirm('goods')
        path=[[1.,2.],[2.8,2.]]
        self.model.query(dict(operation='validate_path',path=path))
        with self.assertRaises(ValueError):
            self.model.query(dict(operation='validate_path',path=path),self.live.blocked_mask(10.2))
        self.model.query(dict(operation='validate_path',path=path))
        self.assertGreater(np.count_nonzero(self.live.blocked_mask(10.2)),10)

    def test_goods_already_in_prior_geometry_are_not_new_hazards(self):
        self.confirm('goods',(3.45,1.,.4))
        self.assertTrue(self.live.active(10.2)[0]['prior_geometry_present'])
        self.assertFalse(self.live.blocked_mask(10.2).any())


if __name__=='__main__':unittest.main()
