import unittest
from rm_semantic_memory.qa import Clarification, parse_question, question_time, answer_from_evidence
from rm_semantic_memory.store import SemanticStore


FACTS = [dict(id='work', label='workspace', aliases=['工作区'], risk=.1,
              polygon=[[0,0],[4,0],[4,4],[0,4]]),
         dict(id='crowd', label='crowd', aliases=['人群'], risk=.85,
              polygon=[[1,0],[2,0],[2,1],[1,1]], ttl_s=1., source='virtual_simulation_region')]


class QATests(unittest.TestCase):
    def test_named_location(self):
        q,_ = parse_question('工作区在哪里？', FACTS)
        self.assertEqual(q['text'], '工作区')

    def test_nearby_risk_and_explicit_radius(self):
        q,a = parse_question('附近2米内有哪些高风险区域？',FACTS,{'x':0,'y':1})
        self.assertEqual(q['risk_min'],.7)
        self.assertEqual(q['near'],dict(x=0.,y=1.,radius_m=2.))
        self.assertTrue(a)

    def test_missing_position_and_unknown_name(self):
        for text in ('附近有哪些区域？','药房在哪里？','药房区域在哪里？','工作区今天发生了什么？'):
            with self.assertRaises(Clarification):
                parse_question(text,FACTS)

    def test_unsupported_or_ambiguous_intents(self):
        for text in ('带我去工作区','不要高风险区域','为什么工作区风险低','工作区和人群在哪里','最近的区域'):
            with self.assertRaises(Clarification):
                parse_question(text,FACTS)

    def test_historical_time(self):
        self.assertEqual(question_time('5秒前有哪些区域',100),95)
        for text in ('刚才有哪些区域','未来有哪些区域','200秒前有哪些区域'):
            with self.assertRaises(Clarification):
                question_time(text,100)

    def test_answer_citations_are_backed_by_retrieval(self):
        store=SemanticStore(':memory:')
        store.ingest(dict(map_id='test',frame_id='map',alignment={'valid':True},
                          stamp=dict(sec=10,nanosec=0),regions=FACTS,entities=[]),10)
        result=store.query(dict(map_id='test',text='工作区'),10.5)
        answer=answer_from_evidence(result,'工作区在哪里')
        self.assertEqual(answer['citations'][0]['evidence_id'],result['results'][0]['evidence_id'])
        self.assertIn('工作区',answer['answer'])
        self.assertNotIn('crowd',answer['answer'])
        self.assertEqual(answer['backend'],'deterministic_template')
        expired=answer_from_evidence(store.query(dict(map_id='test'),13),'有哪些区域')
        self.assertEqual(expired['citations'],[])
        self.assertIn('过期',expired['answer'])
        store.close()


if __name__=='__main__':
    unittest.main()
