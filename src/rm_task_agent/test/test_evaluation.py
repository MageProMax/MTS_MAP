import json
import unittest
from pathlib import Path
from rm_task_agent.planning import catalog,validate_plan,prompt_payload
from rm_task_agent.evaluation import evaluate_case,summarize


class EvaluationTests(unittest.TestCase):
    def setUp(self):
        self.fixture=json.loads((Path(__file__).parents[1]/'evaluation/tasks.json').read_text())
        self.rows=catalog(self.fixture['catalog'],'benchmark',11.)
    def test_fixture_covers_plans_and_clarifications(self):
        self.assertEqual(len(self.fixture['cases']),12)
        self.assertEqual(sum(c['expected_status']=='clarify' for c in self.fixture['cases']),5)
        self.assertIn('box_obstacle',self.rows)
    def test_go_object_requires_entity_evidence(self):
        def plan(action,rid):return dict(status='plan',message='test',steps=[dict(action=action,region_id=rid,evidence_id=self.rows[rid]['evidence_id'])])
        validate_plan(plan('go_object','box_obstacle'),self.rows,None)
        for action,rid in [('go_object','east_workspace'),('go_region','box_obstacle'),('return_start','box_obstacle')]:
            with self.assertRaises(ValueError):validate_plan(plan(action,rid),self.rows,None)
    def test_order_metric_catches_legal_wrong_intent(self):
        case=self.fixture['cases'][2]
        rows=self.rows
        class WrongModel:
            def plan(self,payload):
                return dict(status='plan',message='test double',steps=[dict(action=a,region_id=r,evidence_id=rows[r]['evidence_id']) for a,r in reversed(case['expected_steps'])])
        result=evaluate_case(case,self.rows,WrongModel())
        self.assertTrue(result['schema_valid']);self.assertFalse(result['intent_correct'])
        self.assertIsNone(summarize([result])['end_to_end_success_rate'])
    def test_prompt_excludes_geometry_and_key(self):
        body=json.dumps(prompt_payload('去工作区',self.rows,{'region_id':'east_workspace','x':123},{}))
        for field in ('polygon','position','translation_xy','"x"','"y"','DEEPSEEK_API_KEY'):
            self.assertNotIn(field,body)
