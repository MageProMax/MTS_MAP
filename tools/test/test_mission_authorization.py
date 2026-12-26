import unittest
from pathlib import Path

# Load only the pure contract via AST, without starting ROS or importing its runtime.
import ast
source=Path('src/rm_task_agent/test/live_mission_acceptance.py').read_text()
parsed=ast.parse(source)
function=next(n for n in parsed.body if isinstance(n,ast.FunctionDef) and n.name=='approved_confirmation')
namespace={};exec(compile(ast.Module(body=[function],type_ignores=[]),'<acceptance contract>','exec'),namespace)
confirm=namespace['approved_confirmation']


class AuthorizationTests(unittest.TestCase):
    def proposal(self,ids=('work','storage')):
        return dict(state='AWAITING_CONFIRMATION',request_id='task',plan_id='fresh',plan={'steps':[dict(action='go_region',region_id=rid) for rid in ids]})
    def test_exact_sequence_binds_current_plan(self):
        self.assertEqual(confirm(self.proposal(),'task',['work','storage']),dict(request_id='task',plan_id='fresh',approve=True))
    def test_absent_changed_order_or_wrong_request_never_approves(self):
        for rid,sequence in [('task',[]),('other',['work','storage']),('task',['storage','work']),('task',['work'])]:
            self.assertIsNone(confirm(self.proposal(),rid,sequence))
        p=self.proposal();p['plan']['steps'][1]['action']='go_object'
        self.assertIsNone(confirm(p,'task',['work','storage']))
    def test_expired_or_missing_plan_never_approves(self):
        p=self.proposal();p['state']='FAILED'
        self.assertIsNone(confirm(p,'task',['work','storage']))
        p=self.proposal();p['plan_id']=''
        self.assertIsNone(confirm(p,'task',['work','storage']))
