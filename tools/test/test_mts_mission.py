"""The fixed simulation fixture must not approve a different live plan."""
import ast
from pathlib import Path
import unittest


parsed=ast.parse(Path('tools/validate_mts_navigation.py').read_text())
names=('SEQUENCE','confirmation_for')
selected=[node for node in parsed.body if isinstance(node,ast.FunctionDef) and node.name in names or
          isinstance(node,ast.Assign) and any(isinstance(t,ast.Name) and t.id in names for t in node.targets)]
namespace={}
exec(compile(ast.Module(body=selected,type_ignores=[]),'<fixed mission contract>','exec'),namespace)
confirmation=namespace['confirmation_for']


class FixedMissionTests(unittest.TestCase):
    def proposal(self):
        return dict(request_id='current',state='AWAITING_CONFIRMATION',plan_id='fresh',
            plan=dict(steps=[dict(action=a,region_id=r) for a,r in namespace['SEQUENCE']]))
    def test_exact_current_three_step_plan_is_bound_to_plan_id(self):
        self.assertEqual(confirmation(self.proposal(),'current'),
            dict(request_id='current',plan_id='fresh',approve=True))
    def test_wrong_order_or_return_action_is_never_confirmed(self):
        for kind in ('order','action'):
            proposal=self.proposal()
            if kind=='order':proposal['plan']['steps'].reverse()
            else:proposal['plan']['steps'][-1]['action']='go_region'
            with self.assertRaises(ValueError):confirmation(proposal,'current')
    def test_wrong_request_expired_state_and_missing_plan_id_are_rejected(self):
        for field,value in [('request_id','other'),('state','FAILED'),('plan_id','')]:
            proposal=self.proposal();proposal[field]=value
            with self.assertRaises(ValueError):confirmation(proposal,'current')
