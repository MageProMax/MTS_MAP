"""Regression: an unsafe cheapest candidate must not hide safe alternatives."""
import ast
import json
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

# Load the actual callback without requiring a running ROS installation.
source = Path(__file__).parents[1]/'rm_semantic_navigation'/'node.py'
tree = ast.parse(source.read_text())
node_class = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'SemanticNavigation')
callback = next(n for n in node_class.body if isinstance(n, ast.FunctionDef) and n.name == 'on_mts_result')
namespace = {'json': json}
exec(compile(ast.Module(body=[callback], type_ignores=[]), str(source), 'exec'), namespace)


class MtsCandidateTests(unittest.TestCase):
    def receiver(self):
        task = dict(mts_query=('query', 'validate_path', 100., 'candidate'),
            evidence=dict(map_version={'revision': 'v1'}, source_session='source1'),
            pending_candidate=((1., 2.), 'path', {'score': 3.}),
            goal=(1., 2.), rejections=[], best=('previous-safe',), stop=None)
        receiver = SimpleNamespace(task=task, check_mts=Mock(), consider_candidate=Mock(),
                                   plan_next=Mock(), stop=Mock())
        return receiver, task

    def reply(self, receiver, **changes):
        result = dict(request_id='query', ok=True, map_version={'revision': 'v1'},
                      source_session='source1')
        result.update(changes)
        namespace['on_mts_result'](receiver, SimpleNamespace(data=json.dumps(result)))

    def test_unsafe_candidate_is_skipped_and_previous_safe_best_retained(self):
        receiver, task = self.receiver()
        self.reply(receiver, ok=False, error='insufficient clearance')
        receiver.consider_candidate.assert_not_called()
        receiver.plan_next.assert_called_once_with(task)
        receiver.stop.assert_not_called()
        self.assertEqual(task['best'], ('previous-safe',))
        self.assertIn('insufficient clearance', task['rejections'][0]['reason'])
        self.assertNotIn('pending_candidate', task)

    def test_safe_candidate_is_scored_before_next_candidate(self):
        receiver, task = self.receiver()
        self.reply(receiver)
        receiver.consider_candidate.assert_called_once_with(task, (1., 2.), 'path', {'score': 3.})
        receiver.plan_next.assert_called_once_with(task)
        receiver.stop.assert_not_called()

    def test_stale_version_or_source_aborts_even_when_candidate_is_unsafe(self):
        for change in ({'map_version': {'revision': 'old'}}, {'source_session': 'old'}):
            with self.subTest(change=change):
                receiver, task = self.receiver()
                self.reply(receiver, ok=False, **change)
                receiver.stop.assert_called_once()
                self.assertEqual(receiver.stop.call_args.args[:2], (task, 'FAILED'))
                receiver.plan_next.assert_not_called()
                receiver.consider_candidate.assert_not_called()

    def test_unrelated_response_does_not_consume_pending_candidate(self):
        receiver, task = self.receiver()
        self.reply(receiver, request_id='unrelated')
        self.assertIsNotNone(task['mts_query'])
        self.assertIn('pending_candidate', task)
        receiver.plan_next.assert_not_called()
        receiver.consider_candidate.assert_not_called()
        receiver.stop.assert_not_called()
