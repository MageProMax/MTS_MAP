import copy
import io
import json
import os
import tempfile
import unittest
import urllib.error
from unittest.mock import patch
from rm_task_agent.planning import catalog, validate_plan, refresh_check, prompt_payload
from rm_task_agent.journal import Journal
from rm_task_agent.backend import DeepSeekBackend, NoRedirect


def response():
    return dict(ok=True, status='ok', map_id='test', frame_id='map', session_id='session', historical=False,
        results=[dict(kind='region', evidence_id='s:1:work', observed_at=10., valid_until=12.,
            alignment={'valid': True}, source='manual', fact=dict(id='work', label='workspace',
            aliases=['工作区'], risk=.1, traversability='normal', polygon=[[0,0],[5,0],[5,5],[0,5]]))])


def plan(action='go_region'):
    return dict(status='plan', message='去工作区', steps=[dict(action=action, region_id='work', evidence_id='s:1:work')])


class PlanningTests(unittest.TestCase):
    def setUp(self):
        self.rows = catalog(response(), 'test', 11.)

    def test_valid_plan_and_return(self):
        self.assertEqual(validate_plan(plan(), self.rows, None)['steps'][0]['region_id'], 'work')
        validate_plan(plan('return_start'), self.rows, {'region_id': 'work'})
        with self.assertRaises(ValueError): validate_plan(plan('return_start'), self.rows, None)

    def test_no_coordinates_tools_or_fabricated_citations(self):
        for changes in ({'x': 1.}, {'action': 'publish_velocity'}, {'region_id':'invented'}, {'evidence_id':'fake'}):
            p = plan(); p['steps'][0].update(changes)
            with self.assertRaises(ValueError): validate_plan(p, self.rows, None)

    def test_clarify_and_step_limit(self):
        validate_plan(dict(status='clarify', message='目标不明确', steps=[]), self.rows, None)
        p = plan(); p['steps'] *= 6
        with self.assertRaises(ValueError): validate_plan(p, self.rows, None)

    def test_stale_wrong_map_and_unsafe_regions(self):
        with self.assertRaises(ValueError): catalog(response(), 'test', 13.)
        with self.assertRaises(ValueError): catalog(response(), 'other', 11.)
        r = response(); r['results'][0]['fact']['risk'] = .9
        with self.assertRaises(ValueError): catalog(r, 'test', 11.)

    def test_missing_evidence_reports_alignment_fault_or_expiry(self):
        r = response(); r.update(status='invalid_alignment', results=[],
            alignment_fault=dict(latched_fault=True, position_residual_m=.573,
                                 reason='live alignment residual exceeds limits; restart required'))
        with self.assertRaisesRegex(ValueError, r'fault latched.*0\.573 m'):
            catalog(r, 'test', 11.)
        r.update(status='stale', snapshot_age_s=3.5)
        with self.assertRaisesRegex(ValueError, 'evidence expired.*3.5'):
            catalog(r, 'test', 11.)
        r.update(status='no_snapshot')
        with self.assertRaisesRegex(ValueError, 'no accepted semantic snapshot'):
            catalog(r, 'test', 11.)

    def test_refresh_ignores_snapshot_id_but_not_geometry(self):
        fresh = copy.deepcopy(self.rows); fresh['work']['evidence_id'] = 's:2:work'
        refresh_check(self.rows, fresh, plan()['steps'])
        fresh['work']['fact']['polygon'][0][0] = -.1
        with self.assertRaises(ValueError): refresh_check(self.rows, fresh, plan()['steps'])

    def test_cloud_payload_excludes_coordinate_map_and_start_pose(self):
        history = dict(prior_task='old', completed=[dict(step=plan()['steps'][0], goal={'x':12.,'y':13.}, result='SUCCEEDED')])
        data = prompt_payload('去工作区', self.rows, dict(region_id='work', x=42, y=55), history)
        self.assertNotIn('polygon', json.dumps(data))
        self.assertNotIn('"x"', json.dumps(data))

    def test_journal_persistence_replay_and_restart_lock(self):
        with tempfile.TemporaryDirectory() as folder:
            path = folder+'/tasks.sqlite3'
            j = Journal(path)
            job = dict(id='one', state='EXECUTING', child='owned-child', completed=[])
            j.save(job, {'state':'EXECUTING'})
            j.db.close()
            j = Journal(path)
            self.assertTrue(j.recover())
            self.assertEqual(j.get('one')['state'], 'INTERRUPTED')
            self.assertTrue(j.recover())
            j.acknowledge_stop()
            self.assertFalse(j.recover())
            self.assertTrue(j.events('one'))
            self.assertIsNone(j.get("' OR 1=1 --"))
            j.db.close()

    def test_no_key_fails_without_network(self):
        with patch.dict(os.environ, {}, clear=True), patch('urllib.request.build_opener') as opener:
            with self.assertRaisesRegex(ValueError, 'DEEPSEEK_API_KEY'):
                DeepSeekBackend().plan({})
            opener.assert_not_called()

    def test_http_contract_and_no_credentials_in_body(self):
        class Response:
            def __enter__(self): return self
            def __exit__(self, *args): pass
            def read1(self, n):
                if hasattr(self, 'done'): return b''
                self.done = True
                return json.dumps({'choices':[{'finish_reason':'stop','message':{'content':json.dumps(plan())}}]}).encode()
        with patch.dict(os.environ, {'DEEPSEEK_API_KEY':'test-only-not-real'}), patch('urllib.request.build_opener') as opener:
            opener.return_value.open.return_value = Response()
            self.assertEqual(DeepSeekBackend().plan({'instruction':'go'}), plan())
            request = opener.return_value.open.call_args.args[0]
            body = json.loads(request.data)
            self.assertEqual(request.full_url, 'https://api.deepseek.com/chat/completions')
            self.assertEqual(body['response_format'], {'type':'json_object'})
            self.assertNotIn('test-only-not-real', request.data.decode())

    def test_invalid_key_rejected_before_header_or_network(self):
        for key in ('private\nheader', 'private token', 'private密钥'):
            with self.subTest(key_kind='invalid'), patch.dict(os.environ, {'DEEPSEEK_API_KEY':key}), \
                    patch('urllib.request.build_opener') as opener:
                with self.assertRaisesRegex(ValueError, '^DEEPSEEK_API_KEY contains invalid characters$'):
                    DeepSeekBackend().plan({})
                opener.assert_not_called()

    def test_http_and_connection_errors_do_not_leak_response_or_key(self):
        errors = [urllib.error.HTTPError('https://api.deepseek.com', code, 'private response', {},
                                        io.BytesIO(b'private body')) for code in (401, 429, 503)]
        errors += [urllib.error.URLError('private connection data'), TimeoutError('private timeout')]
        for error in errors:
            with self.subTest(error=type(error).__name__), \
                    patch.dict(os.environ, {'DEEPSEEK_API_KEY':'private-token'}), \
                    patch('urllib.request.build_opener') as opener:
                opener.return_value.open.side_effect = error
                with self.assertRaises(ValueError) as caught:
                    DeepSeekBackend().plan({})
                self.assertNotIn('private', str(caught.exception))

    def test_malformed_incomplete_empty_and_non_utf8_responses_fail_closed(self):
        envelopes = [b'not json', b'\xff', b'{}', b'{"choices":[]}', b'{"choices":[[]]}',
                     json.dumps({'choices':[{'finish_reason':'length','message':{'content':'{}'}}]}).encode(),
                     json.dumps({'choices':[{'finish_reason':'stop','message':{'content':''}}]}).encode(),
                     json.dumps({'choices':[{'finish_reason':'stop','message':{'content':'not json'}}]}).encode()]
        for raw in envelopes:
            with self.subTest(size=len(raw)), patch.dict(os.environ, {'DEEPSEEK_API_KEY':'test-only'}), \
                    patch('urllib.request.build_opener') as opener:
                opener.return_value.open.return_value = io.BytesIO(raw)
                with self.assertRaisesRegex(ValueError, 'DeepSeek (returned|output)'):
                    DeepSeekBackend().plan({})

    def test_response_size_limit(self):
        with patch.dict(os.environ, {'DEEPSEEK_API_KEY':'test-only'}), \
                patch('urllib.request.build_opener') as opener:
            opener.return_value.open.return_value = io.BytesIO(b' '*262145)
            with self.assertRaisesRegex(ValueError, 'response too large'):
                DeepSeekBackend().plan({})

    def test_redirect_never_forwards_authorization(self):
        with self.assertRaisesRegex(ValueError, 'redirect refused'):
            NoRedirect().redirect_request(None, None, 302, '', {}, 'https://other.invalid')


if __name__ == '__main__': unittest.main()
