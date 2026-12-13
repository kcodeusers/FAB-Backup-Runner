"""Backend ASGI + real generated ROS types; no robot motion or grasp claimed."""
import importlib.util
import os
from pathlib import Path
import sys
import tempfile
from concurrent.futures import Future
from types import SimpleNamespace as NS
import unittest

ROOT = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(ROOT/'app/backend'))
from fastapi.testclient import TestClient
from app.main import app
spec = importlib.util.spec_from_file_location('fab_bridge', ROOT/'app/backend/bridge.py')
bridge = importlib.util.module_from_spec(spec)
spec.loader.exec_module(bridge)


def ready(value=None, error=None):
    f = Future()
    if error: f.set_exception(error)
    else: f.set_result(value)
    return f


class Client:
    def __init__(self): self.pending = Future(); self.sent = []
    def server_is_ready(self): return True
    def send_goal_async(self, goal, feedback_callback=None):
        self.sent.append(goal)
        return self.pending


class Handle:
    accepted = True
    def __init__(self): self.cancel_count = 0; self.result = Future()
    def cancel_goal_async(self):
        self.cancel_count += 1
        return ready(NS(goals_canceling=[1]))
    def get_result_async(self): return self.result


class BridgeBoundary(unittest.TestCase):
    def setUp(self):
        self.client = Client(); self.load = Client()
        self.execution = bridge.Execution(self.client, self.load)
        self.job = dict(enabled=True, job_id='job:to_stocker', phase='to_stocker',
                        progress=0., pod='pod_01', source='stocker', station='s3', seconds=1.)
    def accept(self):
        h = Handle(); self.client.pending.set_result(h); return h
    def test_pause_before_acceptance_is_not_lost(self):
        self.execution.update(self.job)
        self.execution.update(dict(self.job, enabled=False))
        h = self.accept()
        self.assertEqual(h.cancel_count, 1)
    def test_http_loss_before_acceptance_is_not_lost(self):
        self.execution.update(self.job); self.execution.hold()
        self.assertEqual(self.accept().cancel_count, 1)
    def test_duplicate_poll_does_not_duplicate_goal(self):
        self.execution.update(self.job); self.execution.update(self.job)
        self.assertEqual(len(self.client.sent), 1)
    def test_aborted_move_cannot_finish_even_with_true_payload(self):
        self.execution.update(self.job); h = self.accept()
        h.result.set_result(NS(status=6, result=NS(completed=True)))
        self.assertFalse(self.execution.finished)
    def test_canceled_move_cannot_finish_even_with_true_payload(self):
        self.execution.update(self.job); h = self.accept()
        h.result.set_result(NS(status=5, result=NS(completed=True)))
        self.assertFalse(self.execution.finished)
    def test_send_exception_fences_uncertain_goal(self):
        self.execution.update(self.job)
        self.client.pending.set_exception(RuntimeError('injected send failure'))
        self.assertFalse(self.execution.report()["online"])
        self.assertTrue(self.execution.active)
        self.assertFalse(self.execution.finished)
    def test_result_exception_is_not_completion(self):
        self.execution.update(self.job); h = self.accept()
        h.result.set_exception(RuntimeError('injected result failure'))
        self.assertFalse(self.execution.report()["online"])
        self.assertTrue(self.execution.active)
        self.assertFalse(self.execution.finished)

    def test_late_feedback_from_old_goal_does_not_overwrite_loading(self):
        self.execution.generation=2
        self.execution.loading=True
        self.execution.feedback(NS(feedback=NS(progress=.9)), 1)
        self.assertIsNone(self.execution.load_feedback)
    def test_nonfinite_feedback_keeps_last_valid_progress(self):
        self.execution.progress=.3
        self.execution.feedback(NS(feedback=NS(progress=float('nan'))))
        self.assertEqual(self.execution.progress,.3)


class ApiContract(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.previous = os.environ.get('FAB_DB')
        os.environ['FAB_DB'] = str(Path(self.tmp.name)/'test.sqlite3')
        self.context = TestClient(app); self.http = self.context.__enter__()
    def tearDown(self):
        self.context.__exit__(None, None, None)
        if self.previous is None: os.environ.pop('FAB_DB', None)
        else: os.environ['FAB_DB'] = self.previous
        self.tmp.cleanup()
    def exchange(self, **fields):
        report = dict(online=True, job_id='', progress=0., finished=False)
        report.update(fields)
        response = self.http.post('/api/device-bridge/task-exchange', json={
            'devices': {'amr_1': report}, 'isaac_online': True})
        self.assertEqual(response.status_code, 200)
        return response.json()
    def test_full_contract_no_invented_unload_or_inventory(self):
        initial = self.exchange(); job = initial['devices']['amr_1']['job_id']
        self.assertTrue(job.endswith(':to_stocker'))
        self.assertEqual(initial['devices']['amr_1']['station'], 's3')
        # Wrong/stale stage ID and 100% feedback cannot complete a stage.
        self.assertEqual(self.exchange(job_id='old:to_stocker', progress=1., finished=True)['devices']['amr_1']['phase'], 'to_stocker')
        self.assertEqual(self.exchange(job_id=job, progress=1.)['devices']['amr_1']['phase'], 'to_stocker')
        load = self.exchange(job_id=job, finished=True)['devices']['amr_1']
        self.assertEqual(load['phase'], 'loading')
        result = dict(loaded=1, success=True, loaded_pods=[load['pod']], loaded_slots=['S3'], failed_pods=[], reasons=[])
        move = self.exchange(job_id=load['job_id'], finished=True, load_result=result)['devices']['amr_1']
        self.assertEqual((move['phase'], move['station']), ('to_tool', 'tool1'))
        final = self.exchange(job_id=move['job_id'], finished=True)
        self.assertEqual(final['devices']['amr_1']['phase'], 'arrived_loaded')
        self.assertEqual(final['pods'][move['pod']], 'on_amr')
        self.assertEqual(list(final['pods'].values()).count('tool_1'), 0)
        self.assertEqual(final['inventory']['tool_1']['reserved'], 1)
        self.assertFalse(final['devices']['amr_1']['enabled'])
    def test_pause_fault_resume_preserve_assignment(self):
        state = self.exchange(); job = state['devices']['amr_1']['job_id']
        for url in ['/api/control/line-paused', '/api/control/devices/amr_1/test-fault']:
            paused = self.http.put(url, json={'active': True}).json()
            self.assertFalse(paused['devices']['amr_1']['enabled'])
            self.assertEqual(paused['devices']['amr_1']['job_id'], job)
            self.http.put(url, json={'active': False})
        self.assertEqual(self.exchange()['devices']['amr_1']['job_id'], job)
    def test_load_failure_keeps_reservation(self):
        job = self.exchange()['devices']['amr_1']['job_id']
        load = self.exchange(job_id=job, finished=True)['devices']['amr_1']
        state = self.exchange(job_id=load['job_id'], finished=True,
            load_result=dict(loaded=0, success=False, loaded_pods=[], loaded_slots=[], failed_pods=[load['pod']], reasons=['test failure']))
        self.assertEqual(state['devices']['amr_1']['phase'], 'load_failed')
        self.assertEqual(state['inventory']['tool_1']['reserved'], 1)
    def test_frontend_routes_and_invalid_reports(self):
        for url in ['/', '/dashboard.js', '/style.css', '/api/control/overview', '/api/robots/status', '/api/inventory/pods']:
            self.assertEqual(self.http.get(url).status_code, 200, url)
        self.assertEqual(self.http.post('/api/device-bridge/task-exchange', json={'devices': {}}).status_code, 422)
        self.assertEqual(self.http.post('/api/device-bridge/task-exchange', json={'devices': {'amr_1': {'online':True, 'progress':1.1}}}).status_code, 422)


if __name__ == '__main__': unittest.main(verbosity=2)
