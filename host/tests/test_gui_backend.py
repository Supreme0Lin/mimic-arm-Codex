"""Exercise GUI control semantics against the real C firmware core over a PTY."""
import copy
from pathlib import Path
import queue
import sys
import threading
import time
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from gui_backend import ArmWorker, fresh_state, validate_targets
from mimic_arm import ArmClient
from simulator_link import SimulatorLink


class WorkerTests(unittest.TestCase):
    def setUp(self):
        self.link = SimulatorLink()
        self.worker = ArmWorker()
        self.events = []
        self.assertTrue(self.worker.submit('connect', port=self.link.port))
        self.wait_for(lambda e: e['kind'] == 'state' and e['state']['mode'] == 'READY')
        self.idle()

    def tearDown(self):
        self.worker.submit('shutdown')
        self.worker.thread.join(timeout=4)
        self.link.close()
        self.assertFalse(self.worker.thread.is_alive())

    def drain(self):
        while True:
            try:
                self.events.append(self.worker.events.get_nowait())
            except queue.Empty:
                return

    def wait_for(self, predicate, timeout=4, pulse=True):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if pulse:
                self.worker.pulse()
            self.drain()
            for i, event in enumerate(self.events):
                if predicate(event):
                    return self.events.pop(i)
            time.sleep(0.01)
        self.fail(f'timed out; events={self.events}')

    def idle(self):
        end = time.monotonic() + 3
        while self.worker.busy or self.worker.pending:
            self.worker.pulse()
            if time.monotonic() > end:
                self.fail('worker remained busy')
            time.sleep(0.01)
        self.drain()
        self.events.clear()

    def command(self, name, **kwargs):
        self.idle()
        self.assertTrue(self.worker.submit(name, **kwargs))

    def enable(self):
        self.command('enable')
        self.wait_for(lambda e: e['kind'] == 'state' and e['state']['mode'] == 'ACTIVE')
        self.idle()

    def test_read_only_connect_and_no_motion_before_enable(self):
        self.assertEqual(self.worker.client.state()['torque_mask'], 0)
        self.command('targets', values=[1] * 6)
        self.wait_for(lambda e: e['kind'] == 'error' and '使能' in e['message'])
        self.idle()
        self.assertEqual(self.worker.client.state()['torque_mask'], 0)

    def test_jog_hold_reenable_and_release(self):
        self.enable()
        self.command('jog', index=4, delta=0.5)
        self.wait_for(lambda e: e['kind'] == 'state' and e['state']['reached_mask'] == 63)
        self.command('stop')
        hold = self.wait_for(lambda e: e['kind'] == 'state' and e['state']['mode'] == 'HOLD')['state']
        self.assertEqual(hold['torque_mask'], 63)
        self.assertAlmostEqual(hold['joints'][4]['angle_deg'], 0.5, delta=0.36)
        self.enable()
        self.command('release')
        self.wait_for(lambda e: e['kind'] == 'state' and e['state']['torque_mask'] == 0)

    def test_invalid_targets_do_not_change_accepted_target(self):
        self.enable()
        for invalid in ([0, 0, 0, 0, 99, 0], [float('nan')] * 6, [0] * 5):
            self.command('targets', values=invalid)
            self.wait_for(lambda e: e['kind'] == 'error')
            self.idle()
            self.assertEqual([j['desired_deg'] for j in self.worker.client.state()['joints']], [0] * 6)

    def test_ui_watchdog_holds_and_does_not_reconnect(self):
        self.enable()
        self.worker.UI_TIMEOUT = 0.15
        self.wait_for(lambda e: e['kind'] == 'disconnected', pulse=False)
        self.assertIsNone(self.worker.client)
        with ArmClient(self.link.port, timeout=0.3) as observer:
            state = observer.state()
            self.assertEqual(state['mode'], 'HOLD')
            self.assertEqual(state['torque_mask'], 63)
        self.worker.pulse()
        time.sleep(0.1)
        self.assertIsNone(self.worker.client)

    def test_stop_cancels_motion_waiting_for_feedback(self):
        self.enable()
        entered, resume = threading.Event(), threading.Event()
        client = self.worker.client
        original = client.state

        def delayed_state():
            result = original()
            entered.set()
            resume.wait(2)
            return result

        client.state = delayed_state
        self.command('targets', values=[1] * 6)
        self.assertTrue(entered.wait(1))
        self.worker.submit('stop')
        resume.set()
        self.wait_for(lambda e: e['kind'] == 'state' and e['state']['mode'] == 'HOLD')
        self.idle()
        self.assertEqual([j['desired_deg'] for j in original()['joints']], [0] * 6)

    def test_disconnect_holds_and_reconnect_requires_enable(self):
        self.enable()
        self.command('disconnect')
        self.wait_for(lambda e: e['kind'] == 'disconnected')
        self.command('connect', port=self.link.port)
        state = self.wait_for(lambda e: e['kind'] == 'state')['state']
        self.assertEqual(state['mode'], 'HOLD')
        self.assertEqual(state['torque_mask'], 63)
        self.assertFalse(self.worker.client.armed)

    def test_link_loss_disconnects_without_automatic_recovery(self):
        self.enable()
        self.link.close()
        self.wait_for(lambda e: e['kind'] == 'disconnected')
        self.assertIsNone(self.worker.client)

    def test_freshness_and_limits(self):
        state = self.worker.client.state()
        self.assertTrue(fresh_state(state))
        old = copy.deepcopy(state)
        old['joints'][0]['sample_age_ms'] = 201
        self.assertFalse(fresh_state(old))
        old['joints'][0]['sample_age_ms'] = 0
        old['joints'][0]['angle_deg'] = None
        self.assertFalse(fresh_state(old))
        with self.assertRaises(ValueError):
            validate_targets([float('inf')] * 6, self.worker.client.configuration)


if __name__ == '__main__':
    unittest.main()
