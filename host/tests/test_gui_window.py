"""Optional GTK end-to-end tests; require a graphical or Xvfb display.

Always uses the C simulator. No physical serial port is opened.
"""
import os
from pathlib import Path
import sys
import time
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
try:
    import gi
    gi.require_version('Gtk', '3.0')
    gi.require_version('Gdk', '3.0')
    from gi.repository import Gdk, Gtk
    AVAILABLE = Gtk.init_check()[0]
except (ImportError, ValueError):
    AVAILABLE = False

if os.environ.get('MIMIC_GUI_REQUIRE_DISPLAY') == '1' and not AVAILABLE:
    raise RuntimeError('GUI validation requested but GTK 3 has no usable display')


@unittest.skipUnless(AVAILABLE, 'GTK 3 display unavailable; run with Xvfb to verify the window')
class WindowTests(unittest.TestCase):
    def setUp(self):
        from mimic_arm_gui import ArmWindow
        self.window = ArmWindow(simulate=True)
        self.window.show_all()
        self.pump_for(0.1)

    def tearDown(self):
        self.window._close()
        self.wait_for(lambda: self.window.worker.finished)
        self.pump_for(0.1)
        self.window.worker.thread.join(timeout=2)

    def pump_for(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            while Gtk.events_pending():
                Gtk.main_iteration_do(False)
            time.sleep(0.005)

    def wait_for(self, condition, timeout=5):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            self.pump_for(0.02)
            if condition():
                return
        self.fail(f'GUI timeout; log={self.window.log_lines}')

    def connect_arm(self):
        self.window.connect_button.clicked()
        self.wait_for(lambda: self.window.enable_button.get_sensitive())

    def enable_arm(self):
        self.connect_arm()
        self.window.enable_button.clicked()
        self.wait_for(lambda: self.window.send_button.get_sensitive())

    def test_connection_and_motion_button_gating(self):
        self.assertFalse(self.window.send_button.get_sensitive())
        self.assertFalse(self.window.enable_button.get_sensitive())
        self.connect_arm()
        self.assertEqual(self.window.state['torque_mask'], 0)
        self.assertFalse(self.window.send_button.get_sensitive())
        self.assertFalse(self.window.rows[0]['plus'].get_sensitive())
        self.assertEqual(self.window.rows[0]['entry'].get_text(), '0.000')

    def test_jog_stop_and_reconnect(self):
        self.enable_arm()
        self.window.rows[4]['plus'].clicked()
        self.wait_for(lambda: self.window.state['reached_mask'] == 63 and
                      self.window.state['joints'][4]['angle_deg'] > 0.1)
        screenshot = os.environ.get('MIMIC_GUI_SCREENSHOT')
        if screenshot:
            self.pump_for(0.1)
            width, height = self.window.get_size()
            pixbuf = Gdk.pixbuf_get_from_window(self.window.get_window(), 0, 0, width, height)
            pixbuf.savev(screenshot, 'png', [], [])
        self.window.stop_button.clicked()
        self.wait_for(lambda: self.window.state['mode'] == 'HOLD')
        self.assertEqual(self.window.state['torque_mask'], 63)
        self.assertFalse(self.window.send_button.get_sensitive())
        self.window.disconnect_button.clicked()
        self.wait_for(lambda: not self.window.connected and not self.window.busy)
        self.assertEqual(self.window.rows[4]['entry'].get_text(), '')
        self.connect_arm()
        self.assertFalse(self.window.send_button.get_sensitive())

    def test_edited_targets_survive_poll_and_invalid_input_is_rejected(self):
        self.enable_arm()
        entry = self.window.rows[4]['entry']
        entry.set_text('1.5')
        self.pump_for(0.4)
        self.assertEqual(entry.get_text(), '1.5')
        self.window.send_button.clicked()
        self.wait_for(lambda: self.window.state['joints'][4]['desired_deg'] > 1)
        self.wait_for(lambda: self.window.send_button.get_sensitive())
        entry.set_text('99')
        self.window.send_button.clicked()
        self.pump_for(0.3)
        self.assertLess(self.window.state['joints'][4]['desired_deg'], 2)
        self.assertIn('必须在', self.window.notice.get_text())
        entry.set_text('bad')
        self.window.send_button.clicked()
        self.assertIn('有效', self.window.notice.get_text())


    def test_sliders_gripper_and_pose_sequence(self):
        self.connect_arm()
        # Hand-guided capture works even while torque is OFF (READY state)
        self.window.capture_actual_button.clicked()
        self.assertEqual(len(self.window.poses), 1)
        self.enable_arm()
        # Moving slider syncs target entry cleanly
        self.window.rows[4]['slider'].set_value(0.6)
        self.pump_for(0.05)
        self.assertEqual(self.window.rows[4]['entry'].get_text(), '0.600')
        self.window.capture_edited_button.clicked()
        self.assertEqual(len(self.window.poses), 2)
        # Execute recorded 2-pose sequence end-to-end
        self.window.run_sequence_button.clicked()
        self.wait_for(lambda: any('姿态序列执行完成' in line for line in self.window.log_lines), timeout=6)
        self.wait_for(lambda: self.window.send_button.get_sensitive())
        self.assertAlmostEqual(self.window.state['joints'][4]['angle_deg'], 0.6, delta=0.35)


if __name__ == '__main__':
    unittest.main()
