import copy
import os
import pathlib
import select
import struct
import subprocess
import sys
import threading
import time
import unittest
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
from mimic_arm import ArmClient, Configuration, DriverError, Parser, crc16, encode, ENABLE

SIMULATOR = os.environ.get('MIMIC_SIMULATOR', str(pathlib.Path(__file__).resolve().parents[2] / 'build/host/simulator'))

class SimulatedLink:
    """Real C driver and protocol behind a POSIX serial PTY; may drop one ACK."""
    def __init__(self, drop_enable=False):
        import tty
        self.master, self.slave = os.openpty()
        tty.setraw(self.slave)
        self.port = os.ttyname(self.slave)
        self.process = subprocess.Popen([SIMULATOR], stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        self.event = threading.Event()
        self.drop_enable = drop_enable
        self.parser = Parser()
        self.thread = threading.Thread(target=self.bridge, daemon=True)
        self.thread.start()
    def bridge(self):
        try:
            while not self.event.is_set():
                ready, _, _ = select.select([self.master, self.process.stdout], [], [], 0.05)
                for item in ready:
                    if item == self.master:
                        data = os.read(self.master, 1024)
                        self.process.stdin.write(data)
                        self.process.stdin.flush()
                    else:
                        data = os.read(self.process.stdout.fileno(), 1024)
                        if not data:
                            return
                        for command, seq, payload in self.parser.feed(data):
                            if command == ENABLE | 0x80 and self.drop_enable:
                                self.drop_enable = False
                                continue
                            os.write(self.master, encode(command, seq, payload))
        except (OSError, BrokenPipeError, ValueError):
            pass
    def close(self):
        self.event.set()
        self.process.terminate()
        self.process.wait(timeout=3)
        self.thread.join(timeout=1)
        os.close(self.master)
        os.close(self.slave)
        self.process.stdin.close()
        self.process.stdout.close()
        self.process.stderr.close()

class ParserTests(unittest.TestCase):
    def test_crc_and_fragmented_noise(self):
        from mimic_arm import decode_servo_error
        self.assertEqual(crc16(b'123456789'), 0x29b1)
        self.assertEqual(decode_servo_error(0x25), ['电压异常', '温度过高', '过载保护'])
        parser = Parser()
        valid = encode(2, 65535, b'payload')
        damaged = bytearray(valid)
        damaged[-1] ^= 1
        packets = []
        for byte in b'boot log\r\n' + damaged + valid:
            packets.extend(parser.feed(bytes((byte,))))
        self.assertEqual(packets, [(2, 65535, b'payload')])
        self.assertEqual(parser.bad_crc, 1)
    def test_partial_frame_expires(self):
        parser = Parser()
        self.assertEqual(parser.feed(b'\xa5\x5a\x01\x02\x01\x00\x00\x02'), [])
        parser.last_feed -= 1
        # Empty reads must not refresh last_feed and prevent half-frame expiration
        self.assertEqual(parser.feed(b''), [])
        self.assertEqual(parser.feed(encode(2, 3)), [(2, 3, b'')])
    def test_config_round_trip(self):
        # Wire values are integer quantities and fixed-size; no native struct layout.
        from mimic_arm import JointConfig
        joint = JointConfig(1, -1, 4086, 2726, 2632, -1000, 1000, 200, 10, 65, 40, 140, 10000)
        config = Configuration(1000, [copy.copy(joint) for _ in range(6)])
        self.assertEqual(len(config.encode()), 170)
        self.assertEqual(Configuration.decode(config.encode()), config)

class IntegrationTests(unittest.TestCase):
    def setUp(self):
        self.link = SimulatedLink()
        self.arm = ArmClient(self.link.port, timeout=0.3)
    def tearDown(self):
        self.arm.close()
        self.link.close()
    def test_read_only_start_and_atomic_rejection(self):
        state = self.arm.state()
        self.assertEqual(state['mode'], 'READY')
        self.assertEqual(state['online_mask'], 63)
        self.assertEqual(state['torque_mask'], 0)
        with self.assertRaises(DriverError):
            self.arm.set_targets([1]*6)
        self.arm.enable()
        before = self.arm.state()
        with self.assertRaises(DriverError) as caught:
            self.arm.set_targets([0, 0, 0, 0, 99, 0])
        self.assertEqual(caught.exception.result, 3)
        self.assertEqual([j['desired_deg'] for j in self.arm.state()['joints']], [j['desired_deg'] for j in before['joints']])
        with self.assertRaises(ValueError):
            self.arm.set_targets([float('nan')]*6)
    def test_six_joint_motion_and_explicit_release(self):
        self.arm.enable()
        self.arm.set_targets([1, -1, 1, -1, 1, 1])
        result = self.arm.wait_reached(timeout=5)
        self.assertEqual(result['reached_mask'], 63)
        self.assertEqual(result['fault'], 'NONE')
        self.arm.stop()
        state = self.arm.state()
        self.assertEqual(state['mode'], 'HOLD')
        self.assertEqual(state['torque_mask'], 63)
        self.arm.stop(release=True)
        self.assertEqual(self.arm.state()['torque_mask'], 0)
    def test_independent_heartbeat_watchdog(self):
        self.arm.enable()
        self.arm.stop_event.set()
        self.arm.heartbeat_thread.join(timeout=1)
        time.sleep(1.25)
        state = self.arm.state()
        self.assertEqual(state['fault'], 'HEARTBEAT')
        self.assertEqual(state['mode'], 'FAULT')
        self.assertEqual(state['torque_mask'], 63)
        self.arm.stop(release=True)
        self.arm.clear_fault()
        self.arm.enable()
        self.assertEqual(self.arm.state()['mode'], 'ACTIVE')
    def test_heartbeat_restarts_after_stop(self):
        self.arm.enable()
        for _ in range(3):
            old_thread = self.arm.heartbeat_thread
            self.arm.stop()
            self.assertFalse(old_thread.is_alive())
            self.arm.enable()
            self.assertIsNot(self.arm.heartbeat_thread, old_thread)
        time.sleep(1.25)
        state = self.arm.state()
        self.assertEqual(state['mode'], 'ACTIVE')
        self.assertEqual(state['fault'], 'NONE')
    def test_config_validation_and_apply(self):
        config = self.arm.get_config()
        invalid = copy.deepcopy(config)
        invalid.joints[1].id = invalid.joints[0].id
        with self.assertRaises(DriverError):
            self.arm.set_config(invalid)
        self.assertEqual(self.arm.get_config(), config)
        config.joints[4].rate_mdeg_s = 5000
        self.arm.set_config(config, save=True)
        self.assertEqual(self.arm.get_config(), config)
    def test_retry_lost_enable_ack(self):
        self.link.drop_enable = True
        self.arm.enable()
        self.assertFalse(self.link.drop_enable)
        self.assertEqual(self.arm.state()['mode'], 'ACTIVE')
    def test_half_frame_does_not_block_next_request(self):
        self.arm.channel.write(b'\xa5\x5a\x01\x02\x01\x00\x00\x02', time.monotonic()+1)
        time.sleep(0.3)
        self.assertEqual(self.arm.state()['online_mask'], 63)
    def run_first_example(self, *arguments):
        self.arm.close()
        example = pathlib.Path(__file__).resolve().parents[2] / 'examples/first_run.py'
        return subprocess.run([sys.executable, str(example), '--port', self.link.port, *arguments],
                              capture_output=True, text=True, timeout=10, check=True).stdout
    def test_first_example_read_only(self):
        output = self.run_first_example()
        self.assertIn('READ_ONLY', output)
        with ArmClient(self.link.port, timeout=0.3) as check:
            state = check.state()
            self.assertEqual(state['mode'], 'READY')
            self.assertEqual(state['torque_mask'], 0)
    def test_first_example_wrist_round_trip(self):
        output = self.run_first_example('--jog', '--enable', '--joint', '5', '--delta', '0.5')
        self.assertIn('OUTBOUND_REACHED', output)
        self.assertIn('RETURN_REACHED', output)
        with ArmClient(self.link.port, timeout=0.3) as check:
            state = check.state()
            self.assertEqual(state['mode'], 'HOLD')
            self.assertEqual(state['fault'], 'NONE')
            self.assertEqual(state['torque_mask'], 63)
            self.assertLessEqual(abs(state['joints'][4]['angle_deg']), 0.36)
    def test_first_example_rejects_target_before_enable(self):
        config = self.arm.get_config()
        config.joints[4].max_mdeg = 100
        self.arm.set_config(config)
        time.sleep(0.15)
        with self.assertRaises(subprocess.CalledProcessError) as caught:
            self.run_first_example('--jog', '--enable', '--delta', '0.5')
        self.assertIn('点动目标超出软件限位', caught.exception.stderr)
        with ArmClient(self.link.port, timeout=0.3) as check:
            self.assertEqual(check.state()['torque_mask'], 0)

if __name__ == '__main__':
    unittest.main(verbosity=2)
