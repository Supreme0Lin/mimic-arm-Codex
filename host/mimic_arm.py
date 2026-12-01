#!/usr/bin/env python3
"""Mimic Arm Codex binary protocol v1. Linux/POSIX, Python standard library only."""
from __future__ import annotations
import argparse
import json
import math
import os
import secrets
import select
import struct
import termios
import threading
import time
import tty
from dataclasses import dataclass, asdict

MAGIC = b'\xa5\x5a'
VERSION = 1
MAX_PAYLOAD = 512
HELLO, STATE, ENABLE, TARGETS, STOP, CLEAR_FAULT, HEARTBEAT, CONFIG, SET_CONFIG, SAVE_CONFIG = range(1, 11)
RESULTS = ['OK', 'INVALID', 'BAD_STATE', 'RANGE', 'IO', 'FAULTED', 'SEQUENCE', 'CONFIG', 'NOT_READY', 'BUSY']
MODES = ['DISABLED', 'READY', 'ACTIVE', 'HOLD', 'FAULT']
FAULTS = ['NONE', 'COMMUNICATION', 'LIMIT', 'DEVICE', 'HEARTBEAT', 'MOTION_TIMEOUT', 'TORQUE', 'BOOT_TORQUE_ON', 'CONFIG']
SERVO_ERROR_BITS = (
    (0x01, '电压异常'),
    (0x02, '角度传感异常'),
    (0x04, '温度过高'),
    (0x08, '指令越界'),
    (0x10, '校验异常'),
    (0x20, '过载保护'),
)
JOINT_CONFIG = struct.Struct('<BbHHHiiHBBBBI2x')
JOINT_STATE = struct.Struct('<HiiHhhBBBBB')

def decode_servo_error(error: int) -> list[str]:
    if not error:
        return []
    labels = [name for bit, name in SERVO_ERROR_BITS if error & bit]
    unknown = error & ~0x3f
    if unknown:
        labels.append(f'未知位(0x{unknown:02X})')
    return labels

def crc16(data: bytes) -> int:
    crc = 0xffff
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ (0x1021 if crc & 0x8000 else 0)) & 0xffff
    return crc

def encode(command: int, sequence: int, payload: bytes = b'') -> bytes:
    if len(payload) > MAX_PAYLOAD:
        raise ValueError('payload too large')
    body = struct.pack('<BBHH', VERSION, command, sequence, len(payload)) + payload
    return MAGIC + body + struct.pack('<H', crc16(body))

class Parser:
    def __init__(self):
        self.buffer = bytearray()
        self.bad_crc = 0
        self.last_feed = time.monotonic()
    def feed(self, data: bytes):
        if not data:
            return []
        packets = []
        now = time.monotonic()
        if now - self.last_feed > 0.25:
            self.buffer.clear()
        self.last_feed = now
        for byte in data:
            self.buffer.append(byte)
            while len(self.buffer) >= 2:
                if self.buffer[:2] != MAGIC:
                    del self.buffer[0]
                    continue
                if len(self.buffer) < 8:
                    break
                version, command, sequence, size = struct.unpack_from('<BBHH', self.buffer, 2)
                if version != VERSION or size > MAX_PAYLOAD:
                    del self.buffer[0]
                    continue
                full = size + 10
                if len(self.buffer) < full:
                    break
                if crc16(self.buffer[2:full-2]) != struct.unpack_from('<H', self.buffer, full-2)[0]:
                    self.bad_crc += 1
                    del self.buffer[0]
                    continue
                packets.append((command, sequence, bytes(self.buffer[8:full-2])))
                del self.buffer[:full]
        return packets

class SerialChannel:
    def __init__(self, port: str, baudrate: int = 115200):
        if baudrate not in (115200, 1000000):
            raise ValueError('supported host baud rates: 115200 or 1000000')
        self.fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        try:
            tty.setraw(self.fd)
            attrs = termios.tcgetattr(self.fd)
            attrs[2] |= termios.CLOCAL | termios.CREAD
            # UART download bridges may connect RTS/DTR to reset/BOOT. Avoid
            # hardware flow control and the close-time hangup on this channel.
            attrs[2] &= ~(termios.HUPCL | getattr(termios, 'CRTSCTS', 0))
            attrs[4] = attrs[5] = getattr(termios, f'B{baudrate}')
            termios.tcsetattr(self.fd, termios.TCSANOW, attrs)
            termios.tcflush(self.fd, termios.TCIOFLUSH)
        except BaseException:
            os.close(self.fd)
            raise
    def write(self, data: bytes, deadline: float):
        view = memoryview(data)
        while view:
            remaining = deadline - time.monotonic()
            if remaining <= 0 or not select.select([], [self.fd], [], remaining)[1]:
                raise TimeoutError('serial write timeout')
            try:
                sent = os.write(self.fd, view)
            except BlockingIOError:
                continue
            if sent <= 0:
                raise ConnectionError('serial disconnected')
            view = view[sent:]
    def read(self, deadline: float) -> bytes:
        remaining = deadline - time.monotonic()
        if remaining <= 0 or not select.select([self.fd], [], [], remaining)[0]:
            return b''
        try:
            data = os.read(self.fd, 1024)
        except BlockingIOError:
            return b''
        if not data:
            raise ConnectionError('serial disconnected')
        return data
    def close(self):
        if self.fd is not None:
            os.close(self.fd)
            self.fd = None

class DriverError(RuntimeError):
    def __init__(self, result: int):
        self.result = result
        super().__init__(RESULTS[result] if result < len(RESULTS) else f'ERROR_{result}')

@dataclass
class JointConfig:
    id: int
    direction: int
    zero: int
    range_start: int
    range_span: int
    min_mdeg: int
    max_mdeg: int
    speed: int
    acceleration: int
    max_temp: int
    min_voltage: int
    max_voltage: int
    rate_mdeg_s: int

@dataclass
class Configuration:
    heartbeat_ms: int
    joints: list[JointConfig]
    @classmethod
    def decode(cls, data: bytes):
        if len(data) != 170:
            raise ValueError('invalid configuration size')
        return cls(struct.unpack_from('<H', data)[0], [JointConfig(*JOINT_CONFIG.unpack_from(data, 2+i*28)) for i in range(6)])
    def encode(self) -> bytes:
        if len(self.joints) != 6:
            raise ValueError('exactly six joint configurations required')
        return struct.pack('<H', self.heartbeat_ms) + b''.join(JOINT_CONFIG.pack(*asdict(j).values()) for j in self.joints)

class ArmClient:
    """One connection owns the control lease. New HELLO sessions hold an active arm.

    enable() starts automatic heartbeats. close() attempts HOLD, never automatic
    torque release. Acknowledged targets are accepted desired positions, not arrival.
    """
    def __init__(self, port: str, baudrate: int = 115200, timeout: float = 1.0):
        self.channel = SerialChannel(port, baudrate)
        self.timeout = timeout
        self.parser = Parser()
        self.nonce = secrets.randbits(32)
        self.sequence = secrets.randbits(16)
        self.lock = threading.RLock()
        self.armed = False
        self.enable_attempted = False
        self.stop_event = threading.Event()
        self.heartbeat_thread = None
        self.heartbeat_error = None
        try:
            data = self._request(HELLO, struct.pack('<I', self.nonce))
            if data != bytes((VERSION, 6)):
                raise RuntimeError('incompatible firmware or joint count')
            self.configuration = self.get_config()
        except BaseException:
            self.channel.close()
            raise
    def _request(self, command: int, data: bytes = b'') -> bytes:
        with self.lock:
            self.sequence = (self.sequence + 1) & 0xffff
            sequence = self.sequence
            payload = data if command == HELLO else struct.pack('<I', self.nonce) + data
            frame = encode(command, sequence, payload)
            # Exact retry keeps sequence and bytes, so firmware can return its cache.
            for _ in range(2):
                deadline = time.monotonic() + self.timeout
                self.channel.write(frame, deadline)
                while time.monotonic() < deadline:
                    chunk = self.channel.read(deadline)
                    for reply_command, reply_seq, reply in self.parser.feed(chunk):
                        if reply_command != command | 0x80 or reply_seq != sequence or len(reply) < 5:
                            continue
                        if struct.unpack_from('<I', reply, 1)[0] != self.nonce:
                            continue
                        if reply[0]:
                            raise DriverError(reply[0])
                        return reply[5:]
            raise TimeoutError(f'no response to command {command}, sequence {sequence}')
    def state(self) -> dict:
        data = self._request(STATE)
        if len(data) != 142:
            raise ValueError('invalid state size')
        uptime = struct.unpack_from('<I', data)[0]
        mode, fault, online, reached, torque, hold = data[4:10]
        joints = []
        for i in range(6):
            position, angle, desired, age, speed, load, voltage, temp, error, tq, phase = JOINT_STATE.unpack_from(data, 16+i*21)
            joints.append(dict(id=self.configuration.joints[i].id, position=position,
                               angle_deg=None if angle == -2147483648 else angle/1000,
                               desired_deg=desired/1000, sample_age_ms=age, valid=bool(online & 1 << i),
                               reached=bool(reached & 1 << i), speed_raw=speed, load_raw=load,
                               load_pct=round(load / 10, 1),
                               voltage=voltage/10, temperature=temp, error=error, torque=tq, phase=phase,
                               speed_rpm=speed * (0.0146 if phase & 4 else 0.732)))
        return dict(uptime_ms=uptime, mode=MODES[mode] if mode < len(MODES) else mode,
                    fault=FAULTS[fault] if fault < len(FAULTS) else fault, online_mask=online,
                    reached_mask=reached, torque_mask=torque, hold_sent_mask=hold,
                    overruns=struct.unpack_from('<H', data, 10)[0], joints=joints)
    def get_config(self) -> Configuration:
        return Configuration.decode(self._request(CONFIG))
    def set_config(self, configuration: Configuration, save: bool = False):
        self._request(SET_CONFIG, configuration.encode())
        self.configuration = configuration
        if save:
            # Applying config invalidates old feedback. Wait for a fresh disabled scan.
            deadline = time.monotonic() + 1.5
            while time.monotonic() < deadline:
                state = self.state()
                if state['online_mask'] == 63 and all(j['sample_age_ms'] <= 200 for j in state['joints']):
                    break
                time.sleep(0.04)
            self._request(SAVE_CONFIG)
    def save_config(self):
        self._request(SAVE_CONFIG)
    def clear_fault(self):
        self._request(CLEAR_FAULT)
    def enable(self):
        self.enable_attempted = True
        self._request(ENABLE)
        self.armed = True
        self.stop_event.set()
        # Each activation owns its event. An older thread already exiting after
        # STOP cannot consume the new activation's heartbeat loop.
        self.stop_event = threading.Event()
        self.heartbeat_error = None
        self.heartbeat_thread = threading.Thread(target=self._heartbeat_loop, args=(self.stop_event,), daemon=True)
        self.heartbeat_thread.start()
    def _heartbeat_loop(self, stop_event):
        interval = min(0.2, self.configuration.heartbeat_ms / 3000)
        while not stop_event.wait(interval):
            try:
                self._request(HEARTBEAT)
            except Exception as exc:
                if not stop_event.is_set():
                    self.heartbeat_error = exc
                return
    def heartbeat(self):
        self._request(HEARTBEAT)
    def set_targets(self, angles_deg):
        values = list(angles_deg)
        if len(values) != 6 or any(not math.isfinite(v) or abs(v) > 360 for v in values):
            raise ValueError('six finite joint angles in degrees are required')
        self._request(TARGETS, struct.pack('<6i', *(round(v*1000) for v in values)))
    def stop(self, release: bool = False):
        # A failed STOP must also stop renewing the active control lease.
        self.stop_event.set()
        try:
            self._request(STOP, bytes((int(release),)))
        finally:
            if self.heartbeat_thread and self.heartbeat_thread is not threading.current_thread():
                self.heartbeat_thread.join(timeout=2)
        self.armed = self.enable_attempted = False
    def wait_reached(self, timeout: float = 30) -> dict:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if self.heartbeat_error:
                raise ConnectionError('heartbeat failed') from self.heartbeat_error
            state = self.state()
            if state['fault'] != 'NONE':
                raise RuntimeError(f"controller fault: {state['fault']}")
            if state['mode'] == 'ACTIVE' and state['online_mask'] == 63 and state['reached_mask'] == 63 and all(j['sample_age_ms'] <= 200 for j in state['joints']):
                return state
            time.sleep(0.05)
        raise TimeoutError('motion did not reach the target')
    def close(self):
        if self.channel.fd is None:
            return
        if self.armed or self.enable_attempted:
            try:
                self.stop()
            except Exception:
                pass  # Firmware heartbeat fault remains the independent fallback.
        self.stop_event.set()
        if self.heartbeat_thread and self.heartbeat_thread is not threading.current_thread():
            self.heartbeat_thread.join(timeout=2)
        self.channel.close()
    def __enter__(self):
        return self
    def __exit__(self, *exc):
        self.close()

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', required=True)
    parser.add_argument('--baudrate', type=int, choices=(115200, 1000000), default=115200)
    sub = parser.add_subparsers(dest='command', required=True)
    sub.add_parser('state')
    watch = sub.add_parser('watch'); watch.add_argument('--hz', type=float, default=10); watch.add_argument('--duration', type=float, default=10)
    sub.add_parser('config')
    apply = sub.add_parser('apply-config'); apply.add_argument('file'); apply.add_argument('--save', action='store_true')
    sub.add_parser('clear-fault')
    stop = sub.add_parser('stop'); stop.add_argument('--release', action='store_true', help='explicitly disable all six torques; support the arm first')
    move = sub.add_parser('move'); move.add_argument('--angles', nargs=6, type=float, required=True); move.add_argument('--enable', action='store_true'); move.add_argument('--timeout', type=float, default=30)
    home = sub.add_parser('home'); home.add_argument('--enable', action='store_true'); home.add_argument('--timeout', type=float, default=30)
    jog = sub.add_parser('jog'); jog.add_argument('--joint', type=int, choices=range(1,7), required=True); jog.add_argument('--delta', type=float, required=True); jog.add_argument('--enable', action='store_true'); jog.add_argument('--timeout', type=float, default=30)
    args = parser.parse_args()
    with ArmClient(args.port, baudrate=args.baudrate) as arm:
        if args.command == 'state':
            print(json.dumps(arm.state(), ensure_ascii=False, indent=2))
        elif args.command == 'watch':
            if not 0 < args.hz <= 20 or args.duration <= 0:
                parser.error('watch requires 0 < hz <= 20 and duration > 0')
            end = time.monotonic() + args.duration
            while time.monotonic() < end:
                print(json.dumps(arm.state(), ensure_ascii=False), flush=True)
                time.sleep(1/args.hz)
        elif args.command == 'config':
            print(json.dumps(asdict(arm.get_config()), ensure_ascii=False, indent=2))
        elif args.command == 'apply-config':
            with open(args.file, encoding='utf-8') as f:
                values = json.load(f)
            arm.set_config(Configuration(values['heartbeat_ms'], [JointConfig(**j) for j in values['joints']]), save=args.save)
            print('configuration accepted')
        elif args.command == 'clear-fault':
            arm.clear_fault(); print('fault cleared; explicit enable still required')
        elif args.command == 'stop':
            arm.stop(args.release); print('release confirmed' if args.release else 'hold requested')
        else:
            if not args.enable:
                parser.error('motion requires explicit --enable')
            if args.command == 'jog':
                state = arm.state()
                if state['online_mask'] != 63 or any(j['angle_deg'] is None for j in state['joints']):
                    raise RuntimeError('all six fresh valid joint angles are required')
                angles = [j['angle_deg'] for j in state['joints']]
                angles[args.joint-1] += args.delta
            elif args.command == 'home':
                angles = [0.0] * 6
            else:
                angles = args.angles
            arm.enable(); arm.set_targets(angles)
            print(json.dumps(arm.wait_reached(args.timeout), ensure_ascii=False, indent=2))

if __name__ == '__main__':
    try:
        main()
    except (OSError, RuntimeError, ValueError, TimeoutError) as exc:
        raise SystemExit(str(exc))
