"""Serial owner for the Linux GUI. No GUI dependency; testable with the C simulator."""
from __future__ import annotations

from dataclasses import asdict
import glob
import math
import queue
import threading
import time

from mimic_arm import ArmClient, Configuration, DriverError, JointConfig


def serial_ports():
    # Prefer stable names; do not probe/open ports during discovery.
    return sorted(glob.glob('/dev/serial/by-id/*')) + sorted(
        glob.glob('/dev/ttyACM*') + glob.glob('/dev/ttyUSB*'))


def fresh_state(state):
    return (state['online_mask'] == 63 and len(state['joints']) == 6 and
            all(j['valid'] and j['angle_deg'] is not None and
                math.isfinite(j['angle_deg']) and j['sample_age_ms'] <= 200
                for j in state['joints']))


def validate_targets(values, config):
    if len(values) != 6:
        raise ValueError('必须填写全部六个目标角度')
    result = [float(v) for v in values]
    for i, (v, joint) in enumerate(zip(result, config.joints)):
        if not math.isfinite(v) or not joint.min_mdeg <= round(v * 1000) <= joint.max_mdeg:
            raise ValueError(f'关节 {i + 1} 目标必须在 '
                             f'{joint.min_mdeg / 1000:.3f}° ～ {joint.max_mdeg / 1000:.3f}° 内')
    return result


class ArmWorker:
    """One serial connection; one pending operation; STOP discards pending work.

    The GUI must call pulse() regularly. A stalled/closed GUI stops renewing the
    control lease and requests HOLD. Serial timeouts remain bounded; neither this
    watchdog nor a STOP acknowledgement establishes physical emergency stopping.
    """
    POLL_SECONDS = 0.10
    STREAM_SECONDS = 0.06
    UI_TIMEOUT = 1.0

    def __init__(self, client_factory=ArmClient):
        self.events = queue.SimpleQueue()
        self.client_factory = client_factory
        self.client = None
        self.simulator = None
        self.condition = threading.Condition()
        self.pending = None
        self.stream_values = None
        self.busy = False
        self.urgent = False
        self.epoch = 0
        self.finished = False
        self.last_pulse = time.monotonic()
        self.thread = threading.Thread(target=self._run, name='mimic-serial', daemon=True)
        self.thread.start()

    def emit(self, kind, **data):
        self.events.put(dict(kind=kind, **data))

    def pulse(self):
        self.last_pulse = time.monotonic()

    def is_busy(self):
        with self.condition:
            return self.busy or self.pending is not None

    def submit_stream(self, values):
        """Coalesce live slider targets without queueing lag or busy-error spam."""
        with self.condition:
            if self.finished or self.urgent:
                return False
            self.stream_values = list(values)
            self.condition.notify()
        return True

    def submit(self, action, **args):
        priority = action in ('stop', 'disconnect', 'shutdown')
        with self.condition:
            if self.finished:
                return False
            self.stream_values = None
            if priority:
                # Preserve an already requested shutdown/disconnect.
                if self.pending and self.pending[0] == 'shutdown':
                    return False
                if self.pending and self.pending[0] == 'disconnect' and action == 'stop':
                    return False
                self.epoch += 1
                self.urgent = True
                if self.client:
                    self.client.stop_event.set()
            elif self.busy or self.pending:
                return False
            self.pending = (action, args)
            self.condition.notify()
        return True

    def _state(self):
        if self.client.heartbeat_error:
            raise ConnectionError(f'心跳失败：{self.client.heartbeat_error}')
        state = self.client.state()
        if state['mode'] != 'ACTIVE':
            self.client.stop_event.set()
        self.emit('state', state=state, received=time.monotonic())
        return state

    def _check_command(self, epoch):
        if self.urgent or epoch != self.epoch:
            raise ValueError('操作已被停止/断开请求取消')
        if time.monotonic() - self.last_pulse > self.UI_TIMEOUT:
            raise ConnectionError('界面响应超时，取消控制')

    def _disconnect(self):
        with self.condition:
            self.stream_values = None
        client, self.client = self.client, None
        if client:
            client.stop_event.set()
            if client.armed or client.enable_attempted:
                try:
                    client.stop()
                    self.emit('log', message='断开前已请求 HOLD，扭矩保持开启。')
                except Exception as exc:
                    self.emit('error', message=f'保持请求未确认，实物状态未知：{exc}')
            client.close()
        if self.simulator:
            self.simulator.close()
            self.simulator = None
        self.emit('disconnected')

    def _wait_waypoint(self, epoch, timeout):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self._check_command(epoch)
            state = self._state()
            if state['fault'] != 'NONE':
                raise RuntimeError(f'运动期间触发故障：{state["fault"]}')
            if state['mode'] != 'ACTIVE':
                raise ValueError('控制器已退出使能状态，序列中止')
            if fresh_state(state) and state['reached_mask'] == 63:
                return state
            time.sleep(0.05)
        raise TimeoutError('等待关键帧到位超时')

    def _sleep_cancellable(self, seconds, epoch):
        end = time.monotonic() + max(0.0, float(seconds))
        next_state = time.monotonic() + self.POLL_SECONDS
        while time.monotonic() < end:
            self._check_command(epoch)
            now = time.monotonic()
            if now >= next_state:
                state = self._state()
                if state['fault'] != 'NONE' or state['mode'] != 'ACTIVE':
                    raise ValueError('停顿期间控制器退出使能或发生故障')
                next_state = time.monotonic() + self.POLL_SECONDS
            time.sleep(min(0.04, max(0.0, end - time.monotonic())))

    def _execute(self, action, args, epoch):
        if action in ('disconnect', 'shutdown'):
            self._disconnect()
            return
        if action == 'connect':
            if self.client:
                raise ValueError('请先断开当前连接')
            self._check_command(epoch)
            port = args.get('port', '').strip()
            if args.get('simulate'):
                from simulator_link import SimulatorLink
                self.simulator = SimulatorLink()
                port = self.simulator.port
            elif not port:
                raise ValueError('请选择或填写串口路径')
            try:
                self.client = self.client_factory(
                    port, baudrate=args.get('baudrate', 115200), timeout=0.8)
                self.emit('connected', port=port, simulate=bool(self.simulator),
                          config=asdict(self.client.configuration))
                self._state()
            except Exception:
                self._disconnect()
                raise
            return
        if not self.client:
            raise ValueError('尚未连接控制器')
        if action == 'stop':
            self.client.stop()
            self.emit('log', message='HOLD 请求已确认；保留扭矩。再次运动需重新使能。')
        elif action == 'release':
            self._check_command(epoch)
            self.client.stop(release=True)
            self.emit('log', message='六轴关闭扭矩已回读确认。')
        elif action == 'clear':
            self._check_command(epoch)
            self.client.clear_fault()
            self.emit('log', message='故障已清除；不会自动恢复运动。')
        elif action == 'apply_config':
            state = self._state()
            if not fresh_state(state) or state['torque_mask'] != 0 or state['mode'] == 'ACTIVE':
                raise ValueError('修改或保存配置前，必须确认六轴在线且全部关闭扭矩')
            self._check_command(epoch)
            raw = args['config']
            save = bool(args.get('save', False))
            cfg = Configuration(int(raw['heartbeat_ms']),
                                [JointConfig(**j) for j in raw['joints']])
            self.client.set_config(cfg, save=save)
            # Wait briefly so the next state snapshot reflects the newly applied config.
            deadline = time.monotonic() + 0.5
            while time.monotonic() < deadline:
                state = self._state()
                if fresh_state(state):
                    break
                time.sleep(0.04)
            self.emit('config', config=asdict(self.client.configuration))
            self.emit('log', message='配置已应用并保存到 NVS。' if save else '配置已应用到控制器（未写入 NVS）。')
            return
        elif action == 'sequence':
            state = self._state()
            if not fresh_state(state) or state['fault'] != 'NONE':
                raise ValueError('需要六轴有效、新鲜且无故障的反馈')
            if state['mode'] != 'ACTIVE':
                raise ValueError('执行姿态序列前请先显式使能六轴')
            waypoints = args.get('waypoints') or []
            if not waypoints:
                raise ValueError('姿态序列为空，请先记录至少一个姿态')
            dwell = float(args.get('dwell', 0.5))
            if not math.isfinite(dwell) or not 0 <= dwell <= 10:
                raise ValueError('姿态停顿时间必须在 0～10 秒内')
            timeout = float(args.get('timeout', 25.0))
            validated = [(wp.get('name', f'姿态 {i + 1}'),
                          validate_targets(wp['angles'], self.client.configuration))
                         for i, wp in enumerate(waypoints)]
            total = len(validated)
            for i, (name, angles) in enumerate(validated):
                self._check_command(epoch)
                self.client.set_targets(angles)
                self.emit('targets', values=angles)
                self.emit('log', message=f'序列 [{i + 1}/{total}] 前往「{name}」：' +
                          ', '.join(f'{v:.2f}°' for v in angles))
                self._wait_waypoint(epoch, timeout)
                if i + 1 < total and dwell > 0:
                    self._sleep_cancellable(dwell, epoch)
            self.emit('log', message=f'姿态序列执行完成（共 {total} 步），当前保持在末姿态。')
        elif action in ('enable', 'targets', 'jog'):
            state = self._state()
            if not fresh_state(state) or state['fault'] != 'NONE':
                raise ValueError('需要六轴有效、新鲜且无故障的反馈')
            self._check_command(epoch)
            if action == 'enable':
                self.client.enable()
                state = self._state()
                self.emit('targets', values=[j['angle_deg'] for j in state['joints']])
                self.emit('log', message='六轴已使能并原位保持，可以点动或发送目标。')
                return
            if state['mode'] != 'ACTIVE':
                raise ValueError('请先显式使能六轴')
            if action == 'jog':
                index, delta = args['index'], float(args['delta'])
                if index not in range(6) or not math.isfinite(delta) or not 0 < abs(delta) <= 10:
                    raise ValueError('点动步长必须在 0～10° 内，且不能为零')
                # No accumulated click queue: selected axis starts from measured
                # position, other axes retain their accepted targets.
                values = [j['desired_deg'] for j in state['joints']]
                values[index] = state['joints'][index]['angle_deg'] + delta
            else:
                values = args['values']
            values = validate_targets(values, self.client.configuration)
            self._check_command(epoch)
            self.client.set_targets(values)
            self.emit('targets', values=values)
            self.emit('log', message='目标已接受（六轴等时协同推进）：' +
                      ', '.join(f'{v:.2f}°' for v in values))
        else:
            raise ValueError(f'未知操作：{action}')
        self._state()

    def _handle_stream(self, values, epoch):
        self._check_command(epoch)
        state = self._state()
        if not fresh_state(state) or state['fault'] != 'NONE' or state['mode'] != 'ACTIVE':
            return
        checked = validate_targets(values, self.client.configuration)
        self._check_command(epoch)
        self.client.set_targets(checked)
        self._state()

    def _run(self):
        next_poll = 0.0
        next_stream = 0.0
        try:
            while True:
                stream_item = None
                with self.condition:
                    item = self.pending
                    self.pending = None
                    if item:
                        self.busy = True
                        self.urgent = False
                    elif self.stream_values is not None and time.monotonic() >= next_stream:
                        stream_item = self.stream_values
                        self.stream_values = None
                    epoch = self.epoch
                if item:
                    action, args = item
                    self.emit('busy', value=True)
                    try:
                        self._execute(action, args, epoch)
                    except (ValueError, DriverError) as exc:
                        self.emit('error', message=str(exc))
                    except Exception as exc:
                        self.emit('error', message=f'通信/运行错误：{exc}')
                        self._disconnect()
                    finally:
                        with self.condition:
                            self.busy = False
                        self.emit('busy', value=False)
                    if action == 'shutdown':
                        return
                    next_poll = 0
                elif stream_item is not None and self.client:
                    try:
                        self._handle_stream(stream_item, epoch)
                        next_stream = time.monotonic() + self.STREAM_SECONDS
                        next_poll = time.monotonic() + self.POLL_SECONDS
                    except (ValueError, DriverError) as exc:
                        self.emit('error', message=str(exc))
                    except Exception as exc:
                        self.emit('error', message=f'通信/运行错误：{exc}')
                        self._disconnect()
                if self.client:
                    try:
                        if time.monotonic() - self.last_pulse > self.UI_TIMEOUT:
                            raise ConnectionError('界面超过 1 秒无响应，已终止控制连接')
                        if time.monotonic() >= next_poll:
                            self._state()
                            next_poll = time.monotonic() + self.POLL_SECONDS
                    except Exception as exc:
                        self.emit('error', message=str(exc))
                        self._disconnect()
                with self.condition:
                    if not self.pending and (self.stream_values is None or time.monotonic() < next_stream):
                        self.condition.wait(0.02)
        finally:
            self._disconnect()
            with self.condition:
                self.finished = True
            self.emit('finished')
