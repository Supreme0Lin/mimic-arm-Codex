#!/usr/bin/env python3
"""Mimic Arm Linux desktop console (GTK 3 / PyGObject)."""
from __future__ import annotations

import argparse
import json
from pathlib import Path
import queue
import sys
import time

from gui_backend import ArmWorker, fresh_state, serial_ports

try:
    import gi
    gi.require_version('Gtk', '3.0')
    gi.require_version('Gdk', '3.0')
    from gi.repository import Gdk, GLib, Gtk
except (ImportError, ValueError) as exc:
    raise SystemExit('需要 GTK 3：Ubuntu/Debian 执行 '
                     'sudo apt install python3-gi gir1.2-gtk-3.0\n'
                     '然后使用系统 /usr/bin/python3 启动本程序。') from exc

NAMES = ('底座', '肩部', '肘部', '腕部俯仰', '腕部旋转', '夹爪')
MODES = {'DISABLED': '未使能', 'READY': '就绪', 'ACTIVE': '已使能',
         'HOLD': '保持', 'FAULT': '故障'}
FAULTS = {'NONE': '无', 'COMMUNICATION': '舵机通信异常', 'LIMIT': '超出限位',
          'DEVICE': '设备报警', 'HEARTBEAT': '心跳超时', 'MOTION_TIMEOUT': '跟随/到位超时',
          'TORQUE': '扭矩状态异常', 'BOOT_TORQUE_ON': '启动时扭矩已开启', 'CONFIG': '配置异常'}
CSS = b'''
window { background: #eff3f7; color: #23344b; }
label { font-family: "Noto Sans CJK SC", sans-serif; font-size: 13px; }
.title { font-size: 27px; font-weight: bold; color: #13283e; }
.subtitle { color: #667b90; font-size: 12px; }
.card { background: #ffffff; border: 1px solid #dbe3ec; border-radius: 10px; padding: 12px; }
.section { font-size: 16px; font-weight: bold; }
.metric { font-size: 22px; font-weight: bold; color: #1a7180; }
.numeric { font-family: monospace; font-size: 17px; font-weight: bold; }
.column { color: #667b90; font-size: 12px; }
.badge { background: #dceef1; color: #196570; padding: 6px 12px; border-radius: 14px; }
.warning { color: #b34d16; }
entry, combobox button { background: #f8fafc; border: 1px solid #cbd6e2; border-radius: 5px; min-height: 28px; }
entry.invalid { border-color: #c64236; color: #b63026; }
button { background: #f7f9fc; color: #23344b; border: 1px solid #cad5e2; border-radius: 5px; min-height: 20px; padding: 3px 10px; }
button:hover { background: #e6edf5; }
button:disabled { color: #9da9b7; background: #f2f4f7; border-color: #e3e8ee; }
button.primary { color: white; background: #146e82; border-color: #146e82; }
button.primary:hover { background: #0d5b6d; }
button.primary:disabled { color: #9da9b7; background: #edf1f5; border-color: #e3e8ee; }
button.hold { color: white; background: #bd5929; border-color: #bd5929; font-weight: bold; }
button.hold:disabled { color: #9da9b7; background: #edf1f5; border-color: #e3e8ee; }
textview text { background: #f8fafc; color: #354b63; }
'''


def styled(widget, css_class):
    widget.get_style_context().add_class(css_class)
    return widget


def label(text='', css=None, xalign=0):
    widget = Gtk.Label(label=text, xalign=xalign)
    if css:
        styled(widget, css)
    return widget


def row(spacing=10):
    return Gtk.Box(orientation=Gtk.Orientation.HORIZONTAL, spacing=spacing)


def column(spacing=10):
    return Gtk.Box(orientation=Gtk.Orientation.VERTICAL, spacing=spacing)


class ArmWindow(Gtk.Window):
    def __init__(self, simulate=False, port='', worker=None):
        super().__init__(title='Mimic Arm · Linux 机械臂控制台')
        self.set_default_size(1180, 860)
        self.set_size_request(1010, 700)
        self.worker = worker or ArmWorker()
        self.connected = False
        self.busy = False
        self.closing = False
        self.config = None
        self.state = None
        self.received = 0
        self.seeded = False
        self.last_fault = None
        self.log_lines = []
        self.rows = []
        self.connect('delete-event', self._close)
        self.connect('key-press-event', self._key)
        css = Gtk.CssProvider()
        css.load_from_data(CSS)
        Gtk.StyleContext.add_provider_for_screen(Gdk.Screen.get_default(), css,
                                                Gtk.STYLE_PROVIDER_PRIORITY_APPLICATION)
        root = column(10)
        root.set_border_width(16)
        viewport = Gtk.ScrolledWindow()
        viewport.set_policy(Gtk.PolicyType.NEVER, Gtk.PolicyType.AUTOMATIC)
        viewport.add(root)
        self.add(viewport)
        header = row()
        heading = column(2)
        heading.pack_start(label('Mimic Arm', 'title'), False, False, 0)
        heading.pack_start(label('SO-101  /  Linux 机械臂控制台', 'subtitle'), False, False, 0)
        header.pack_start(heading, True, True, 0)
        self.badge = label('未连接', 'badge')
        self.badge.set_valign(Gtk.Align.CENTER)
        header.pack_end(self.badge, False, False, 0)
        root.pack_start(header, False, False, 0)

        connection = styled(row(8), 'card')
        connection.pack_start(label('控制器串口'), False, False, 0)
        self.port = Gtk.ComboBoxText.new_with_entry()
        self.port.set_hexpand(True)
        connection.pack_start(self.port, True, True, 0)
        self.refresh = self._button('刷新', self._refresh_ports)
        connection.pack_start(self.refresh, False, False, 0)
        self.baud = Gtk.ComboBoxText()
        for value in ('115200', '1000000'):
            self.baud.append_text(value)
        self.baud.set_active(0)
        connection.pack_start(self.baud, False, False, 0)
        self.simulate = Gtk.CheckButton(label='仿真模式')
        self.simulate.set_active(simulate)
        self.simulate.connect('toggled', lambda *_: self._controls())
        connection.pack_start(self.simulate, False, False, 0)
        self.connect_button = self._button('连接', self._connect, 'primary')
        self.disconnect_button = self._button('断开', lambda *_: self._request('disconnect'))
        connection.pack_start(self.connect_button, False, False, 0)
        connection.pack_start(self.disconnect_button, False, False, 0)
        root.pack_start(connection, False, False, 0)

        summary = styled(row(30), 'card')
        self.metrics = {}
        for key, title in (('mode', '控制状态'), ('online', '在线执行器'), ('torque', '扭矩开启'),
                           ('age', '最大反馈年龄'), ('overruns', '周期超期累计')):
            box = column(5)
            box.pack_start(label(title, 'subtitle'), False, False, 0)
            self.metrics[key] = label('—', 'metric')
            box.pack_start(self.metrics[key], False, False, 0)
            summary.pack_start(box, True, True, 0)
        root.pack_start(summary, False, False, 0)

        panel = styled(column(12), 'card')
        panel_header = row()
        panel_header.pack_start(label('关节控制', 'section'), True, True, 0)
        panel_header.pack_start(label('点动步长'), False, False, 0)
        self.step = Gtk.ComboBoxText()
        for value in ('0.5', '1', '2', '5'):
            self.step.append_text(value)
        self.step.set_active(0)
        panel_header.pack_start(self.step, False, False, 0)
        panel_header.pack_start(label('°'), False, False, 0)
        self.fill_button = self._button('填入当前角度', self._fill_current)
        panel_header.pack_start(self.fill_button, False, False, 0)
        panel.pack_start(panel_header, False, False, 0)
        grid = Gtk.Grid(column_spacing=12, row_spacing=6)
        titles = ('关节 / 槽位', '实际角度', '控制器目标', '编辑目标 °', '软件限位 °', '温度 / 电压', '状态', '点动')
        for i, title in enumerate(titles):
            grid.attach(label(title, 'column'), i, 0, 1, 1)
        for i, name in enumerate(NAMES):
            name_widget = label(f'{i + 1:02d}  {name}')
            actual, desired = label('—', 'numeric'), label('—')
            entry = Gtk.Entry()
            entry.set_width_chars(8)
            entry.set_alignment(1)
            entry.set_placeholder_text('等待反馈')
            entry.connect('changed', lambda e: e.get_style_context().remove_class('invalid'))
            limits, sensor, status = label('—', 'subtitle'), label('—'), label('—')
            jog = row(4)
            minus = self._button('−', lambda _, index=i: self._jog(index, -1))
            plus = self._button('+', lambda _, index=i: self._jog(index, 1))
            jog.pack_start(minus, False, False, 0)
            jog.pack_start(plus, False, False, 0)
            for j, widget in enumerate((name_widget, actual, desired, entry, limits, sensor, status, jog)):
                widget.set_valign(Gtk.Align.CENTER)
                if j in (0, 1, 2, 4, 5, 6):
                    widget.set_hexpand(True)
                grid.attach(widget, j, i + 1, 1, 1)
            self.rows.append(dict(name=name_widget, actual=actual, desired=desired, entry=entry,
                                  limits=limits, sensor=sensor, status=status, minus=minus, plus=plus))
        panel.pack_start(grid, False, False, 0)
        panel.pack_start(label('点动相对当前反馈；其它轴保留原目标。编辑数值不会立即运动。夹爪使用标定角度。',
                               'subtitle'), False, False, 0)
        actions = row(8)
        self.enable_button = self._button('使能六轴 · 原位保持', lambda *_: self._request('enable'), 'primary')
        self.send_button = self._button('发送六轴目标', self._send, 'primary')
        self.stop_button = self._button('停止 / 保持  Esc', lambda *_: self._request('stop'), 'hold')
        self.clear_button = self._button('清除故障', lambda *_: self._request('clear'))
        self.release_button = self._button('释放六轴扭矩…', self._release)
        for button in (self.enable_button, self.send_button, self.stop_button, self.clear_button,
                       self.release_button):
            actions.pack_start(button, False, False, 0)
        panel.pack_start(actions, False, False, 0)
        self.notice = label('连接后先检查反馈，再显式使能。使能会让全部六个执行器持位。', 'subtitle')
        self.notice.set_line_wrap(True)
        panel.pack_start(self.notice, False, False, 0)
        root.pack_start(panel, False, False, 0)

        logs = styled(column(8), 'card')
        log_header = row()
        log_header.pack_start(label('运行记录', 'section'), True, True, 0)
        self.export_button = self._button('导出状态与日志', self._export)
        log_header.pack_start(self.export_button, False, False, 0)
        logs.pack_start(log_header, False, False, 0)
        scroll = Gtk.ScrolledWindow()
        scroll.set_policy(Gtk.PolicyType.AUTOMATIC, Gtk.PolicyType.AUTOMATIC)
        scroll.set_min_content_height(65)
        self.log_view = Gtk.TextView(editable=False, cursor_visible=False)
        self.log_view.set_wrap_mode(Gtk.WrapMode.WORD_CHAR)
        self.log_view.set_left_margin(8)
        self.log_view.set_right_margin(8)
        scroll.add(self.log_view)
        logs.pack_start(scroll, True, True, 0)
        root.pack_start(logs, True, True, 0)
        root.pack_start(label('软件停止依赖通信，不能代替硬件急停。断开已使能连接时尝试保持，不自动释放扭矩。',
                              'subtitle'), False, False, 0)
        self._refresh_ports()
        if port:
            self.port.get_child().set_text(port)
        self._log('准备就绪。可先勾选仿真模式体验；真实连接需要本工程的协议 v1 固件。')
        self._controls()
        self.timer = GLib.timeout_add(50, self._pump)

    def _button(self, text, callback, css=None):
        button = Gtk.Button(label=text)
        if css:
            styled(button, css)
        button.connect('clicked', callback)
        return button

    def _refresh_ports(self, *_):
        value = self.port.get_child().get_text()
        ports = serial_ports()
        self.port.remove_all()
        for port in ports:
            self.port.append_text(port)
        self.port.get_child().set_text(value or (ports[0] if ports else ''))

    def _connect(self, *_):
        self._request('connect', port=self.port.get_child().get_text(),
                      baudrate=int(self.baud.get_active_text()), simulate=self.simulate.get_active())

    def _request(self, action, **args):
        if self.worker.submit(action, **args):
            self.busy = True
            self._controls()
        else:
            self._log('上一项操作尚未完成，请稍候。', error=True)

    def _jog(self, index, sign):
        self._request('jog', index=index, delta=sign * float(self.step.get_active_text()))

    def _send(self, *_):
        values = []
        try:
            from gui_backend import validate_targets
            from mimic_arm import Configuration, JointConfig
            for item in self.rows:
                try:
                    values.append(float(item['entry'].get_text()))
                except ValueError:
                    styled(item['entry'], 'invalid')
                    raise ValueError('请填写六个有效的目标角度')
            config = Configuration(self.config['heartbeat_ms'],
                                   [JointConfig(**j) for j in self.config['joints']])
            validate_targets(values, config)
        except (ValueError, TypeError) as exc:
            self._log(str(exc), error=True)
            return
        self._request('targets', values=values)

    def _fill_current(self, *_):
        if self.state and fresh_state(self.state):
            self._set_targets([j['angle_deg'] for j in self.state['joints']])
            self._log('已把当前角度填入编辑框；尚未发送。')

    def _set_targets(self, values):
        for item, value in zip(self.rows, values):
            item['entry'].set_text(f'{value:.3f}')

    def _release(self, *_):
        dialog = Gtk.MessageDialog(transient_for=self, modal=True,
                                   message_type=Gtk.MessageType.WARNING,
                                   buttons=Gtk.ButtonsType.CANCEL,
                                   text='确认已支撑机械臂，再关闭全部扭矩？')
        dialog.format_secondary_text('释放后关节不再持位，重力轴可能下落。普通停止请使用“停止 / 保持”。')
        dialog.add_button('已支撑，释放扭矩', Gtk.ResponseType.OK)
        result = dialog.run()
        dialog.destroy()
        if result == Gtk.ResponseType.OK:
            self._request('release')

    def _export(self, *_):
        dialog = Gtk.FileChooserDialog(title='导出状态与运行记录', transient_for=self,
                                       action=Gtk.FileChooserAction.SAVE)
        dialog.add_buttons('取消', Gtk.ResponseType.CANCEL, '保存', Gtk.ResponseType.OK)
        dialog.set_do_overwrite_confirmation(True)
        dialog.set_current_name('mimic-arm-status.json')
        if dialog.run() == Gtk.ResponseType.OK:
            try:
                data = dict(exported_at=time.strftime('%Y-%m-%dT%H:%M:%S%z'),
                            connected=self.connected, config=self.config, state=self.state,
                            host_state_age_ms=round((time.monotonic() - self.received) * 1000)
                            if self.received else None, log=self.log_lines)
                Path(dialog.get_filename()).write_text(json.dumps(data, ensure_ascii=False, indent=2),
                                                      encoding='utf-8')
                self._log('状态、配置和日志已导出。')
            except OSError as exc:
                self._log(f'导出失败：{exc}', error=True)
        dialog.destroy()

    def _log(self, message, error=False):
        text = f'{time.strftime("%H:%M:%S")}  {"! " if error else ""}{message}'
        self.log_lines.append(text)
        self.log_lines = self.log_lines[-200:]
        buffer = self.log_view.get_buffer()
        buffer.set_text('\n'.join(self.log_lines))
        self.log_view.scroll_to_iter(buffer.get_end_iter(), 0, False, 0, 1)
        if error:
            self.notice.set_text(message)
            styled(self.notice, 'warning')

    def _update_state(self, state):
        self.state = state
        self.metrics['mode'].set_text(MODES.get(state['mode'], state['mode']))
        self.metrics['online'].set_text(f'{bin(state["online_mask"]).count("1")} / 6')
        self.metrics['torque'].set_text(f'{bin(state["torque_mask"]).count("1")} / 6')
        self.metrics['age'].set_text(f'{max(j["sample_age_ms"] for j in state["joints"])} ms')
        self.metrics['overruns'].set_text(str(state['overruns']))
        for item, joint in zip(self.rows, state['joints']):
            angle = joint['angle_deg']
            item['actual'].set_text('—' if angle is None else f'{angle:.2f}°')
            item['desired'].set_text(f'{joint["desired_deg"]:.2f}°' if state['mode'] in ('ACTIVE', 'HOLD') else '—')
            item['sensor'].set_text(f'{joint["temperature"]} °C / {joint["voltage"]:.1f} V')
            if not joint['valid'] or joint['sample_age_ms'] > 200:
                status = '离线 / 过期'
            elif joint['error']:
                status = f'报警 0x{joint["error"]:02X}'
            elif joint['torque'] == 0:
                status = '扭矩关闭'
            else:
                status = '到位' if joint['reached'] else '持位 / 跟随'
            item['status'].set_text(status)
            item['actual'].set_tooltip_text(f'物理 ID {joint["id"]} · 原始位置 {joint["position"]}\n'
                                            f'反馈年龄 {joint["sample_age_ms"]} ms · '
                                            f'速度 {joint["speed_rpm"]:.2f} RPM · 原始负载 {joint["load_raw"]}')
        if not self.seeded and fresh_state(state):
            self._set_targets([j['angle_deg'] for j in state['joints']])
            self.seeded = True
        if state['fault'] != self.last_fault:
            self.last_fault = state['fault']
            if state['fault'] != 'NONE':
                self._log(f'故障 {state["fault"]}：{FAULTS.get(state["fault"], "未知故障")}。'
                          '排除原因后清除故障，再显式使能。', error=True)
            else:
                self.notice.get_style_context().remove_class('warning')
                self.notice.set_text('反馈有效后可使能。停止保持保留扭矩；清除故障不会自动运动。')

    def _controls(self):
        pending = self.worker.pending is not None or self.worker.busy
        busy = self.busy or pending or self.closing
        live = self.connected and self.state is not None and time.monotonic() - self.received <= 0.6
        fresh = live and fresh_state(self.state)
        healthy = fresh and self.state['fault'] == 'NONE'
        active = healthy and self.state['mode'] == 'ACTIVE'
        self.connect_button.set_sensitive(not self.connected and not busy)
        self.disconnect_button.set_sensitive(self.connected and not self.closing)
        self.simulate.set_sensitive(not self.connected and not busy)
        for widget in (self.port, self.baud, self.refresh):
            widget.set_sensitive(not self.connected and not busy and not self.simulate.get_active())
        self.enable_button.set_sensitive(bool(healthy and not active and not busy))
        self.send_button.set_sensitive(bool(active and not busy))
        self.stop_button.set_sensitive(self.connected and not self.closing)
        self.release_button.set_sensitive(self.connected and not busy)
        self.clear_button.set_sensitive(bool(fresh and self.state['fault'] != 'NONE' and not busy))
        self.fill_button.set_sensitive(bool(fresh and not busy))
        self.step.set_sensitive(bool(active and not busy))
        for item in self.rows:
            item['entry'].set_sensitive(bool(healthy and not busy))
            item['minus'].set_sensitive(bool(active and not busy))
            item['plus'].set_sensitive(bool(active and not busy))
        if self.connected:
            prefix = '仿真' if self.simulate.get_active() else '实机'
            self.badge.set_text(f'{prefix} · ' + ('通信等待' if not live else
                                MODES.get(self.state['mode'], self.state['mode'])))

    def _pump(self):
        self.worker.pulse()
        while True:
            try:
                event = self.worker.events.get_nowait()
            except queue.Empty:
                break
            kind = event['kind']
            if kind == 'connected':
                self.connected = True
                self.config = event['config']
                self.seeded = False
                self.last_fault = None
                for i, (item, joint) in enumerate(zip(self.rows, self.config['joints'])):
                    item['name'].set_text(f'{i + 1:02d}  {NAMES[i]}')
                    item['name'].set_tooltip_text(f'配置中的物理舵机 ID：{joint["id"]}')
                    item['limits'].set_text(f'{joint["min_mdeg"] / 1000:.2f} ～ {joint["max_mdeg"] / 1000:.2f}')
                    item['limits'].set_tooltip_text(f'目标坡度 {joint["rate_mdeg_s"] / 1000:.1f}°/s\n'
                                                   f'速度配置 {joint["speed"]} · 加速度 {joint["acceleration"]}')
                self._log(f'{"仿真" if event["simulate"] else "实机"}连接成功：{event["port"]}；未自动使能。')
            elif kind == 'disconnected':
                self.connected = False
                self.state = None
                self.received = 0
                self.seeded = False
                self.badge.set_text('未连接')
                for metric in self.metrics.values():
                    metric.set_text('—')
                for item in self.rows:
                    for key in ('actual', 'desired', 'sensor', 'status'):
                        item[key].set_text('—')
                    item['entry'].set_text('')
            elif kind == 'state':
                self.received = event['received']
                self._update_state(event['state'])
            elif kind == 'targets':
                self._set_targets(event['values'])
            elif kind == 'busy':
                self.busy = event['value']
            elif kind in ('log', 'error'):
                self._log(event['message'], error=kind == 'error')
            elif kind == 'finished':
                self.destroy()
                if Gtk.main_level():
                    Gtk.main_quit()
                return False
        self._controls()
        return True

    def _key(self, _, event):
        if event.keyval == Gdk.KEY_Escape and self.connected:
            self._request('stop')
            return True
        return False

    def _close(self, *_):
        if not self.closing:
            self.closing = True
            self._log('正在关闭连接；已使能时先请求保持…')
            self._request('shutdown')
        return True


def main():
    parser = argparse.ArgumentParser(description='Mimic Arm Linux 图形控制台')
    parser.add_argument('--port', default='', help='预填协议串口，不会自动连接或使能')
    parser.add_argument('--simulate', action='store_true', help='默认选中仿真模式（先执行 make build）')
    args = parser.parse_args()
    if not Gtk.init_check()[0]:
        raise SystemExit('无法连接图形桌面。请在 Linux 桌面的终端运行；无桌面时可使用 host/mimic_arm.py。')
    window = ArmWindow(args.simulate, args.port)
    window.show_all()
    try:
        Gtk.main()
    except KeyboardInterrupt:
        window._close()
        Gtk.main()


if __name__ == '__main__':
    main()
