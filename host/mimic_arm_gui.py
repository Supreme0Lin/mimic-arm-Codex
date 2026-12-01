#!/usr/bin/env python3
"""Mimic Arm Linux desktop console (GTK 3 / PyGObject)."""
from __future__ import annotations

import argparse
import copy
import json
import math
from pathlib import Path
import queue
import time

from gui_backend import ArmWorker, fresh_state, serial_ports, validate_targets
from mimic_arm import Configuration, JointConfig, decode_servo_error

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
.title { font-size: 26px; font-weight: bold; color: #13283e; }
.subtitle { color: #667b90; font-size: 12px; }
.card { background: #ffffff; border: 1px solid #dbe3ec; border-radius: 10px; padding: 12px; }
.section { font-size: 15px; font-weight: bold; color: #162c42; }
.metric { font-size: 21px; font-weight: bold; color: #1a7180; }
.numeric { font-family: monospace; font-size: 16px; font-weight: bold; }
.mono-sub { font-family: monospace; font-size: 12px; color: #415870; }
.column { color: #667b90; font-size: 12px; }
.badge { background: #e2e8f0; color: #334155; padding: 6px 14px; border-radius: 14px; font-weight: bold; }
.badge-ready { background: #dceef1; color: #196570; }
.badge-active { background: #d6f5e3; color: #0f683c; }
.badge-hold { background: #fdebc8; color: #8c4608; }
.badge-fault { background: #fde0de; color: #a32018; }
.warning { color: #b34d16; font-weight: bold; }
.status-ok { color: #126b40; font-weight: bold; }
.status-warn { color: #9c4a0d; }
.status-err { color: #b42318; font-weight: bold; }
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
scale trough { min-height: 6px; border-radius: 3px; background: #e2e8f0; }
scale highlight { min-height: 6px; border-radius: 3px; background: #146e82; }
scale slider { min-width: 14px; min-height: 14px; }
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


class ConfigDialog(Gtk.Dialog):
    """Modal configuration & motion-speed editor. Requires all 6 torques OFF to apply."""
    def __init__(self, parent, config_dict, can_apply):
        super().__init__(title='控制器参数与运动调速配置', transient_for=parent, modal=True)
        self.set_default_size(860, 470)
        self.raw = copy.deepcopy(config_dict)
        self.can_apply = can_apply
        self.save_nvs = False
        self.joint_widgets = []

        content = self.get_content_area()
        content.set_border_width(14)
        content.set_spacing(10)

        top = row(10)
        top.pack_start(label('心跳租约超时 (ms, 300～5000):'), False, False, 0)
        self.heartbeat_entry = Gtk.Entry()
        self.heartbeat_entry.set_width_chars(7)
        self.heartbeat_entry.set_text(str(self.raw['heartbeat_ms']))
        top.pack_start(self.heartbeat_entry, False, False, 0)

        top.pack_start(label('  批量设六轴坡度 (°/s):'), False, False, 0)
        self.batch_rate = Gtk.Entry()
        self.batch_rate.set_width_chars(6)
        self.batch_rate.set_placeholder_text('如 15')
        top.pack_start(self.batch_rate, False, False, 0)

        top.pack_start(label('批量设舵机速度档:'), False, False, 0)
        self.batch_speed = Gtk.Entry()
        self.batch_speed.set_width_chars(6)
        self.batch_speed.set_placeholder_text('如 300')
        top.pack_start(self.batch_speed, False, False, 0)

        batch_btn = Gtk.Button(label='一键填入六轴')
        batch_btn.connect('clicked', self._apply_batch)
        top.pack_start(batch_btn, False, False, 0)
        content.pack_start(top, False, False, 0)

        grid = Gtk.Grid(column_spacing=10, row_spacing=6)
        headers = ('槽位 / 关节', '物理 ID', '方向', '最小限位 °', '最大限位 °',
                   '协同坡度 °/s', '舵机速度档', '加速度', '温度上限 °C')
        for col, text in enumerate(headers):
            grid.attach(label(text, 'column'), col, 0, 1, 1)

        for i, joint in enumerate(self.raw['joints']):
            grid.attach(label(f'{i + 1:02d} {NAMES[i]}'), 0, i + 1, 1, 1)
            fields = {}
            specs = (
                ('id', str(joint['id']), 4),
                ('direction', str(joint['direction']), 4),
                ('min_deg', f'{joint["min_mdeg"] / 1000:.3f}', 8),
                ('max_deg', f'{joint["max_mdeg"] / 1000:.3f}', 8),
                ('rate_deg_s', f'{joint["rate_mdeg_s"] / 1000:.2f}', 7),
                ('speed', str(joint['speed']), 6),
                ('acceleration', str(joint['acceleration']), 5),
                ('max_temp', str(joint['max_temp']), 5),
            )
            for offset_col, (key, val, width) in enumerate(specs, start=1):
                ent = Gtk.Entry()
                ent.set_width_chars(width)
                ent.set_alignment(1)
                ent.set_text(val)
                grid.attach(ent, offset_col, i + 1, 1, 1)
                fields[key] = ent
            self.joint_widgets.append(fields)
        content.pack_start(grid, False, False, 0)

        hint_text = ('提示：舵机速度细档 200 ≈ 17.6°/s（2.92 RPM），400 ≈ 35.2°/s。'
                     '固件会自动按六轴最慢轴等时插补并匹配速度档。')
        if not can_apply:
            hint_text = '当前有执行器开启扭矩或反馈未就绪：仅供查看/导出。如需应用修改，请先释放六轴扭矩。'
        self.msg = label(hint_text, 'warning' if not can_apply else 'subtitle')
        self.msg.set_line_wrap(True)
        content.pack_start(self.msg, False, False, 0)

        io_row = row(8)
        import_btn = Gtk.Button(label='从 JSON 导入…')
        import_btn.connect('clicked', self._import_json)
        export_btn = Gtk.Button(label='导出配置 JSON…')
        export_btn.connect('clicked', self._export_json)
        io_row.pack_start(import_btn, False, False, 0)
        io_row.pack_start(export_btn, False, False, 0)
        content.pack_start(io_row, False, False, 0)

        self.add_button('取消', Gtk.ResponseType.CANCEL)
        apply_ram = self.add_button('仅应用 (RAM)', 101)
        apply_nvs = self.add_button('应用并保存到 NVS', 102)
        styled(apply_nvs, 'primary')
        apply_ram.set_sensitive(can_apply)
        apply_nvs.set_sensitive(can_apply)
        self.show_all()

    def _apply_batch(self, *_):
        rate_text = self.batch_rate.get_text().strip()
        speed_text = self.batch_speed.get_text().strip()
        for fields in self.joint_widgets:
            if rate_text:
                fields['rate_deg_s'].set_text(rate_text)
            if speed_text:
                fields['speed'].set_text(speed_text)

    def build_config_dict(self):
        hb = int(self.heartbeat_entry.get_text().strip())
        if not 300 <= hb <= 5000:
            raise ValueError('心跳超时必须在 300～5000 ms 内')
        joints = []
        seen_ids = set()
        for i, (orig, fields) in enumerate(zip(self.raw['joints'], self.joint_widgets)):
            jid = int(fields['id'].get_text().strip())
            direction = int(fields['direction'].get_text().strip())
            min_mdeg = round(float(fields['min_deg'].get_text().strip()) * 1000)
            max_mdeg = round(float(fields['max_deg'].get_text().strip()) * 1000)
            rate_mdeg_s = round(float(fields['rate_deg_s'].get_text().strip()) * 1000)
            speed = int(fields['speed'].get_text().strip())
            accel = int(fields['acceleration'].get_text().strip())
            max_temp = int(fields['max_temp'].get_text().strip())
            if not 1 <= jid <= 253 or jid in seen_ids:
                raise ValueError(f'关节 {i + 1} 的物理 ID 必须在 1～253 且不可重复')
            seen_ids.add(jid)
            if direction not in (-1, 1):
                raise ValueError(f'关节 {i + 1} 方向只能为 1 或 -1')
            if min_mdeg >= max_mdeg:
                raise ValueError(f'关节 {i + 1} 最小限位必须小于最大限位')
            if not 100 <= rate_mdeg_s <= 50000:
                raise ValueError(f'关节 {i + 1} 协同坡度必须在 0.1～50.0 °/s 内')
            if not 50 <= speed <= 32767:
                raise ValueError(f'关节 {i + 1} 舵机速度档必须在 50～32767 内')
            if not 1 <= accel <= 254:
                raise ValueError(f'关节 {i + 1} 加速度必须在 1～254 内')
            if not 20 <= max_temp <= 90:
                raise ValueError(f'关节 {i + 1} 温度上限必须在 20～90 °C 内')
            updated = dict(orig)
            updated.update(id=jid, direction=direction, min_mdeg=min_mdeg, max_mdeg=max_mdeg,
                           rate_mdeg_s=rate_mdeg_s, speed=speed, acceleration=accel,
                           max_temp=max_temp)
            joints.append(updated)
        # Validate binary round-trip
        Configuration(hb, [JointConfig(**j) for j in joints]).encode()
        return dict(heartbeat_ms=hb, joints=joints)

    def _populate_from_dict(self, data):
        self.raw = copy.deepcopy(data)
        self.heartbeat_entry.set_text(str(data['heartbeat_ms']))
        for joint, fields in zip(data['joints'], self.joint_widgets):
            fields['id'].set_text(str(joint['id']))
            fields['direction'].set_text(str(joint['direction']))
            fields['min_deg'].set_text(f'{joint["min_mdeg"] / 1000:.3f}')
            fields['max_deg'].set_text(f'{joint["max_mdeg"] / 1000:.3f}')
            fields['rate_deg_s'].set_text(f'{joint["rate_mdeg_s"] / 1000:.2f}')
            fields['speed'].set_text(str(joint['speed']))
            fields['acceleration'].set_text(str(joint['acceleration']))
            fields['max_temp'].set_text(str(joint['max_temp']))

    def _import_json(self, *_):
        dlg = Gtk.FileChooserDialog(title='导入标定与参数 JSON', transient_for=self,
                                    action=Gtk.FileChooserAction.OPEN)
        dlg.add_buttons('取消', Gtk.ResponseType.CANCEL, '打开', Gtk.ResponseType.OK)
        if dlg.run() == Gtk.ResponseType.OK:
            try:
                data = json.loads(Path(dlg.get_filename()).read_text(encoding='utf-8'))
                if len(data.get('joints', [])) != 6 or 'heartbeat_ms' not in data:
                    raise ValueError('JSON 必须包含 heartbeat_ms 和 6 个 joints 条目')
                self._populate_from_dict(data)
                self.msg.set_text('已从文件载入配置数值，核对后点击应用。')
            except Exception as exc:
                self.msg.set_text(f'导入失败：{exc}')
                styled(self.msg, 'warning')
        dlg.destroy()

    def _export_json(self, *_):
        try:
            cfg = self.build_config_dict()
        except Exception as exc:
            self.msg.set_text(f'参数格式错误：{exc}')
            styled(self.msg, 'warning')
            return
        dlg = Gtk.FileChooserDialog(title='导出标定与参数 JSON', transient_for=self,
                                    action=Gtk.FileChooserAction.SAVE)
        dlg.add_buttons('取消', Gtk.ResponseType.CANCEL, '保存', Gtk.ResponseType.OK)
        dlg.set_do_overwrite_confirmation(True)
        dlg.set_current_name('calibration.json')
        if dlg.run() == Gtk.ResponseType.OK:
            try:
                Path(dlg.get_filename()).write_text(
                    json.dumps(cfg, ensure_ascii=False, indent=2), encoding='utf-8')
                self.msg.set_text('配置 JSON 已保存。')
            except OSError as exc:
                self.msg.set_text(f'保存失败：{exc}')
        dlg.destroy()


class ArmWindow(Gtk.Window):
    def __init__(self, simulate=False, port='', worker=None):
        super().__init__(title='Mimic Arm · Linux 六轴机械臂控制台')
        self.set_default_size(1260, 910)
        self.set_size_request(1020, 700)
        self.worker = worker or ArmWorker()
        self.connected = False
        self.busy = False
        self.closing = False
        self.config = None
        self.state = None
        self.received = 0
        self.seeded = False
        self.last_fault = None
        self._syncing_widgets = False
        self.poses = []
        self.log_lines = []
        self.rows = []
        self.connect('delete-event', self._close)
        self.connect('key-press-event', self._key)
        css = Gtk.CssProvider()
        css.load_from_data(CSS)
        Gtk.StyleContext.add_provider_for_screen(Gdk.Screen.get_default(), css,
                                                Gtk.STYLE_PROVIDER_PRIORITY_APPLICATION)
        root = column(10)
        root.set_border_width(14)
        viewport = Gtk.ScrolledWindow()
        viewport.set_policy(Gtk.PolicyType.NEVER, Gtk.PolicyType.AUTOMATIC)
        viewport.add(root)
        self.add(viewport)

        header = row()
        heading = column(2)
        heading.pack_start(label('Mimic Arm', 'title'), False, False, 0)
        heading.pack_start(label('SO-101  /  Linux 六轴协同控制与示教台', 'subtitle'), False, False, 0)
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

        summary = styled(row(24), 'card')
        self.metrics = {}
        for key, title in (('mode', '控制状态'), ('online', '在线执行器'), ('torque', '扭矩开启'),
                           ('reached', '协同到位'), ('age', '最大反馈年龄'), ('overruns', '周期超期累计')):
            box = column(4)
            box.pack_start(label(title, 'subtitle'), False, False, 0)
            self.metrics[key] = label('—', 'metric')
            box.pack_start(self.metrics[key], False, False, 0)
            summary.pack_start(box, True, True, 0)
        root.pack_start(summary, False, False, 0)

        panel = styled(column(10), 'card')
        panel_header = row(8)
        panel_header.pack_start(label('关节控制', 'section'), True, True, 0)
        self.live_follow = Gtk.CheckButton(label='滑块实时跟随')
        self.live_follow.set_tooltip_text('勾选后（仅在已使能状态），拖动目标滑块会实时平顺流式下发六轴目标')
        panel_header.pack_start(self.live_follow, False, False, 0)
        panel_header.pack_start(label('点动步长'), False, False, 0)
        self.step = Gtk.ComboBoxText()
        for value in ('0.1', '0.5', '1', '2', '5', '10'):
            self.step.append_text(value)
        self.step.set_active(1)  # 默认 0.5°
        panel_header.pack_start(self.step, False, False, 0)
        panel_header.pack_start(label('°'), False, False, 0)
        self.fill_button = self._button('填入当前角度', self._fill_current)
        self.zero_fill_button = self._button('填入零位', self._fill_zero)
        panel_header.pack_start(self.fill_button, False, False, 0)
        panel_header.pack_start(self.zero_fill_button, False, False, 0)
        panel.pack_start(panel_header, False, False, 0)

        grid = Gtk.Grid(column_spacing=10, row_spacing=6)
        titles = ('关节 / 槽位', '实际角度', '控制器目标', '行程目标滑块', '编辑目标 °',
                  '软件限位 °', '速度 / 负载', '温度 / 电压', '状态', '点动')
        for i, title in enumerate(titles):
            grid.attach(label(title, 'column'), i, 0, 1, 1)
        for i, name in enumerate(NAMES):
            name_widget = label(f'{i + 1:02d}  {name}')
            actual, desired = label('—', 'numeric'), label('—')
            adj = Gtk.Adjustment(value=0.0, lower=-180.0, upper=180.0,
                                 step_increment=0.1, page_increment=1.0, page_size=0.0)
            slider = Gtk.Scale(orientation=Gtk.Orientation.HORIZONTAL, adjustment=adj)
            slider.set_draw_value(False)
            slider.set_size_request(130, -1)
            slider.connect('value-changed', self._on_slider_changed, i)
            entry = Gtk.Entry()
            entry.set_width_chars(8)
            entry.set_alignment(1)
            entry.set_placeholder_text('等待反馈')
            entry.connect('changed', self._on_entry_changed, i)
            limits = label('—', 'subtitle')
            dynamics = label('—', 'mono-sub')
            sensor = label('—')
            status = label('—')
            jog = row(4)
            minus = self._button('−', lambda _, index=i: self._jog(index, -1))
            plus = self._button('+', lambda _, index=i: self._jog(index, 1))
            jog.pack_start(minus, False, False, 0)
            jog.pack_start(plus, False, False, 0)
            widgets = (name_widget, actual, desired, slider, entry, limits, dynamics, sensor, status, jog)
            for j, widget in enumerate(widgets):
                widget.set_valign(Gtk.Align.CENTER)
                if j in (0, 1, 2, 3, 5, 6, 7, 8):
                    widget.set_hexpand(True)
                grid.attach(widget, j, i + 1, 1, 1)
            self.rows.append(dict(name=name_widget, actual=actual, desired=desired, slider=slider,
                                  adjustment=adj, entry=entry, limits=limits, dynamics=dynamics,
                                  sensor=sensor, status=status, minus=minus, plus=plus))
        panel.pack_start(grid, False, False, 0)
        panel.pack_start(label('六轴采用等时协同插补与动态速度档匹配，多轴同时平顺启停；点动相对当前反馈微调单轴。',
                               'subtitle'), False, False, 0)

        actions = row(8)
        self.enable_button = self._button('使能六轴 · 原位保持', lambda *_: self._request('enable'), 'primary')
        self.send_button = self._button('发送六轴目标', self._send, 'primary')
        self.home_button = self._button('回标定零位 (0°)', self._go_home)
        self.stop_button = self._button('停止 / 保持  Esc', lambda *_: self._request('stop'), 'hold')
        self.clear_button = self._button('清除故障', lambda *_: self._request('clear'))
        self.release_button = self._button('释放六轴扭矩…', self._release)
        self.config_button = self._button('参数与调速…', self._open_config)
        for button in (self.enable_button, self.send_button, self.home_button, self.stop_button,
                       self.clear_button, self.release_button, self.config_button):
            actions.pack_start(button, False, False, 0)

        actions.pack_end(self._button('张开 100%', lambda *_: self._gripper_ratio(1.0)), False, False, 0)
        actions.pack_end(self._button('半开 50%', lambda *_: self._gripper_ratio(0.5)), False, False, 0)
        actions.pack_end(self._button('闭合 0%', lambda *_: self._gripper_ratio(0.0)), False, False, 0)
        self.gripper_buttons = [child for child in actions.get_children()
                                if child not in (self.enable_button, self.send_button, self.home_button,
                                                 self.stop_button, self.clear_button,
                                                 self.release_button, self.config_button)]
        actions.pack_end(label('夹爪快捷:', 'subtitle'), False, False, 2)
        panel.pack_start(actions, False, False, 0)

        self.notice = label('连接后先检查反馈，再显式使能。使能会让全部六个执行器持位。', 'subtitle')
        self.notice.set_line_wrap(True)
        panel.pack_start(self.notice, False, False, 0)
        root.pack_start(panel, False, False, 0)

        teach_card = styled(column(8), 'card')
        teach_top = row(8)
        teach_top.pack_start(label('姿态示教与关键帧序列', 'section'), False, False, 0)
        teach_top.pack_start(label('（释放扭矩后可手动牵引机械臂摆姿并点击“记录实测姿态”）', 'subtitle'),
                             True, True, 0)
        self.import_poses_button = self._button('导入姿态…', self._import_poses)
        self.export_poses_button = self._button('导出姿态…', self._export_poses)
        teach_top.pack_start(self.import_poses_button, False, False, 0)
        teach_top.pack_start(self.export_poses_button, False, False, 0)
        teach_card.pack_start(teach_top, False, False, 0)

        teach_bar = row(8)
        self.pose_name = Gtk.Entry()
        self.pose_name.set_width_chars(12)
        self.pose_name.set_text('姿态 1')
        teach_bar.pack_start(self.pose_name, False, False, 0)
        self.capture_actual_button = self._button('记录实测姿态', self._capture_actual_pose)
        self.capture_edited_button = self._button('保存编辑框姿态', self._capture_edited_pose)
        teach_bar.pack_start(self.capture_actual_button, False, False, 0)
        teach_bar.pack_start(self.capture_edited_button, False, False, 0)
        self.pose_combo = Gtk.ComboBoxText()
        self.pose_combo.set_hexpand(True)
        teach_bar.pack_start(self.pose_combo, True, True, 0)
        self.load_pose_button = self._button('载入编辑框', self._load_selected_pose)
        self.goto_pose_button = self._button('前往该姿态', self._goto_selected_pose, 'primary')
        self.delete_pose_button = self._button('删除', self._delete_selected_pose)
        teach_bar.pack_start(self.load_pose_button, False, False, 0)
        teach_bar.pack_start(self.goto_pose_button, False, False, 0)
        teach_bar.pack_start(self.delete_pose_button, False, False, 0)
        teach_bar.pack_start(label('停顿(s)'), False, False, 0)
        self.dwell_combo = Gtk.ComboBoxText()
        for value in ('0.2', '0.5', '1.0', '2.0'):
            self.dwell_combo.append_text(value)
        self.dwell_combo.set_active(1)
        teach_bar.pack_start(self.dwell_combo, False, False, 0)
        self.run_sequence_button = self._button('顺序执行全部', self._run_pose_sequence, 'primary')
        teach_bar.pack_start(self.run_sequence_button, False, False, 0)
        teach_card.pack_start(teach_bar, False, False, 0)
        root.pack_start(teach_card, False, False, 0)

        logs = styled(column(8), 'card')
        log_header = row()
        log_header.pack_start(label('运行记录', 'section'), True, True, 0)
        self.export_button = self._button('导出状态与日志', self._export)
        log_header.pack_start(self.export_button, False, False, 0)
        logs.pack_start(log_header, False, False, 0)
        scroll = Gtk.ScrolledWindow()
        scroll.set_policy(Gtk.PolicyType.AUTOMATIC, Gtk.PolicyType.AUTOMATIC)
        scroll.set_min_content_height(70)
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

    def _set_badge_style(self, variant=None):
        ctx = self.badge.get_style_context()
        for cls in ('badge-ready', 'badge-active', 'badge-hold', 'badge-fault'):
            ctx.remove_class(cls)
        if variant:
            ctx.add_class(variant)

    def _set_status_style(self, widget, variant=None):
        ctx = widget.get_style_context()
        for cls in ('status-ok', 'status-warn', 'status-err'):
            ctx.remove_class(cls)
        if variant:
            ctx.add_class(variant)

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

    def _on_entry_changed(self, entry, index):
        entry.get_style_context().remove_class('invalid')
        if self._syncing_widgets:
            return
        try:
            val = float(entry.get_text())
        except ValueError:
            return
        if not math.isfinite(val):
            return
        adj = self.rows[index]['adjustment']
        clamped = min(max(val, adj.get_lower()), adj.get_upper())
        self._syncing_widgets = True
        try:
            adj.set_value(clamped)
        finally:
            self._syncing_widgets = False

    def _on_slider_changed(self, slider, index):
        if self._syncing_widgets:
            return
        val = slider.get_value()
        self._syncing_widgets = True
        try:
            self.rows[index]['entry'].set_text(f'{val:.3f}')
            self.rows[index]['entry'].get_style_context().remove_class('invalid')
        finally:
            self._syncing_widgets = False
        if (self.live_follow.get_active() and self.connected and self.state and
                self.state.get('mode') == 'ACTIVE' and self.state.get('fault') == 'NONE'):
            try:
                values = self._read_edited_targets(mark_invalid=False)
                self.worker.submit_stream(values)
            except ValueError:
                pass

    def _read_edited_targets(self, mark_invalid=True):
        if not self.config:
            raise ValueError('尚未读取控制器配置')
        values = []
        for item in self.rows:
            try:
                values.append(float(item['entry'].get_text()))
            except ValueError:
                if mark_invalid:
                    styled(item['entry'], 'invalid')
                raise ValueError('请填写六个有效的目标角度')
        config = Configuration(self.config['heartbeat_ms'],
                               [JointConfig(**j) for j in self.config['joints']])
        return validate_targets(values, config)

    def _jog(self, index, sign):
        self._request('jog', index=index, delta=sign * float(self.step.get_active_text()))

    def _send(self, *_):
        try:
            values = self._read_edited_targets(mark_invalid=True)
        except (ValueError, TypeError) as exc:
            self._log(str(exc), error=True)
            return
        self._request('targets', values=values)

    def _go_home(self, *_):
        if not self.config:
            return
        zeros = [0.0] * 6
        try:
            cfg = Configuration(self.config['heartbeat_ms'],
                                [JointConfig(**j) for j in self.config['joints']])
            validate_targets(zeros, cfg)
        except ValueError as exc:
            self._log(f'零位超出当前软件限位：{exc}', error=True)
            return
        self._set_targets(zeros)
        self._request('targets', values=zeros)

    def _gripper_ratio(self, ratio):
        if not self.config:
            return
        j5 = self.config['joints'][5]
        low = j5['min_mdeg'] / 1000.0
        high = j5['max_mdeg'] / 1000.0
        # Keep a tiny 0.05° quantization cushion inside software limits
        span = max(0.0, (high - low) - 0.1)
        angle = round(low + 0.05 + span * ratio, 3) if high - low > 0.2 else round((low + high) / 2, 3)
        self._syncing_widgets = True
        try:
            self.rows[5]['entry'].set_text(f'{angle:.3f}')
            self.rows[5]['adjustment'].set_value(angle)
        finally:
            self._syncing_widgets = False
        if self.state and self.state.get('mode') == 'ACTIVE' and self.state.get('fault') == 'NONE':
            values = [j['desired_deg'] for j in self.state['joints']]
            values[5] = angle
            self._request('targets', values=values)
        else:
            self._log(f'夹爪目标已设为 {angle:.2f}°（使能后点击可立即动作）。')

    def _fill_current(self, *_):
        if self.state and fresh_state(self.state):
            self._set_targets([j['angle_deg'] for j in self.state['joints']])
            self._log('已把当前角度填入编辑框；尚未发送。')

    def _fill_zero(self, *_):
        if not self.config:
            return
        zeros = [min(max(0.0, j['min_mdeg'] / 1000.0), j['max_mdeg'] / 1000.0)
                 for j in self.config['joints']]
        self._set_targets(zeros)
        self._log('已把标定零位填入编辑框；尚未发送。')

    def _set_targets(self, values):
        self._syncing_widgets = True
        try:
            for item, value in zip(self.rows, values):
                item['entry'].set_text(f'{value:.3f}')
                item['entry'].get_style_context().remove_class('invalid')
                adj = item['adjustment']
                adj.set_value(min(max(value, adj.get_lower()), adj.get_upper()))
        finally:
            self._syncing_widgets = False

    def _apply_config_widgets(self, config_dict):
        self.config = config_dict
        self._syncing_widgets = True
        try:
            for i, (item, joint) in enumerate(zip(self.rows, self.config['joints'])):
                low = joint['min_mdeg'] / 1000.0
                high = joint['max_mdeg'] / 1000.0
                item['name'].set_text(f'{i + 1:02d}  {NAMES[i]}')
                item['name'].set_tooltip_text(f'配置中的物理舵机 ID：{joint["id"]}')
                item['limits'].set_text(f'{low:.2f} ～ {high:.2f}')
                item['limits'].set_tooltip_text(
                    f'协同坡度上限 {joint["rate_mdeg_s"] / 1000:.1f}°/s\n'
                    f'舵机速度档 {joint["speed"]} · 加速度 {joint["acceleration"]}')
                adj = item['adjustment']
                adj.set_lower(low)
                adj.set_upper(high)
                try:
                    cur = float(item['entry'].get_text())
                    adj.set_value(min(max(cur, low), high))
                except ValueError:
                    adj.set_value(min(max(0.0, low), high))
        finally:
            self._syncing_widgets = False

    def _open_config(self, *_):
        if not self.config:
            return
        can_apply = bool(
            self.connected and self.state and fresh_state(self.state) and
            self.state['torque_mask'] == 0 and self.state['mode'] != 'ACTIVE' and not self.busy)
        dialog = ConfigDialog(self, self.config, can_apply)
        while True:
            response = dialog.run()
            if response not in (101, 102):
                break
            try:
                new_cfg = dialog.build_config_dict()
            except ValueError as exc:
                dialog.msg.set_text(f'校验未通过：{exc}')
                styled(dialog.msg, 'warning')
                continue
            dialog.destroy()
            self._request('apply_config', config=new_cfg, save=(response == 102))
            return
        dialog.destroy()

    def _refresh_pose_combo(self, active_index=None):
        prev = self.pose_combo.get_active() if active_index is None else active_index
        self.pose_combo.remove_all()
        for i, pose in enumerate(self.poses):
            summary = ', '.join(f'{a:.1f}°' for a in pose['angles'])
            self.pose_combo.append_text(f'{i + 1:02d}  {pose["name"]}  [{summary}]')
        if self.poses:
            idx = min(max(0, prev if prev >= 0 else 0), len(self.poses) - 1)
            self.pose_combo.set_active(idx)

    def _append_pose(self, name, angles):
        clean_name = name.strip() or f'姿态 {len(self.poses) + 1}'
        self.poses.append(dict(name=clean_name, angles=[round(float(v), 3) for v in angles]))
        self._refresh_pose_combo(len(self.poses) - 1)
        self.pose_name.set_text(f'姿态 {len(self.poses) + 1}')
        self._controls()

    def _capture_actual_pose(self, *_):
        if not (self.state and fresh_state(self.state) and self.config):
            self._log('需要六轴有效、新鲜的位置反馈才能记录实测姿态。', error=True)
            return
        angles = [j['angle_deg'] for j in self.state['joints']]
        try:
            cfg = Configuration(self.config['heartbeat_ms'],
                                [JointConfig(**j) for j in self.config['joints']])
            validate_targets(angles, cfg)
        except ValueError as exc:
            self._log(f'当前实测姿态超出软件限位，无法存为目标姿态：{exc}', error=True)
            return
        self._append_pose(self.pose_name.get_text(), angles)
        self._log(f'已记录实测姿态「{self.poses[-1]["name"]}」。')

    def _capture_edited_pose(self, *_):
        try:
            angles = self._read_edited_targets(mark_invalid=True)
        except ValueError as exc:
            self._log(str(exc), error=True)
            return
        self._append_pose(self.pose_name.get_text(), angles)
        self._log(f'已保存编辑框姿态「{self.poses[-1]["name"]}」。')

    def _load_selected_pose(self, *_):
        idx = self.pose_combo.get_active()
        if 0 <= idx < len(self.poses):
            pose = self.poses[idx]
            self._set_targets(pose['angles'])
            self._log(f'已将「{pose["name"]}」载入编辑框；尚未发送。')

    def _goto_selected_pose(self, *_):
        idx = self.pose_combo.get_active()
        if 0 <= idx < len(self.poses):
            pose = self.poses[idx]
            self._set_targets(pose['angles'])
            self._request('targets', values=pose['angles'])

    def _delete_selected_pose(self, *_):
        idx = self.pose_combo.get_active()
        if 0 <= idx < len(self.poses):
            removed = self.poses.pop(idx)
            self._refresh_pose_combo(max(0, idx - 1))
            self._log(f'已删除预设姿态「{removed["name"]}」。')
            self._controls()

    def _run_pose_sequence(self, *_):
        if not self.poses:
            return
        dwell = float(self.dwell_combo.get_active_text())
        self._request('sequence', waypoints=copy.deepcopy(self.poses), dwell=dwell)

    def _export_poses(self, *_):
        if not self.poses:
            return
        dlg = Gtk.FileChooserDialog(title='导出预设姿态序列', transient_for=self,
                                    action=Gtk.FileChooserAction.SAVE)
        dlg.add_buttons('取消', Gtk.ResponseType.CANCEL, '保存', Gtk.ResponseType.OK)
        dlg.set_do_overwrite_confirmation(True)
        dlg.set_current_name('mimic-arm-poses.json')
        if dlg.run() == Gtk.ResponseType.OK:
            try:
                Path(dlg.get_filename()).write_text(
                    json.dumps(dict(version=1, poses=self.poses), ensure_ascii=False, indent=2),
                    encoding='utf-8')
                self._log(f'已导出 {len(self.poses)} 个姿态到文件。')
            except OSError as exc:
                self._log(f'导出姿态失败：{exc}', error=True)
        dlg.destroy()

    def _import_poses(self, *_):
        dlg = Gtk.FileChooserDialog(title='导入预设姿态序列', transient_for=self,
                                    action=Gtk.FileChooserAction.OPEN)
        dlg.add_buttons('取消', Gtk.ResponseType.CANCEL, '打开', Gtk.ResponseType.OK)
        if dlg.run() == Gtk.ResponseType.OK:
            try:
                raw = json.loads(Path(dlg.get_filename()).read_text(encoding='utf-8'))
                items = raw['poses'] if isinstance(raw, dict) and 'poses' in raw else raw
                loaded = []
                for i, item in enumerate(items):
                    angles = [float(v) for v in item['angles']]
                    if len(angles) != 6 or any(not math.isfinite(v) for v in angles):
                        raise ValueError(f'第 {i + 1} 条姿态角度不合法')
                    loaded.append(dict(name=str(item.get('name', f'姿态 {i + 1}')), angles=angles))
                if not loaded:
                    raise ValueError('文件中没有可用姿态')
                self.poses = loaded
                self._refresh_pose_combo(0)
                self.pose_name.set_text(f'姿态 {len(self.poses) + 1}')
                self._log(f'已导入 {len(self.poses)} 个预设姿态。')
                self._controls()
            except Exception as exc:
                self._log(f'导入姿态失败：{exc}', error=True)
        dlg.destroy()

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
                            poses=self.poses,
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
        if state['mode'] != 'ACTIVE' and self.live_follow.get_active():
            self.live_follow.set_active(False)
        self.metrics['mode'].set_text(MODES.get(state['mode'], state['mode']))
        self.metrics['online'].set_text(f'{bin(state["online_mask"]).count("1")} / 6')
        self.metrics['torque'].set_text(f'{bin(state["torque_mask"]).count("1")} / 6')
        self.metrics['reached'].set_text(
            f'{bin(state["reached_mask"]).count("1")} / 6' if state['mode'] == 'ACTIVE' else '—')
        self.metrics['age'].set_text(f'{max(j["sample_age_ms"] for j in state["joints"])} ms')
        self.metrics['overruns'].set_text(str(state['overruns']))
        for item, joint in zip(self.rows, state['joints']):
            angle = joint['angle_deg']
            item['actual'].set_text('—' if angle is None else f'{angle:.2f}°')
            item['desired'].set_text(
                f'{joint["desired_deg"]:.2f}°' if state['mode'] in ('ACTIVE', 'HOLD') else '—')
            load_pct = joint.get('load_pct', round(joint['load_raw'] / 10, 1))
            item['dynamics'].set_text(
                f'{joint["speed_rpm"]:+.1f} RPM / {abs(load_pct):.1f}%' if joint['valid'] else '—')
            item['sensor'].set_text(
                f'{joint["temperature"]} °C / {joint["voltage"]:.1f} V' if joint['valid'] else '—')
            alarm_names = decode_servo_error(joint['error'])
            if joint['error']:
                status = f'报警 0x{joint["error"]:02X}'
                self._set_status_style(item['status'], 'status-err')
            elif not joint['valid'] or joint['sample_age_ms'] > 200:
                status = '离线 / 过期'
                self._set_status_style(item['status'], 'status-warn')
            elif joint['torque'] == 0:
                status = '扭矩关闭'
                self._set_status_style(item['status'], None)
            elif joint['reached']:
                status = '到位'
                self._set_status_style(item['status'], 'status-ok')
            else:
                status = '持位 / 跟随'
                self._set_status_style(item['status'], None)
            item['status'].set_text(status)
            alarm_line = f'\n硬件报警：{"、".join(alarm_names)}' if alarm_names else ''
            item['status'].set_tooltip_text(alarm_line.strip() or None)
            item['actual'].set_tooltip_text(
                f'物理 ID {joint["id"]} · 原始位置 {joint["position"]}\n'
                f'反馈年龄 {joint["sample_age_ms"]} ms · '
                f'速度 {joint["speed_rpm"]:.2f} RPM · 原始负载 {joint["load_raw"]}{alarm_line}')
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
        pending = self.worker.is_busy()
        busy = self.busy or pending or self.closing
        live = self.connected and self.state is not None and time.monotonic() - self.received <= 0.8
        fresh = live and fresh_state(self.state)
        healthy = fresh and self.state['fault'] == 'NONE'
        active = healthy and self.state['mode'] == 'ACTIVE'
        has_poses = len(self.poses) > 0
        self.connect_button.set_sensitive(not self.connected and not busy)
        self.disconnect_button.set_sensitive(self.connected and not self.closing)
        self.simulate.set_sensitive(not self.connected and not busy)
        for widget in (self.port, self.baud, self.refresh):
            widget.set_sensitive(not self.connected and not busy and not self.simulate.get_active())
        self.enable_button.set_sensitive(bool(healthy and not active and not busy))
        self.send_button.set_sensitive(bool(active and not busy))
        self.home_button.set_sensitive(bool(active and not busy))
        self.stop_button.set_sensitive(self.connected and not self.closing)
        self.release_button.set_sensitive(self.connected and not busy)
        self.config_button.set_sensitive(bool(self.connected and self.config and not busy))
        self.clear_button.set_sensitive(bool(
            live and self.state['fault'] != 'NONE' and self.state['online_mask'] == 63 and not busy))
        self.fill_button.set_sensitive(bool(fresh and not busy))
        self.zero_fill_button.set_sensitive(bool(self.connected and self.config and not busy))
        self.live_follow.set_sensitive(bool(active and not busy))
        self.step.set_sensitive(bool(active and not busy))
        for btn in self.gripper_buttons:
            btn.set_sensitive(bool(healthy and not busy))
        for item in self.rows:
            item['entry'].set_sensitive(bool(healthy and not busy))
            item['slider'].set_sensitive(bool(healthy and not busy))
            item['minus'].set_sensitive(bool(active and not busy))
            item['plus'].set_sensitive(bool(active and not busy))
        self.capture_actual_button.set_sensitive(bool(fresh and not busy))
        self.capture_edited_button.set_sensitive(bool(healthy and not busy))
        self.pose_combo.set_sensitive(bool(has_poses and not busy))
        self.load_pose_button.set_sensitive(bool(has_poses and self.connected and not busy))
        self.goto_pose_button.set_sensitive(bool(has_poses and active and not busy))
        self.delete_pose_button.set_sensitive(bool(has_poses and not busy))
        self.dwell_combo.set_sensitive(bool(has_poses and not busy))
        self.run_sequence_button.set_sensitive(bool(has_poses and active and not busy))
        self.export_poses_button.set_sensitive(bool(has_poses and not busy))
        self.import_poses_button.set_sensitive(not busy)

        if self.connected:
            prefix = '仿真' if self.simulate.get_active() else '实机'
            if not live:
                self.badge.set_text(f'{prefix} · 通信等待')
                self._set_badge_style('badge-hold')
            else:
                mode = self.state['mode']
                self.badge.set_text(f'{prefix} · {MODES.get(mode, mode)}')
                style_map = {'ACTIVE': 'badge-active', 'HOLD': 'badge-hold',
                             'FAULT': 'badge-fault', 'READY': 'badge-ready',
                             'DISABLED': 'badge-ready'}
                self._set_badge_style(style_map.get(mode))
        else:
            self._set_badge_style(None)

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
                self.seeded = False
                self.last_fault = None
                self.live_follow.set_active(False)
                self._apply_config_widgets(event['config'])
                self._log(f'{"仿真" if event["simulate"] else "实机"}连接成功：{event["port"]}；未自动使能。')
            elif kind == 'config':
                self._apply_config_widgets(event['config'])
            elif kind == 'disconnected':
                self.connected = False
                self.state = None
                self.received = 0
                self.seeded = False
                self.live_follow.set_active(False)
                self.badge.set_text('未连接')
                self._set_badge_style(None)
                for metric in self.metrics.values():
                    metric.set_text('—')
                self._syncing_widgets = True
                try:
                    for item in self.rows:
                        for key in ('actual', 'desired', 'dynamics', 'sensor', 'status'):
                            item[key].set_text('—')
                        self._set_status_style(item['status'], None)
                        item['entry'].set_text('')
                        item['entry'].get_style_context().remove_class('invalid')
                        item['adjustment'].set_value(
                            min(max(0.0, item['adjustment'].get_lower()), item['adjustment'].get_upper()))
                finally:
                    self._syncing_widgets = False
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
