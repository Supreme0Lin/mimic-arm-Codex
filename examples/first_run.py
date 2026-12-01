#!/usr/bin/env python3
"""首次运行：默认只读；--jog --enable 才执行一次小步往返。"""
import argparse
import json
import math
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'host'))
from mimic_arm import ArmClient


def show(label, state):
    print(label, flush=True)
    print(json.dumps(state, ensure_ascii=False, indent=2), flush=True)


def angles_from(state):
    if state['fault'] != 'NONE' or state['online_mask'] != 63:
        raise RuntimeError('六轴必须在线且没有锁存故障；先检查 state，不自动清故障。')
    if any(j['angle_deg'] is None or j['sample_age_ms'] > 200 for j in state['joints']):
        raise RuntimeError('六轴都需要有效且不超过 200 ms 的位置反馈。')
    return [j['angle_deg'] for j in state['joints']]


def target_from(angles, config, slot, delta):
    target = list(angles)
    target[slot] += delta
    for angle, joint in zip(target, config.joints):
        if not joint.min_mdeg <= round(angle * 1000) <= joint.max_mdeg:
            raise RuntimeError('点动目标超出软件限位，停止示例；不要为继续运行而扩大限位。')
    return target


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', required=True)
    parser.add_argument('--jog', action='store_true', help='执行小步运动，然后返回使能后的起点')
    parser.add_argument('--enable', action='store_true', help='明确允许六轴使能持位')
    parser.add_argument('--joint', type=int, choices=range(1, 7), default=5)
    parser.add_argument('--delta', type=float, default=0.5, help='角度增量，首次示例限制为绝对值不超过 1 度')
    args = parser.parse_args()
    if args.jog and not args.enable:
        parser.error('--jog 必须同时给出 --enable；会使能全部六轴。')
    if not math.isfinite(args.delta) or not 0 < abs(args.delta) <= 1:
        parser.error('--delta 必须是非零有限角度，且绝对值不超过 1 度。')
    with ArmClient(args.port) as arm:
        initial = arm.state()
        show('CONNECTED：已收到 ESP32 协议回复。', initial)
        if not args.jog:
            print('READ_ONLY：未请求使能或点动。', flush=True)
            return
        slot = args.joint - 1
        # 使能前先检查，再以使能后的新反馈构造往返目标。
        target_from(angles_from(initial), arm.configuration, slot, args.delta)
        print('ENABLE：六轴持位；随后仅改变所选轴目标。', flush=True)
        arm.enable()
        start = angles_from(arm.state())
        goal = target_from(start, arm.configuration, slot, args.delta)
        print(f'MOVE：槽位 {args.joint}，{start[slot]:.3f}° -> {goal[slot]:.3f}°', flush=True)
        arm.set_targets(goal)
        show('OUTBOUND_REACHED：小步到位。', arm.wait_reached(timeout=10))
        arm.set_targets(start)
        show('RETURN_REACHED：返回起点。', arm.wait_reached(timeout=10))
        arm.stop()
        show('HOLD：往返结束，保留扭矩；尚未释放。', arm.state())


if __name__ == '__main__':
    try:
        main()
    except (OSError, RuntimeError, ValueError, TimeoutError) as exc:
        raise SystemExit(str(exc))
