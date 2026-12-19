#!/usr/bin/env python3
"""Show the joint positions and supply voltage of every leader and follower.

Runs inside the robot container while no robot program is running. Sends only
DYNAMIXEL READ instructions; never writes to a motor. Values are shown as the
motors report them, not folded into one turn.
"""
import argparse
import math
import os
import sys
import time

import yaml

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from identify_boards import open_port, read_register  # noqa: E402

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SETS_FILE = os.path.join(REPO, 'configs', 'sets.yaml')
GUARD_FILE = os.path.join(REPO, 'configs', 'guard.yaml')
JOINTS = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'gripper_joint_1']
IDS = {'leader': list(range(1, 7)), 'follower': list(range(11, 17))}
POSITION = (132, 4)            # Present Position, signed
VOLTAGE = (144, 2)             # Present Input Voltage, 0.1 V
RAD_PER_TICK = 0.0015339807878856412
ZERO_TICK = 2048               # the model file's -pi offset
PERIOD = 0.2

sys.path.insert(0, os.path.join(REPO, 'omx_collision_guard'))
from omx_collision_guard import joint1  # noqa: E402


def to_rad(raw):
    return (raw - ZERO_TICK) * RAD_PER_TICK


class ArmReading:
    """One read of one board."""

    def __init__(self, set_name, role, raw, volts):
        self.set_name = set_name
        self.role = role
        self.raw = raw              # {joint: int or None}
        self.volts = volts          # [V] of the motors that answered

    def q(self):
        return [None if self.raw.get(j) is None else to_rad(self.raw[j]) for j in JOINTS]

    def joint1_verdict(self):
        reason = joint1.check(None if self.raw.get('joint1') is None else to_rad(self.raw['joint1']))
        return 'ok' if reason is None else joint1.REASONS[reason]


def lines(reading, arm=None):
    """Text lines for one arm. arm is the collision guard Arm of a follower, or None."""
    head = f'[{reading.set_name}] {reading.role}'
    volts = f'{min(reading.volts):.1f} V' if reading.volts else '전압 읽기 실패'
    out = [f'{head}  공급 전압 {volts}  1번 관절: {reading.joint1_verdict()}']
    for joint, value in zip(JOINTS, reading.q()):
        raw = reading.raw.get(joint)
        if raw is None:
            out.append(f'    {joint:<16} 응답 없음')
        else:
            out.append(f'    {joint:<16} {raw:>7d}  {value:+8.3f} rad  {math.degrees(value):+8.1f} deg')
    q = reading.q()
    if arm is not None and all(v is not None for v in q[:5]):
        out.append(f'    작업대에서 가리키는 방향 {arm.heading_deg(q[:5] + [0.0]):+.1f} deg')
    return out


def read_arm(port, set_name, role):
    fd = open_port(port)
    try:
        raw, volts = {}, []
        for joint, dxl_id in zip(JOINTS, IDS[role]):
            raw[joint] = read_register(fd, dxl_id, *POSITION)
            v = read_register(fd, dxl_id, *VOLTAGE)
            if v is not None:
                volts.append((v & 0xFFFF) * 0.1)
        return ArmReading(set_name, role, raw, volts)
    finally:
        os.close(fd)


def load_arms(names):
    """Collision guard arms of the followers, or {} without configs/guard.yaml."""
    if not os.path.isfile(GUARD_FILE):
        return {}
    from omx_collision_guard.layout import load
    try:
        return load(GUARD_FILE, names).arms
    except ValueError as error:
        print(f'configs/guard.yaml 을 읽지 못해 방향은 보이지 않습니다: {error}', file=sys.stderr)
        return {}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('sets', nargs='*', help='세트 이름. 생략하면 전부')
    parser.add_argument('--once', action='store_true', help='한 번만 읽고 끝낸다')
    args = parser.parse_args()
    if not os.path.isfile(SETS_FILE):
        sys.exit('configs/sets.yaml 이 없습니다. ./omx ports 를 실행하세요.')
    with open(SETS_FILE, encoding='utf-8') as f:
        sets = (yaml.safe_load(f) or {}).get('sets') or {}
    names = args.sets or list(sets)
    unknown = [n for n in names if n not in sets]
    if unknown or not names:
        sys.exit(f'모르는 세트: {" ".join(unknown) or "(없음)"}. 세트: {" ".join(sets)}')
    arms = load_arms(names)
    boards = [(n, role, sets[n][f'{role}_port']) for n in names for role in ('leader', 'follower')]
    missing = [port for _, _, port in boards if not os.path.exists(port)]
    if missing:
        sys.exit('보드가 보이지 않습니다: ' + ', '.join(os.path.basename(p) for p in missing))
    try:
        while True:
            text = []
            for name, role, port in boards:
                text += lines(read_arm(port, name, role), arms.get(name) if role == 'follower' else None)
            if not args.once:
                text = ['\x1b[H\x1b[2J./omx joints  (읽기만 합니다. 끝내려면 Ctrl + C)'] + text
            print('\n'.join(text), flush=True)
            if args.once:
                return
            time.sleep(PERIOD)
    except KeyboardInterrupt:
        print()


if __name__ == '__main__':
    main()
