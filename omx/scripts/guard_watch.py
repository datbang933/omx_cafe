#!/usr/bin/env python3
"""Show where the followers are and the gap between them, to check configs/guard.yaml.

Runs inside the robot container while no robot program is running.
Sends only DYNAMIXEL READ instructions. Never writes to a motor.
"""
import argparse
import itertools
import os
import sys
import time

import numpy as np
import yaml

REPO = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))
sys.path.insert(0, os.path.join(REPO, 'omx_collision_guard'))
sys.path.insert(0, os.path.join(REPO, 'scripts'))

from identify_boards import FOLLOWER_IDS, positions  # noqa: E402
from omx_collision_guard.distance import clearance  # noqa: E402
from omx_collision_guard.layout import load  # noqa: E402

END_EFFECTOR = (5, (0.09193, -0.0016, 0.0))   # link5 frame, as in the upstream URDF
PERIOD = 0.2


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--sets-file', default=os.path.join(REPO, 'configs', 'sets.yaml'))
    parser.add_argument('--guard-file', default=os.path.join(REPO, 'configs', 'guard.yaml'))
    parser.add_argument('names', nargs='*')
    args = parser.parse_args()

    if not os.path.isfile(args.sets_file):
        sys.exit(f'{args.sets_file} 이 없습니다. ./omx ports 를 먼저 실행하세요.')
    with open(args.sets_file, encoding='utf-8') as f:
        sets = (yaml.safe_load(f) or {}).get('sets') or {}
    with open(args.guard_file, encoding='utf-8') as f:
        in_guard = list(((yaml.safe_load(f) or {}).get('sets') or {}))
    names = args.names or [n for n in in_guard if n in sets]
    unknown = [n for n in names if n not in sets]
    if unknown or len(names) < 2:
        sys.exit(f'configs/sets.yaml 과 configs/guard.yaml 에 함께 있는 세트가 두 개 이상 필요합니다. '
                 f'sets.yaml: {" ".join(sets)}, guard.yaml: {" ".join(in_guard)}')
    try:
        layout = load(args.guard_file, names)
    except ValueError as error:
        sys.exit(str(error))

    print('팔로워를 손으로 움직이면 아래 값이 바뀝니다. 그리퍼끼리 맞대면 간격이 0 mm 가까이 나와야 합니다.')
    print(f'명령 거부 기준 {layout.clearance * 1000:.0f} mm, 멈춤 기준 {layout.stop_clearance * 1000:.0f} mm. '
          '끝내려면 Ctrl + C.\n')
    shown = 0
    try:
        while True:
            lines, q = [], {}
            for name in names:
                port = sets[name]['follower_port']
                if not os.path.exists(port):
                    lines.append(f'{name}: 보드가 보이지 않습니다. USB 케이블을 확인하세요.')
                    continue
                read = positions(port, FOLLOWER_IDS)
                if len(read) < len(FOLLOWER_IDS):
                    lines.append(f'{name}: 모터 {len(FOLLOWER_IDS) - len(read)}개가 응답하지 않습니다. '
                                 '12 V 전원을 확인하세요.')
                    continue
                q[name] = np.array([read[i] for i in FOLLOWER_IDS])
                arm = layout.arms[name]
                tip = arm.point(q[name], *END_EFFECTOR) * 1000
                lines.append(
                    f'{name}: 팔 방향 {arm.heading_deg(q[name]):+4.0f}°, '
                    f'그리퍼 끝 x {tip[0]:4.0f}, y {tip[1]:4.0f}, z {tip[2]:4.0f} mm')
            for a, b in itertools.combinations(q, 2):
                gap, _, mine, theirs = clearance(
                    layout.arms[a], q[a][None], layout.arms[b], q[b][None])
                note = ''
                if gap < layout.stop_clearance:
                    note = '  (멈춤 기준보다 가깝습니다)'
                elif gap < layout.clearance:
                    note = '  (명령 거부 기준보다 가깝습니다)'
                lines.append(f'가장 가까운 곳: {a} {mine} - {b} {theirs}, 간격 {gap * 1000:4.0f} mm{note}')
            if shown:
                sys.stdout.write(f'\033[{shown}F\033[J')
            sys.stdout.write('\n'.join(lines) + '\n')
            sys.stdout.flush()
            shown = len(lines)
            time.sleep(PERIOD)
    except KeyboardInterrupt:
        print()


if __name__ == '__main__':
    main()
