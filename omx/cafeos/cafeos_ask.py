#!/usr/bin/env python3
"""./omx cafeos status | ice | reset | ready: one command to the running node. No ROS needed."""
from __future__ import annotations

import os
import sys

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))

import cafeos_control as control  # noqa: E402
import cafeos_rules as rules  # noqa: E402


def folders(cfg) -> list[str]:
    base = os.path.join(os.path.expanduser(cfg['state_dir']), '')
    return [d for d, _, files in os.walk(base) if 'lock' in files]


def main(argv) -> int:
    folder = None
    if '--state-dir' in argv:
        i = argv.index('--state-dir')
        folder, argv = argv[i + 1], argv[:i] + argv[i + 2:]
    where = [folder] if folder else folders(rules.load_config())
    running = [d for d in where if (control.ask(d, ['status']) or {}).get('ok')]
    if not running:
        print('CafeOS 연결 노드가 꺼져 있습니다. ./omx cafeos start 로 먼저 켜세요.', file=sys.stderr)
        return 1
    if len(running) > 1:
        print('노드가 여러 개 켜져 있습니다. --state-dir 로 고르세요: ' + ', '.join(running), file=sys.stderr)
        return 1
    if argv[0] == 'ready':
        now = control.ask(running[0], ['status'])
        if '실제 팔' in now['text']:
            print('팔로워가 지금 자리에서 대기 자세로 곧장 움직입니다. 컵과 큐브는 피해 가지 않습니다.\n'
                  '컵을 치우고, 팔이 낮거나 큐브 옆이면 하지 마세요(손으로 받치고 ./omx stop). 12 V 플러그를 손 닿는 곳에.')
            if not sys.stdin.isatty() or input('계속하려면 "움직여" 를 입력하세요: ').strip() != '움직여':
                print('움직이지 않았습니다.')
                return 1
    reply = control.ask(running[0], argv)
    print(reply['text'] if reply else '노드가 답하지 않습니다.', file=sys.stdout if reply and reply['ok'] else sys.stderr)
    return 0 if reply and reply['ok'] else 1


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
