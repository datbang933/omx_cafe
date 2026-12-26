#!/usr/bin/env python3
"""OMX as CafeOS sees it: /cafe/omx/task, /cafe/omx/status (docs/plan I1). Start it with ./omx cafeos start.

Names, message checks and the task server are those of the shared package cafe_common
(https://github.com/cafeOS-robotics/cafe_interfaces); nothing of it is copied here. The arm is a pretended one unless
a person starts the node with --real and types the words asked for.

    ADD       ice left? arm ready and out of the way? -> ask for the cup -> photo -> one cube after the other
              -> out of the way -> used = cubes really put in x cube_g
    CLEAR     done when the arm is out of the way. Nothing moves between two tasks, so it stays there.
    BRING, DECORATE   UNSUPPORTED_TASK
A cancelled ADD stops after the cube under way: the hand is never left holding one over the cup.
"""
from __future__ import annotations

import argparse
import os
import signal
import sys
import threading
import time

HERE = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, HERE)

import cafeos_control as control  # noqa: E402
import cafeos_rules as rules  # noqa: E402
from cafeos_arm import FakeArm, RealArm  # noqa: E402
from cafeos_rules import Refused  # noqa: E402
from cafeos_store import History, Store  # noqa: E402

import rclpy  # noqa: E402
from cafe_common import names  # noqa: E402
from cafe_common.errors import TaskFailed  # noqa: E402
from cafe_common.task_server import TaskServerNode  # noqa: E402
from rclpy.executors import MultiThreadedExecutor  # noqa: E402

CONFIRM = '팔이 움직여도 됩니다'
OTHER_NODE_WAIT_S = 2.0


class OmxNode(TaskServerNode):

    def __init__(self, arm, store: Store, cfg: dict):
        super().__init__('omx', names.OMX_TASK, names.OMX_STATUS, names.OMX_TASKS, names.OMX)
        self.arm, self.store, self.cfg = arm, store, cfg
        self.stopping = threading.Event()
        # Parts of TaskServerNode without a public way in: the finished tasks and the error outlive a restart.
        self._history = History(store, self.get_logger().error)
        if store.error:
            self._state, self._task_id, self._error = names.ERROR, store.error['task_id'], store.error['code']
        self._publish()

    # ---------- tasks

    def execute_task(self, goal, feedback, cancelled):
        try:
            self.store.start(goal['task_id'], goal)
        except OSError as exc:
            raise TaskFailed(rules.RECORD_FAILED, f'작업을 기록하지 못해 시작하지 않았습니다: {exc}') from None

        def stop():
            return cancelled() or self.stopping.is_set()
        self._running = (goal, stop, 0)          # request() looks at this one
        try:
            if goal['task'] == names.ADD:
                return self._add(goal, feedback, stop)
            if goal['task'] == names.CLEAR:
                if goal['item'] != names.CUP:
                    raise Refused(rules.UNSUPPORTED_TASK, f'CLEAR 는 {names.CUP} 만 합니다: {goal["item"]}')
                self._out_of_the_way()
                return {}
            raise Refused(rules.UNSUPPORTED_TASK, f'OMX 는 {goal["task"]} 를 하지 않습니다')
        except Refused as exc:
            raise TaskFailed(exc.code, exc.detail) from None

    def _out_of_the_way(self) -> None:
        if self.arm.is_clear():
            return
        if not self.arm.moves_alone_to_clear:
            raise Refused(rules.ARM_NOT_CLEAR, '팔이 대기 자세가 아닙니다. 사람이 보고 ./omx cafeos ready 로 비키세요')
        self.arm.move_clear()
        if not self.arm.is_clear():
            raise Refused(rules.ARM_NOT_CLEAR, '비키지 못했습니다')

    def _add(self, goal, feedback, stop) -> dict:
        ice, store = self.cfg['ice'], self.store
        n = rules.cubes_for(goal['steps'], ice)
        if not store.ice['sure']:
            raise Refused(rules.ICE_UNKNOWN, '남은 얼음을 모릅니다. 다시 쌓고 ./omx cafeos ice <더미 수> <단>')
        if store.cubes < n:
            raise Refused(rules.ICE_EMPTY, f'큐브 {n}개가 필요한데 {store.cubes}개 남았습니다')
        self.arm.check()
        self._out_of_the_way()                   # before the other arm comes with the cup
        self.request(names.ARM, names.BRING, names.CUP, goal['location'], self.cfg['real']['bring_timeout_s'])
        self.arm.look(store.ice, n)
        placed = 0
        try:
            for i in range(n):
                if stop():
                    raise Refused(rules.CANCELLED, '')
                feedback(i + 1, n)
                before = dict(store.ice)
                store.set_ice(before['piles'], before['fresh'], sure=False)      # should the power go now
                taken = self.arm.take(before)
                placed += taken.placed
                store.set_ice(taken.piles, taken.fresh, taken.sure)
                if taken.error:
                    raise taken.error
                self.get_logger().info(f'큐브 {placed}/{n} 넣음, 남은 얼음 {store.ice["piles"]}')
            if not self.arm.is_clear():
                raise Refused(rules.ARM_NOT_CLEAR, '넣은 뒤 대기 자세로 돌아오지 못했습니다')
            if stop():
                raise Refused(rules.CANCELLED, '')
        except Exception as exc:                 # whatever happened, say how much is in the cup
            code = exc.code if isinstance(exc, Refused) else 'INTERNAL_ERROR'
            detail = exc.detail if isinstance(exc, Refused) else repr(exc)
            raise Refused(code, f'큐브 {n}개 중 {placed}개({placed * ice["cube_g"]} g) 넣고 멈춤. {detail}'.strip()) from exc
        return {'used': rules.used(placed, ice)}

    # ---------- a person on this PC (cafeos_control)

    def command(self, words) -> dict:
        try:
            return {'ok': True, 'text': self._command(words)}
        except Refused as exc:
            return {'ok': False, 'text': exc.detail or exc.code}

    def _command(self, words) -> str:
        name, *values = words
        if name == 'status':
            return self.describe()
        if name not in ('ice', 'reset', 'ready'):
            raise Refused('usage', f'모르는 명령: {name}')
        with self._lock:                         # no task may start meanwhile
            before = (self._state, self._task_id, self._error)
            if before[0] == names.BUSY:
                raise Refused('busy', f'작업 중에는 바꾸지 않습니다: {before[1]}')
            self._state, self._task_id, self._error = names.BUSY, None, None
        self._publish()
        try:
            if name == 'ice':
                self.store.set_ice(self._piles(values), fresh=True, sure=True)
            elif name == 'ready':
                self.arm.move_clear()
            else:
                if not self.store.ice['sure']:
                    raise Refused('ice', '먼저 남은 얼음을 알려 주세요: 다시 쌓고 ./omx cafeos ice <더미 수> <단>')
                self.arm.check()
                if not self.arm.is_clear():
                    raise Refused('clear', '팔이 대기 자세가 아닙니다. 주위를 보고 ./omx cafeos ready 를 먼저 하세요')
                self.store.clear_error()
                before = (names.IDLE, None, None)
        finally:
            with self._lock:
                self._state, self._task_id, self._error = before
            self._publish()
        return self.describe()

    def _piles(self, values) -> list[int]:
        limit = self.cfg['piles']
        try:
            piles, high = [int(v) for v in values] if len(values) == 2 else (int(values[0]), limit['max_high'])
        except (ValueError, IndexError):
            piles = high = -1
        if len(values) > 2 or not 0 <= piles <= limit['max'] or not 1 <= high <= limit['max_high']:
            raise Refused('usage', f'./omx cafeos ice <더미 수 0~{limit["max"]}> [단 1~{limit["max_high"]}]')
        return [high] * piles

    def describe(self) -> str:
        with self._lock:
            state, task_id, error = self._state, self._task_id, self._error
        ice = self.store.ice
        lines = [f'상태: {state}' + (f' {error}' if error else '') + (f' ({task_id})' if task_id else ''),
                 f'팔: {self.arm.name}',
                 f'남은 얼음: {self.store.cubes}개, 더미 {ice["piles"]}' + ('' if ice['sure'] else ' (확실하지 않음)')]
        if self.store.error and error:
            lines.append(f'까닭: {self.store.error["detail"]}')
        return '\n'.join(lines)

    def busy(self) -> bool:
        with self._lock:
            return self._state == names.BUSY


def other_omx(node) -> bool:
    """Another node already answers for OMX (the pretended one of fake.launch.py, or a second one of ours)."""
    end = time.monotonic() + OTHER_NODE_WAIT_S
    while time.monotonic() < end:
        if node.count_publishers(names.OMX_STATUS) > 1:
            return True
        time.sleep(0.1)
    return False


def confirmed(set_name) -> bool:
    if not sys.stdin.isatty():
        print('실제 팔은 사람이 터미널에서 켤 때만 씁니다.', file=sys.stderr)
        return False
    reach = os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE', 'SUBNET')
    print(f'''
주의: 실제 팔입니다({set_name or "하나뿐인 세트"}).
  - 지금부터 CafeOS 가 보내는 명령만으로 팔로워가 스스로 움직입니다. 움직일 때마다 묻지 않습니다.
  - 명령을 받는 범위: {"이 PC 안" if reach == "LOCALHOST" else "같은 네트워크 전체"}, ROS_DOMAIN_ID {os.environ.get("ROS_DOMAIN_ID", "0")}
  - 팔 주변을 비우고, 팔로워의 12 V 플러그를 손이 닿는 곳에 두세요. 급하면 플러그를 뽑습니다.
  - 두산 팔과의 충돌은 이 프로그램이 막지 못합니다.
  - Ctrl + C 한 번: 지금 큐브를 넣고 멈춤. 두 번: 그 자리에서 바로 멈춤(큐브를 쥐고 있을 수 있음).''')
    try:
        return input(f'계속하려면 "{CONFIRM}" 를 그대로 입력하세요: ').strip() == CONFIRM
    except (EOFError, KeyboardInterrupt):
        return False


def folder_of(cfg, real, set_name) -> str:
    return os.path.join(os.path.expanduser(cfg['state_dir']), *(('real', set_name or 'default') if real else ('fake',)))


def parse_args(argv):
    p = argparse.ArgumentParser(prog='./omx cafeos start')
    p.add_argument('--real', action='store_true', help='실제 팔. 확인을 받은 뒤에만 켜진다')
    p.add_argument('--set', help='configs/sets.yaml 의 세트 이름(기본: 하나뿐인 세트)')
    p.add_argument('--config', default=rules.CONFIG)
    p.add_argument('--state-dir', help='기록 폴더(시험용)')
    p.add_argument('--fake-step-sec', type=float, default=1.0, help='가짜 팔이 큐브 하나에 쓰는 시간')
    p.add_argument('--fake-fail', default='', help='가짜 팔의 실패: not_ready, cup, refuse:N, grip:N, stop:N (N번째 큐브)')
    return p.parse_args(argv)


def main(argv=None) -> int:
    args = parse_args(argv)
    cfg = rules.load_config(args.config)
    if args.real and not confirmed(args.set):
        print('켜지 않았습니다.', file=sys.stderr)
        return 1
    arm = RealArm(cfg['real'], args.set) if args.real else FakeArm(args.fake_step_sec, args.fake_fail)
    try:
        arm.check()
        clear = arm.is_clear()
    except Refused as exc:
        if args.real:
            print(f'팔이 준비되지 않아 켜지 않았습니다: {exc.detail}', file=sys.stderr)
            return 1
        clear = True
    folder = args.state_dir or folder_of(cfg, args.real, getattr(arm, 'set_name', None))
    try:
        store = Store(folder)
    except RuntimeError as exc:
        print(exc, file=sys.stderr)
        return 1
    rclpy.init(signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
    node = OmxNode(arm, store, cfg)
    signals = []

    def on_signal(*_):
        signals.append(1)
        node.stopping.set()
        if len(signals) > 1:
            arm.abort()
    signal.signal(signal.SIGINT, on_signal)
    signal.signal(signal.SIGTERM, on_signal)
    server, spin, code, executor = None, None, 0, MultiThreadedExecutor(num_threads=8)
    try:
        if other_omx(node):
            print(f'{names.OMX_STATUS} 를 이미 다른 노드가 내고 있습니다. 가짜 노드는 omx:=false 로 켜세요.', file=sys.stderr)
            return 1
        executor.add_node(node)
        spin = threading.Thread(target=executor.spin, daemon=True)
        spin.start()
        server = control.serve(folder, node.command)
        print(node.describe(), flush=True)
        if not clear:
            print('팔이 대기 자세가 아닙니다. 주위를 보고 ./omx cafeos ready 를 하기 전에는 얼음을 넣지 않습니다.', flush=True)
        if store.broken_lines:
            print(f'기록에서 읽지 못한 줄 {store.broken_lines}개를 건너뛰었습니다.', flush=True)
        node.stopping.wait()
        if node.busy():
            print('지금 큐브를 마치고 멈춥니다. 바로 멈추려면 Ctrl + C 를 한 번 더.', flush=True)
        while node.busy():
            time.sleep(0.1)
        time.sleep(0.5)                          # let the answer go out
    finally:
        if server is not None:
            server.close()
        executor.shutdown(timeout_sec=1.0)
        if spin is not None:
            spin.join(5.0)                       # leaving while it still spins aborts the process (exit code -6)
        node.destroy_node()
        rclpy.try_shutdown()
        store.close()
    return code


if __name__ == '__main__':
    sys.exit(main())
