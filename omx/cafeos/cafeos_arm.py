"""The arm behind the CafeOS node: a pretended one, and the real one through ./omx.

look() and take() get the ice of cafeos_store ({'piles', 'fresh', 'sure'}). take() puts exactly ONE cube into the
cup and comes back to the waiting pose: between two cubes the hand is empty and out of the way, so that is where
the node stops when it is cancelled.
"""
from __future__ import annotations

import json
import os
import re
import signal
import subprocess
import threading
import time
from dataclasses import dataclass

import cafeos_rules as rules
from cafeos_rules import Refused

OMX = os.path.join(os.path.dirname(os.path.dirname(os.path.realpath(__file__))), 'omx')
ROBOT_DIR = os.environ.get('OMX_ROBOT_DIR') or os.path.expanduser('~/open_manipulator')
TAUGHT = os.path.join(ROBOT_DIR, 'docker', 'workspace', 'omx-data', 'taught')     # $MON_HOST/taught of ./omx
ARM_JOINTS = 5
STOP_WAIT_S = 20.0


@dataclass
class Taken:
    """What became of one take(). piles: the cubes left in each pile. sure: piles is known to be right."""
    placed: int
    piles: list
    sure: bool
    fresh: bool = False
    error: Refused | None = None


class FakeArm:
    """Nothing moves. fail: '' | not_ready | cup | refuse:N | grip:N | stop:N (at the Nth cube of its life)."""

    moves_alone_to_clear = True
    name = '가짜 팔'

    def __init__(self, step_sec=1.0, fail=''):
        self.step_sec, self.fail, self.clear, self.count = step_sec, fail, True, 0
        self.log: list[str] = []
        self._abort = threading.Event()

    def check(self) -> None:
        if self.fail == 'not_ready':
            raise Refused(rules.ARM_NOT_READY, '시험용 실패')

    def is_clear(self) -> bool:
        return self.clear

    def move_clear(self) -> None:
        self.log.append('clear')
        time.sleep(self.step_sec)
        self.clear = True

    def look(self, ice, n) -> None:
        self.log.append('look')
        if self.fail == 'cup':
            raise Refused(rules.CUP_NOT_FOUND, '시험용 실패')

    def take(self, ice) -> Taken:
        self.count += 1
        self.log.append('take')
        piles = list(ice['piles'])
        kind, _, at = self.fail.partition(':')
        if at and int(at) == self.count:
            if kind == 'refuse':
                return Taken(0, piles, True, ice['fresh'], Refused(rules.PICK_REFUSED, '시험용 거부'))
            self.clear = False
            return Taken(0, piles, False, False,
                         Refused(rules.GRIP_FAILED if kind == 'grip' else rules.ARM_STOPPED, '시험용 실패'))
        self.clear = False
        if self._abort.wait(self.step_sec):
            return Taken(0, piles, False, False, Refused(rules.ARM_STOPPED, '중단'))
        self.clear = True
        piles[-1] -= 1
        return Taken(1, [p for p in piles if p], True)

    def abort(self) -> None:
        self._abort.set()


class RealArm:
    """The follower, through ./omx skill state and ./omx cube pick --piles P|rest --take N --json."""

    # The cup is not in the checks of ./omx skill move_joints, so the way to the waiting pose is never gone
    # because of a message: only by a person (./omx cafeos ready) who has looked at it.
    moves_alone_to_clear = False
    name = '실제 팔'

    def __init__(self, cfg, set_name=None, say=print, omx=OMX, taught=TAUGHT):
        self.cfg, self.set_name, self.say, self.omx, self.taught = cfg, set_name, say, omx, taught
        self._child: subprocess.Popen | None = None

    # ---------- ./omx

    def _run(self, *args, timeout) -> tuple[int, dict | None, str]:
        """(exit code, last JSON line of the output, last lines in words). Never called twice at a time."""
        # Its own session: Ctrl + C in the terminal of the node lets the cube under way be finished.
        child = subprocess.Popen([self.omx, *args], stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
                                 stderr=subprocess.STDOUT, text=True, start_new_session=True)
        self._child = child
        try:
            text, _ = child.communicate(timeout=timeout)
            code = child.returncode
        except subprocess.TimeoutExpired:
            self.abort()
            try:
                text, _ = child.communicate(timeout=STOP_WAIT_S)
            except subprocess.TimeoutExpired:
                child.kill()
                text = ''
            code = -1
        finally:
            self._child = None
        lines = [line for line in text.splitlines() if line.strip()]
        for line in lines:
            if not line.startswith('{'):
                self.say(f'  {line}')
        found = None
        for line in reversed(lines):
            try:
                found = json.loads(line)
            except ValueError:
                continue
            if isinstance(found, dict):
                break
            found = None
        return code, found, ' / '.join(line.strip() for line in lines[-2:] if not line.startswith('{'))

    def abort(self) -> None:
        """Stop at once. The arm keeps its force where it is, maybe with a cube in the hand."""
        child = self._child
        if child is not None:
            try:
                os.killpg(child.pid, signal.SIGINT)
            except ProcessLookupError:
                pass

    def _set(self) -> list[str]:
        return ['--set', self.set_name] if self.set_name else []

    # ---------- where the arm is

    def _state(self) -> dict:
        code, state, words = self._run('skill', 'state', *self._set(), timeout=self.cfg['check_timeout_s'])
        if code != 0 or not state or not state.get('ok'):
            detail = ((state or {}).get('error') or {}).get('detail') or words or f'종료 코드 {code}'
            raise Refused(rules.ARM_NOT_READY, detail)
        self.set_name = state['set']
        return state

    def check(self) -> None:
        state = self._state()
        problem = state.get('gate_problem') or (
            state.get('other_sources') and f'다른 프로그램이 팔에 명령을 보내고 있습니다: {state["other_sources"]}')
        if problem:
            raise Refused(rules.ARM_NOT_READY, problem)

    def _clear_pose(self) -> dict:
        path = os.path.join(self.taught, f'{self.set_name}.cube.json')
        try:
            with open(path, encoding='utf-8') as f:
                return json.load(f)['clear']
        except (OSError, ValueError, KeyError) as exc:
            raise Refused(rules.ARM_NOT_READY, f'대기 자세를 읽지 못했습니다({exc}). ./omx cube teach 1') from None

    def is_clear(self) -> bool:
        q = self._state()['q'][:ARM_JOINTS]
        pose = self._clear_pose()['measured'][:ARM_JOINTS]
        return max(abs(a - b) for a, b in zip(q, pose)) <= self.cfg['clear_rad']

    def move_clear(self) -> None:
        """MOVES the arm. Only after a person has looked at the way."""
        self.check()
        q = [f'{v:.5f}' for v in self._clear_pose()['command'][:ARM_JOINTS]]
        code, out, words = self._run('skill', 'move_joints', *q, *self._set(), timeout=self.cfg['check_timeout_s'])
        if code != 0:
            raise Refused(rules.ARM_NOT_CLEAR, ((out or {}).get('error') or {}).get('detail') or words or f'종료 코드 {code}')

    # ---------- cubes

    def _result_file(self) -> dict | None:
        try:
            with open(os.path.join(self.taught, f'{self.set_name}.pick_result.json'), encoding='utf-8') as f:
                return json.load(f)
        except (OSError, ValueError):
            return None

    def _pick(self, ice, n, *more, timeout):
        piles = ['--piles', str(len(ice['piles'])), '--high', str(ice['piles'][0])] if ice['fresh'] else ['--piles', 'rest']
        return self._run('cube', 'pick', *piles, '--take', str(n), '--json', *self._set(), *more, timeout=timeout)

    def look(self, ice, n) -> None:
        """A photo and all checks for n cubes: is the cup at its place, are the piles there. Nothing moves."""
        code, out, words = self._pick(ice, n, '--dry-run', timeout=self.cfg['check_timeout_s'])
        if code != 0:
            raise self._why(code, out, words)

    @staticmethod
    def _why(code, out, words) -> Refused:
        detail = ((out or {}).get('error') or {}).get('detail') or words or f'종료 코드 {code}'
        if code == -1:
            return Refused(rules.ARM_TIMEOUT, detail)
        if (out or {}).get('unsure'):
            return Refused(rules.PLACE_UNCONFIRMED, detail)
        if '집게가 비어' in detail:
            return Refused(rules.GRIP_FAILED, detail)
        if re.search(r'^컵이 |컵을 찾지 못', detail):
            return Refused(rules.CUP_NOT_FOUND, detail)
        if code in (4, 130):
            return Refused(rules.ARM_STOPPED, detail)
        if code == 1:
            return Refused(rules.ARM_STOPPED if (out or {}).get('moved') else rules.PICK_REFUSED, detail)
        return Refused(rules.ARM_NOT_READY, detail)

    def take(self, ice) -> Taken:
        before = self._result_file()
        code, out, words = self._pick(ice, 1, timeout=self.cfg['cube_timeout_s'])
        if out is None or 'placed' not in out:
            out = self._result_file()
            if out == before:                    # it did not get as far as the arm
                out = None
        if out is None:
            started = code in (-1, 130)          # stopped by us: nobody knows what it had done
            return Taken(0, ice['piles'], not started, ice['fresh'], self._why(code or 3, None, words))
        placed, piles = out['placed'], [p['high'] for p in out.get('piles') or []]
        if not out.get('moved') and not placed:  # refused: the cubes are as they were
            sure = ice['fresh'] or out.get('resumable') is not False
            return Taken(0, ice['piles'], sure, ice['fresh'], self._why(code or 3, out, words))
        sure = (out.get('state') != 'running' and bool(out.get('resumable'))
                and sum(piles) == sum(ice['piles']) - placed)
        if code == 0 and out.get('state') == 'done' and placed == 1:
            return Taken(1, piles, sure)
        return Taken(placed, piles or ice['piles'], sure, False, self._why(code or 4, out, words))
