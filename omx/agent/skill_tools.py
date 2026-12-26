"""Low level tools for the agents: Claude tool definitions and the `./omx skill` caller.

Every tool call becomes one `./omx skill <cmd> ... --set <set>` run (scripts/arm_skill.py, R2):
one JSON line out and exit code 0 ok, 1 refused by a safety check, 2 bad arguments,
3 not ready (nothing moved), 4 failed while moving. SkillRunner runs it as a subprocess;
tests and dry runs swap in FakeSkill. Ctrl+C is forwarded to the child as SIGINT (its own
trap stops the tool inside the container) and nothing more is started.
"""
from __future__ import annotations

import json
import math
import os
import signal
import subprocess
import tempfile
import time
from dataclasses import dataclass, field
from typing import Any, Callable

EXIT_TEXT = {
    0: '성공',
    1: '안전 검사가 거부함. 팔은 움직이지 않았다',
    2: '인자나 설정 오류. 팔은 움직이지 않았다',
    3: '준비 안 됨(관문 꺼짐·막힘, 관절 상태 없음, 다른 명령원). 팔은 움직이지 않았다',
    4: '보내는 중 실패(관문 정지, 도착 못 함). 팔은 중간 어딘가에서 멈췄다',
}
MOTION = ('move_to', 'move_by', 'move_joints', 'open', 'close', 'grip', 'home')
SENSE = ('state', 'look')
SKILLS = SENSE + MOTION

_NUM = {'type': 'number'}
TOOL_DEFS: dict[str, dict[str, Any]] = {
    'state': {
        'description': '팔의 지금 상태: 관절 값(rad), 손끝(집는 점) 위치 mm(베이스 좌표), 그리퍼 값과 열린 비율, '
                       '마지막 그리퍼 명령(gripper_command), 작업대 면 z(table_z_mm), 손끝 목표 z 범위(box_z_mm), '
                       '손가락 최저점 z(finger_low_mm)와 작업대 면 위 높이(finger_above_table_mm), 관문 상태. '
                       '팔은 움직이지 않는다.',
        'input_schema': {'type': 'object', 'properties': {}, 'additionalProperties': False},
    },
    'look': {
        'description': '모든 카메라(위 카메라, 손목 카메라)의 지금 사진. 사진은 줄여서 함께 돌려준다. '
                       '물체는 이 사진의 픽셀 좌표(왼쪽 위 원점)로 짚는다. 팔은 움직이지 않는다.',
        'input_schema': {'type': 'object', 'properties': {}, 'additionalProperties': False},
    },
    'move_to': {
        'description': '손끝(두 손가락 사이 집는 점)을 베이스 좌표 (x, y, z) mm로 옮긴다. 기본은 위에서 수직(pitch 90). '
                       '관절 공간으로 움직이므로 먼 이동은 손끝이 직선에서 10~24 mm 벗어난다: 높이 올라간 뒤 수평 이동, '
                       '목표 위에서 수직 하강. z 는 베이스 좌표다(작업대 면은 z {table_z}). 그리퍼는 마지막 명령 그대로 둔다. '
                       '작업 공간 상자 밖이면 거부(종료 1).',
        'input_schema': {
            'type': 'object',
            'properties': {
                'x_mm': _NUM, 'y_mm': _NUM, 'z_mm': _NUM,
                'pitch_deg': {'type': 'number', 'description': '수평 아래로 기운 각, 90 = 수직(기본)'},
                'yaw_deg': {'type': 'number', 'description': '수직일 때 손가락이 벌어지는 축의 방향(도)'},
            },
            'required': ['x_mm', 'y_mm', 'z_mm'], 'additionalProperties': False,
        },
    },
    'move_by': {
        'description': '손끝을 지금 위치에서 (dx, dy, dz) mm 만큼 옮긴다. 한 번에 {max_move_mm} mm 이하. '
                       '사진을 보며 조금씩 맞출 때 쓴다.',
        'input_schema': {
            'type': 'object',
            'properties': {'dx_mm': _NUM, 'dy_mm': _NUM, 'dz_mm': _NUM},
            'required': ['dx_mm', 'dy_mm', 'dz_mm'], 'additionalProperties': False,
        },
    },
    'move_joints': {
        'description': '관절 joint1~joint5 를 rad 값으로 직접 옮긴다(그리퍼는 그대로). 손끝 명령으로 안 될 때만.',
        'input_schema': {
            'type': 'object',
            'properties': {'q_rad': {'type': 'array', 'items': _NUM, 'minItems': 5, 'maxItems': 5}},
            'required': ['q_rad'], 'additionalProperties': False,
        },
    },
    'open': {
        'description': '그리퍼를 연다.',
        'input_schema': {'type': 'object', 'properties': {}, 'additionalProperties': False},
    },
    'close': {
        'description': '그리퍼를 닫는다. 물체에 막혀 멈추면 쥔 것으로 보고 성공(gripper_blocked)을 돌려준다.',
        'input_schema': {'type': 'object', 'properties': {}, 'additionalProperties': False},
    },
    'grip': {
        'description': '그리퍼를 비율로: 0 = 닫힘, 1 = 열림.',
        'input_schema': {
            'type': 'object',
            'properties': {'fraction': {'type': 'number', 'minimum': 0, 'maximum': 1}},
            'required': ['fraction'], 'additionalProperties': False,
        },
    },
    'home': {
        'description': '정해진 대기 자세(손끝 약 (180, 0, 150) mm, 수직)로 간다. 그리퍼는 그대로.',
        'input_schema': {'type': 'object', 'properties': {}, 'additionalProperties': False},
    },
}

CONTROL_DEFS: dict[str, dict[str, Any]] = {
    'finish': {
        'description': '시도를 끝낸다. 작업이 끝났다고 판단하거나(성공), 더 해도 안 된다고 판단할 때(실패). '
                       '마지막 사진으로 판단한 이유를 적는다.',
        'input_schema': {
            'type': 'object',
            'properties': {'success': {'type': 'boolean'}, 'reason': {'type': 'string'}},
            'required': ['success', 'reason'], 'additionalProperties': False,
        },
    },
    'set_subtask': {
        'description': '계획과 기억을 고쳐 적고, 동작 에이전트에게 맡길 다음 하위 작업 하나를 정한다. '
                       '결과(하위 작업 성공 여부, 동작 기록, 사진)가 돌아온다.',
        'input_schema': {
            'type': 'object',
            'properties': {
                'plan': {'type': 'string', 'description': '남은 단계 목록'},
                'memory': {'type': 'string', 'description': '지금까지 한 일과 물체 상태(어디에 무엇이, 쥐었는지)'},
                'subtask': {'type': 'string', 'description': '다음 하위 작업 하나, 짧은 문장'},
            },
            'required': ['plan', 'memory', 'subtask'], 'additionalProperties': False,
        },
    },
    'subtask_done': {
        'description': '맡은 하위 작업을 끝낸다. 성공인지, 그리고 계획 에이전트가 알아야 할 것(어디서 무엇을 봤는지).',
        'input_schema': {
            'type': 'object',
            'properties': {'success': {'type': 'boolean'}, 'note': {'type': 'string'}},
            'required': ['success', 'note'], 'additionalProperties': False,
        },
    },
}


def tool_list(names, values: dict | None = None) -> list[dict[str, Any]]:
    """Claude tool definitions in the given order; {placeholders} in descriptions filled from values."""
    out = []
    for name in names:
        spec = TOOL_DEFS.get(name) or CONTROL_DEFS.get(name)
        if spec is None:
            raise ValueError(f'모르는 도구: {name}')
        desc = spec['description']
        for key, value in (values or {}).items():
            desc = desc.replace('{' + key + '}', str(value))
        out.append({'name': name, 'description': desc, 'input_schema': spec['input_schema']})
    return out


class ToolInputError(ValueError):
    """Claude's tool input is not what the schema says; the tool is not run."""


def _number(inp: dict, key: str, required: bool = True) -> float | None:
    if key not in inp or inp[key] is None:
        if required:
            raise ToolInputError(f'{key} 가 없습니다')
        return None
    value = inp[key]
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ToolInputError(f'{key} 는 유한한 숫자여야 합니다: {value!r}')
    return float(value)


def _fmt(value: float) -> str:
    return format(value, '.6g')


def skill_args(name: str, inp: dict | None) -> list[str]:
    """Arguments after `./omx skill` for one tool call (the set is added by the runner)."""
    inp = inp or {}
    if not isinstance(inp, dict):
        raise ToolInputError('입력은 객체여야 합니다')
    allowed = set(TOOL_DEFS[name]['input_schema']['properties'])
    extra = set(inp) - allowed
    if extra:
        raise ToolInputError(f'모르는 입력: {", ".join(sorted(extra))}')
    if name in ('state', 'look', 'open', 'close', 'home'):
        return [name]
    if name == 'move_to':
        args = ['move_to'] + [_fmt(_number(inp, k)) for k in ('x_mm', 'y_mm', 'z_mm')]
        pitch, yaw = _number(inp, 'pitch_deg', False), _number(inp, 'yaw_deg', False)
        if pitch is not None:
            args += ['--pitch', _fmt(pitch)]
        if yaw is not None:
            args += ['--yaw', _fmt(yaw)]
        return args
    if name == 'move_by':
        return ['move_by'] + [_fmt(_number(inp, k)) for k in ('dx_mm', 'dy_mm', 'dz_mm')]
    if name == 'move_joints':
        q = inp.get('q_rad')
        if not isinstance(q, list) or len(q) != 5:
            raise ToolInputError('q_rad 는 숫자 5개입니다')
        return ['move_joints'] + [_fmt(_number({'q': v}, 'q')) for v in q]
    if name == 'grip':
        f = _number(inp, 'fraction')
        if not 0.0 <= f <= 1.0:
            raise ToolInputError(f'fraction 은 0~1 입니다: {f}')
        return ['grip', _fmt(f)]
    raise ToolInputError(f'모르는 도구: {name}')


@dataclass
class SkillResult:
    """One `./omx skill` run."""
    exit: int
    out: dict[str, Any]
    argv: list[str]
    duration_s: float
    stderr_tail: str = ''
    interrupted: bool = False

    @property
    def ok(self) -> bool:
        return self.exit == 0


class Interrupted(Exception):
    """Ctrl+C during a tool call; the child was asked to stop. Carries the partial result."""

    def __init__(self, result: SkillResult) -> None:
        super().__init__('interrupted')
        self.result = result


def parse_output(stdout: str) -> dict[str, Any] | None:
    for line in reversed(stdout.strip().splitlines()):
        line = line.strip()
        if line.startswith('{'):
            try:
                return json.loads(line)
            except ValueError:
                return None
    return None


class SkillRunner:
    """Calls `<omx_command> skill <args> --set <set>` and returns its JSON and exit code."""

    def __init__(self, omx_command: list[str] | str, set_name: str, timeout_s: float = 90.0,
                 interrupt_wait_s: float = 15.0, extra_args: list[str] | None = None) -> None:
        self.cmd = [omx_command] if isinstance(omx_command, str) else list(omx_command)
        self.set_name = set_name
        self.timeout_s = timeout_s
        self.interrupt_wait_s = interrupt_wait_s
        self.extra_args = list(extra_args or [])

    def argv(self, args: list[str]) -> list[str]:
        return self.cmd + ['skill'] + list(args) + ['--set', self.set_name] + self.extra_args

    def run(self, args: list[str], timeout_s: float | None = None) -> SkillResult:
        argv = self.argv(args)
        t0 = time.monotonic()
        # Own session: the terminal's Ctrl+C reaches only this program, which then sends exactly
        # one SIGINT to the child and waits for its trap to stop the tool in the container.
        proc = subprocess.Popen(argv, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True,
                                start_new_session=True)
        interrupted = False
        try:
            stdout, stderr = proc.communicate(timeout=timeout_s or self.timeout_s)
        except KeyboardInterrupt:
            interrupted = True
            stdout, stderr = self._stop(proc)
        except subprocess.TimeoutExpired:
            stdout, stderr = self._stop(proc)
            out = parse_output(stdout) or {}
            out.setdefault('ok', False)
            out['error'] = {'code': 'tool_timeout', 'reason': '도구가 시간 안에 끝나지 않아 멈춤 신호를 보냈습니다',
                            'detail': f'{timeout_s or self.timeout_s:.0f} s'}
            return SkillResult(4, out, argv, time.monotonic() - t0, (stderr or '')[-800:])
        out = parse_output(stdout)
        code = proc.returncode
        if out is None:
            out = {'ok': False, 'error': {'code': 'bad_output', 'reason': '도구 출력에 JSON 이 없습니다',
                                          'detail': (stdout or '')[-300:]}}
            code = code if code not in (0, None) else 2
        result = SkillResult(code if code is not None else 4, out, argv, time.monotonic() - t0,
                             (stderr or '')[-800:], interrupted)
        if interrupted:
            raise Interrupted(result)
        return result

    def _stop(self, proc: subprocess.Popen) -> tuple[str, str]:
        try:
            proc.send_signal(signal.SIGINT)
        except ProcessLookupError:
            pass
        try:
            return proc.communicate(timeout=self.interrupt_wait_s)
        except (subprocess.TimeoutExpired, KeyboardInterrupt):
            proc.kill()
            return proc.communicate()


@dataclass
class FakeSkill:
    """Stand-in for SkillRunner: records the calls and answers from a script.

    responses: {command: [ (exit, extra_out), ... ]} consumed in order; when a command's list
    is empty the default is success. look writes small JPEG files so the image path is real.
    on_call(args) may raise (e.g. KeyboardInterrupt) to test interruptions.
    """
    responses: dict[str, list[tuple[int, dict]]] = field(default_factory=dict)
    image_dir: str | None = None
    cameras: tuple[str, ...] = ('top', 'wrist')
    on_call: Callable[[list[str]], None] | None = None
    calls: list[list[str]] = field(default_factory=list)
    set_name: str = 'fake'
    tcp: list[float] = field(default_factory=lambda: [180.0, 0.0, 150.0])

    def run(self, args: list[str], timeout_s: float | None = None) -> SkillResult:
        self.calls.append(list(args))
        if self.on_call:
            self.on_call(args)
        cmd = args[0]
        queue = self.responses.get(cmd) or []
        code, extra = queue.pop(0) if queue else (0, {})
        out: dict[str, Any] = {'ok': code == 0, 'cmd': cmd, 'set': self.set_name, 'dry_run': False}
        if code == 0:
            if cmd == 'look':
                out['images'] = self._images()
            elif cmd == 'state':
                out.update(tcp_mm=list(self.tcp), gripper=0.8, gripper_fraction=1.0, gate='running')
            elif cmd == 'move_to':
                self.tcp = [float(v) for v in args[1:4]]
                out.update(final_tcp_mm=list(self.tcp), arrived=True)
            elif cmd == 'move_by':
                self.tcp = [a + float(b) for a, b in zip(self.tcp, args[1:4])]
                out.update(final_tcp_mm=list(self.tcp), arrived=True)
            else:
                out.update(arrived=True)
        else:
            out['error'] = {'code': 'fake', 'reason': EXIT_TEXT.get(code, '실패'), 'detail': 'fake'}
        out.update(extra)
        out['exit'] = code
        return SkillResult(code, out, ['fake', 'skill'] + list(args), 0.0)

    def _images(self) -> dict[str, Any]:
        from PIL import Image  # only the fake needs it here
        folder = self.image_dir or tempfile.mkdtemp(prefix='fake_look_')
        os.makedirs(folder, exist_ok=True)
        n = len(self.calls)
        images = {}
        for i, cam in enumerate(self.cameras):
            path = os.path.join(folder, f'{n:04d}_{cam}.jpg')
            Image.new('RGB', (640, 480), (90 + 40 * i, 90, 90)).save(path, 'JPEG')
            images[cam] = {'path': path, 'bytes': os.path.getsize(path), 'age_s': 0.01}
        return images
