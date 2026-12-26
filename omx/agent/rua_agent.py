#!/usr/bin/env python3
"""RUA agent runner: Claude agents drive the low level tools of one OMX arm (plan 2026-12-21 A0).

Roles (switched by the profile in configs/agent(.example).yaml):
  single     one agent plans, acts and judges (R8a; with the evaluator R8b)
  planner    task level: plan, memory, next subtask (pi1 task-level reasoning)        R8c
  actor      motion level: one low level command per turn for the subtask            R8c
  evaluator  before/after pictures -> progress 0..1, success, reason (value function) R8b, R8c
  reflector  reads experience records and proposes prompt changes (R9, `reflect`)
Every trial leaves <record_dir>/<time>_<profile>/trial.json (and the pictures it sent) that is
rewritten after every step, so an interrupted trial is recorded too.

Safety here (the arm itself is protected by scripts/arm_skill.py and the policy gate):
  exit codes 1-4 of the tool go back to the agent as they are, as an error result;
  N failed tool calls in a row stop the trial (limits.max_consecutive_failures);
  limits per trial on tool calls, Claude calls and time; one tool call per turn;
  Ctrl+C: the running tool gets SIGINT and nothing else is started;
  no API key file with mode 600 in a 700 folder -> the runner does not start.

Usage (see omx/agent/README.md):
  omx/agent/.venv/bin/python omx/agent/rua_agent.py check [--profile R8a]
  omx/agent/.venv/bin/python omx/agent/rua_agent.py run --profile R8a [--task TEXT] [--set NAME]
  omx/agent/.venv/bin/python omx/agent/rua_agent.py reflect --runs DIR
  ... run --fake-claude SCRIPT.json --fake-tools     (no key, no arm: a dry rehearsal)
"""
from __future__ import annotations

import argparse
import copy
import glob
import json
import os
import sys
import time
from typing import Any, Callable

HERE = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, HERE)

import agent_config  # noqa: E402
from agent_config import ConfigError, KeyFileError  # noqa: E402
from llm import Claude, FakeBackend, LlmError, Reply, get, image_block, parse_json_text, prepare_image, summarize_content  # noqa: E402
from skill_tools import (EXIT_TEXT, MOTION, SKILLS, Interrupted, SkillResult,  # noqa: E402
                         ToolInputError, skill_args, tool_list)

RECORD_VERSION = 1
EVAL_SCHEMA = {
    'type': 'object',
    'properties': {
        'progress': {'type': 'number'},
        'success': {'type': 'boolean'},
        'reason': {'type': 'string'},
    },
    'required': ['progress', 'success', 'reason'],
    'additionalProperties': False,
}
NUDGE = ('도구를 부르지 않았습니다. 다음 도구 하나를 부르거나, 끝났으면 {done} 도구로 끝내세요. '
         '글로만 답하면 아무것도 실행되지 않습니다.')


class Stop(Exception):
    """End the trial now (a limit, an API error, Ctrl+C); nothing more is sent to the arm."""

    def __init__(self, code: str, detail: str = '') -> None:
        super().__init__(f'{code}: {detail}')
        self.code = code
        self.detail = detail


def _now_iso() -> str:
    return time.strftime('%Y-%m-%dT%H:%M:%S%z')


def _write_json(path: str, data: dict, secret: str | None) -> None:
    text = json.dumps(data, ensure_ascii=False, indent=1, default=str)
    if secret and secret in text:                      # never store the key, whatever happened
        text = text.replace(secret, '[REDACTED]')
    tmp = path + '.tmp'
    with open(tmp, 'w', encoding='utf-8') as f:
        f.write(text)
    os.replace(tmp, path)


class Conversation:
    """One role's message list (append only: earlier turns are never edited)."""

    def __init__(self, role: str, system: str) -> None:
        self.role = role
        self.system = system
        self.messages: list[dict[str, Any]] = []
        self.sent = 0               # messages already shown in the record
        self.nudges = 0

    def user(self, content) -> None:
        self.messages.append({'role': 'user', 'content': content})

    def assistant(self, reply: Reply) -> None:
        self.messages.append({'role': 'assistant', 'content': reply.content})


class Trial:
    """One attempt at the task with the roles of cfg."""

    def __init__(self, cfg: dict, claude: Claude, skills: Any, out_dir: str, set_name: str,
                 secret: str | None = None, clock: Callable[[], float] = time.monotonic) -> None:
        self.cfg = cfg
        self.claude = claude
        self.skills = skills
        self.out_dir = out_dir
        self.img_dir = os.path.join(out_dir, 'img')
        self.set_name = set_name
        self.secret = secret
        self.clock = clock
        self.limits = cfg['limits']
        self.images_cfg = cfg['images']
        self.task = cfg['task']
        self.tool_names = [t for t in cfg['tools'] if t in SKILLS]
        self.start = clock()
        self.tool_calls = 0
        self.llm_calls = 0
        self.fail_streak = 0
        self.disagreements = 0
        self.step = 0
        self.looks: list[dict[str, Any]] = []        # every look: {'step', 't', 'images': [prepared]}
        self.image_paths: dict[int, str] = {}        # id(image block) -> saved path, for the record
        self.prompt_values = agent_config.skill_values(objects=cfg.get('objects'), heights=cfg.get('heights'))
        self.prompts: dict[str, str] = {}
        os.makedirs(self.img_dir, exist_ok=True)
        self.rec: dict[str, Any] = {
            'version': RECORD_VERSION,
            'task': self.task,
            'profile': cfg.get('profile'),
            'layout': cfg['layout'],
            'evaluator': bool(cfg.get('evaluator')),
            'roles': {r: {k: cfg['roles'][r].get(k) for k in ('model', 'effort', 'max_tokens', 'prompt')}
                      for r in agent_config.role_names(cfg)},
            'set': set_name,
            'config_file': cfg.get('config_file'),
            'limits': dict(self.limits),
            'images': dict(self.images_cfg),
            'started_at': _now_iso(),
            'ended_at': None,
            'duration_s': None,
            'outcome': None,
            'claims': [],
            'evaluations': [],
            'subtasks': [],
            'human': {'success': None, 'note': None},    # filled later (--ask-human) as coaching / ground truth
            'totals': {'llm_calls': 0, 'tool_calls': 0, 'auto_tool_calls': 0, 'input_tokens': 0,
                       'output_tokens': 0, 'cache_read_input_tokens': 0, 'cache_creation_input_tokens': 0},
            'steps': [],
        }
        self.path = os.path.join(out_dir, 'trial.json')
        self.save()

    # ------------------------------------------------------------ record

    def elapsed(self) -> float:
        return self.clock() - self.start

    def save(self) -> None:
        self.rec['duration_s'] = round(self.elapsed(), 3)
        _write_json(self.path, self.rec, self.secret)

    def add_step(self, entry: dict[str, Any]) -> dict[str, Any]:
        self.step += 1
        entry = {'i': self.step, 't': round(self.elapsed(), 3), **entry}
        self.rec['steps'].append(entry)
        self.save()
        return entry

    # ------------------------------------------------------------ limits

    def check_time(self) -> None:
        if self.elapsed() >= self.limits['trial_time_s']:
            raise Stop('time_limit', f'시도 시간 {self.limits["trial_time_s"]} s 를 넘었습니다')

    # ------------------------------------------------------------ Claude

    def prompt(self, role: str) -> str:
        if role not in self.prompts:
            self.prompts[role] = agent_config.load_prompt(self.cfg, role, self.prompt_values)
        return self.prompts[role]

    def llm(self, conv: Conversation, tools: list | None = None, one_tool: bool = True,
            output_schema: dict | None = None) -> Reply:
        self.check_time()
        if self.llm_calls >= self.limits['max_llm_calls']:
            raise Stop('max_llm_calls', f'Claude 호출 {self.llm_calls}번에 닿았습니다')
        self.llm_calls += 1
        role_cfg = self.cfg['roles'][conv.role]
        new = conv.messages[conv.sent:]
        conv.sent = len(conv.messages)
        entry: dict[str, Any] = {
            'kind': 'llm', 'role': conv.role, 'model': role_cfg['model'], 'effort': role_cfg.get('effort'),
            'input': {'messages_total': len(conv.messages),
                      'new': [{'role': m['role'], 'content': summarize_content(m['content'], self.image_paths)}
                              for m in new]},
        }
        try:
            reply, _ = self.claude.call(conv.role, role_cfg, conv.system, conv.messages, tools, one_tool,
                                        output_schema)
        except LlmError as exc:
            entry['error'] = {'code': exc.code, 'message': exc.message}
            self.add_step(entry)
            raise Stop(exc.code, exc.message) from exc
        conv.assistant(reply)
        conv.sent = len(conv.messages)
        entry.update(output={'stop_reason': reply.stop_reason, 'model': reply.model,
                             'content': summarize_content(reply.content)},
                     usage=reply.usage, duration_s=round(reply.duration_s, 3))
        totals = self.rec['totals']
        totals['llm_calls'] = self.llm_calls
        for key, value in reply.usage.items():
            totals[key] = totals.get(key, 0) + value
        self.add_step(entry)
        if reply.stop_reason == 'refusal':
            raise Stop('refusal', 'Claude 가 요청을 거절했습니다(stop_reason refusal)')
        return reply

    # ------------------------------------------------------------ tools

    def run_skill(self, args: list[str], by_agent: bool, tool_use_id: str | None = None) -> SkillResult:
        if by_agent:
            self.check_time()
            if self.tool_calls >= self.limits['max_tool_calls']:
                raise Stop('max_tool_calls', f'도구 호출 {self.tool_calls}번에 닿았습니다')
            self.tool_calls += 1
            self.rec['totals']['tool_calls'] = self.tool_calls
        else:
            self.rec['totals']['auto_tool_calls'] += 1
        entry: dict[str, Any] = {'kind': 'tool', 'by': 'agent' if by_agent else 'runner', 'args': args,
                                 'tool_use_id': tool_use_id}
        try:
            result = self.skills.run(args, timeout_s=self.limits['tool_timeout_s'])
        except Interrupted as exc:
            r = exc.result
            entry.update(argv=r.argv, exit=r.exit, out=r.out, duration_s=round(r.duration_s, 3), interrupted=True)
            self.add_step(entry)
            raise KeyboardInterrupt from exc
        except KeyboardInterrupt:
            entry.update(interrupted=True)
            self.add_step(entry)
            raise
        entry.update(argv=result.argv, exit=result.exit, out=result.out, duration_s=round(result.duration_s, 3))
        if result.stderr_tail and result.exit != 0:
            entry['stderr_tail'] = result.stderr_tail
        self.add_step(entry)
        return result

    def look(self, by_agent: bool, tool_use_id: str | None = None) -> tuple[SkillResult, dict | None]:
        """Run look and shrink its pictures; returns (result, look entry or None)."""
        result = self.run_skill(['look'], by_agent, tool_use_id)
        if not result.ok:
            return result, None
        prepared = []
        for cam, info in sorted((result.out.get('images') or {}).items()):
            src = info.get('host_path') or info.get('path')
            if not src or not os.path.exists(src):
                continue
            out = os.path.join(self.img_dir, f'{self.step:04d}_{cam}.jpg')
            p = prepare_image(src, out, int(self.images_cfg['max_long_edge']), int(self.images_cfg['jpeg_quality']))
            p['camera'] = cam
            prepared.append(p)
        if not prepared:
            return result, None
        look = {'step': self.step, 't': round(self.elapsed(), 1), 'images': prepared}
        self.looks.append(look)
        self.rec['steps'][-1]['saved_images'] = [p['path'] for p in prepared]
        self.save()
        return result, look

    def image_blocks(self, look: dict | None, label: str, cameras: list[str] | None = None) -> list[dict]:
        if not look:
            return []
        blocks: list[dict] = []
        for p in look['images']:
            if cameras and p['camera'] not in cameras:
                continue
            blocks.append({'type': 'text', 'text': f'[{label}] 카메라 {p["camera"]}, {p["width"]}x{p["height"]} 픽셀, '
                                                    f'시도 시작 뒤 {look["t"]} s'})
            block = image_block(p)
            self.image_paths[id(block)] = p['path']
            blocks.append(block)
        return blocks

    def memory_blocks(self, exclude: dict | None = None) -> list[dict]:
        """Visual memory: the previous looks (memory_frames of them) for a fresh conversation."""
        n = int(self.images_cfg['memory_frames'])
        if n <= 0:
            return []
        earlier = [lk for lk in self.looks if lk is not exclude][-n:]
        cams = self.images_cfg.get('memory_cameras') or None
        blocks: list[dict] = []
        for k, lk in enumerate(earlier):
            blocks += self.image_blocks(lk, f'이전 사진 {len(earlier) - k}', cams)
        return blocks

    @staticmethod
    def result_text(name: str, result: SkillResult) -> str:
        out = {k: v for k, v in result.out.items() if k != 'images'}
        if 'images' in result.out:
            out['cameras'] = sorted(result.out['images'])
        head = f'{name}: 종료 코드 {result.exit} ({EXIT_TEXT.get(result.exit, "알 수 없음")}).'
        return head + '\n' + json.dumps(out, ensure_ascii=False)

    def execute(self, tool_use: Any) -> dict[str, Any]:
        """Run one low level tool call of an agent and build its tool_result."""
        name, tid, inp = get(tool_use, 'name'), get(tool_use, 'id'), get(tool_use, 'input') or {}
        if name not in self.tool_names:
            return self._input_error(tid, name, inp, f'이 구성에서 쓸 수 없는 도구입니다: {name}')
        try:
            args = skill_args(name, inp)
        except ToolInputError as exc:
            return self._input_error(tid, name, inp, str(exc))
        if name == 'look':
            result, look = self.look(by_agent=True, tool_use_id=tid)
            content = [{'type': 'text', 'text': self.result_text(name, result)}] + self.image_blocks(look, '지금')
        else:
            result = self.run_skill(args, by_agent=True, tool_use_id=tid)
            content = [{'type': 'text', 'text': self.result_text(name, result)}]
            moved = name in MOTION and result.exit in (0, 4)
            if moved and self.images_cfg['auto_look_after_motion']:
                look_result, look = self.look(by_agent=False)
                if look:
                    content += self.image_blocks(look, f'{name} 뒤')
                else:
                    content.append({'type': 'text', 'text': '(움직인 뒤 사진을 얻지 못함: '
                                                            f'look 종료 코드 {look_result.exit})'})
            if moved and self.cfg.get('evaluator') and self.cfg.get('evaluate_every_motion') and len(self.looks) >= 2:
                ev = self.evaluate(self.looks[-2], self.looks[-1], f'방금 명령: {name} {json.dumps(inp)}')
                content.append({'type': 'text', 'text': '평가 에이전트: ' + json.dumps(ev, ensure_ascii=False)})
        self._count_failure(result.exit)
        return {'type': 'tool_result', 'tool_use_id': tid, 'content': content, 'is_error': result.exit != 0}

    def _input_error(self, tid, name, inp, message: str) -> dict[str, Any]:
        self.add_step({'kind': 'tool', 'by': 'agent', 'tool_use_id': tid, 'name': name, 'input': inp,
                       'exit': 2, 'out': {'ok': False, 'error': {'code': 'invalid_input', 'detail': message}}})
        self._count_failure(2)
        return {'type': 'tool_result', 'tool_use_id': tid, 'is_error': True,
                'content': f'{name}: 실행 안 함(입력 오류): {message}'}

    def _count_failure(self, code: int) -> None:
        self.fail_streak = 0 if code == 0 else self.fail_streak + 1
        if self.fail_streak >= self.limits['max_consecutive_failures']:
            raise Stop('consecutive_failures',
                       f'도구 실패(거부·준비 안 됨·이동 실패)가 {self.fail_streak}번 연속입니다')

    @staticmethod
    def not_run(tool_use: Any, why: str) -> dict[str, Any]:
        return {'type': 'tool_result', 'tool_use_id': get(tool_use, 'id'), 'is_error': True,
                'content': f'실행 안 함: {why}'}

    # ------------------------------------------------------------ evaluator

    def evaluate(self, before: dict | None, after: dict | None, context: str) -> dict[str, Any]:
        conv = Conversation('evaluator', self.prompt('evaluator'))
        content = [{'type': 'text', 'text': f'작업: {self.task}\n{context}\n아래 "전" 사진과 "후" 사진을 비교해 판단하세요.'}]
        content += self.image_blocks(before, '전') + self.image_blocks(after, '후')
        conv.user(content)
        reply = self.llm(conv, output_schema=EVAL_SCHEMA)
        data = parse_json_text(reply.text)
        if not data or not isinstance(data.get('success'), bool):
            ev = {'error': 'bad_output', 'text': reply.text[:500]}
        else:
            try:
                progress = min(1.0, max(0.0, float(data.get('progress', 0.0))))
            except (TypeError, ValueError):
                progress = None
            ev = {'progress': progress, 'success': data['success'], 'reason': str(data.get('reason', ''))}
        ev.update(context=context, before_step=before and before['step'], after_step=after and after['step'],
                  t=round(self.elapsed(), 3))
        self.rec['evaluations'].append(ev)
        self.save()
        return ev

    # ------------------------------------------------------------ finish

    def finish(self, inp: dict) -> tuple[bool, list[dict] | None]:
        """Agent says it is done. Returns (trial over, content to send back when not)."""
        claim = {'success': bool(inp.get('success')), 'reason': str(inp.get('reason', '')), 't': round(self.elapsed(), 3)}
        self.rec['claims'].append(claim)
        if not self.cfg.get('evaluator'):
            self.set_outcome('success' if claim['success'] else 'failure', claim['reason'], 'agent')
            return True, None
        _, after = self.look(by_agent=False)
        first = self.looks[0] if self.looks else None
        ev = self.evaluate(first, after or (self.looks[-1] if self.looks else None),
                           f'행동 에이전트의 주장: {"성공" if claim["success"] else "실패"}, 이유: {claim["reason"]}\n'
                           '"전"은 시도 시작, "후"는 지금이다.')
        if 'error' in ev:
            self.set_outcome('success' if claim['success'] else 'failure', claim['reason'], 'agent',
                             note='평가 에이전트 출력 오류로 주장을 따름')
            return True, None
        if ev['success'] == claim['success']:
            self.set_outcome('success' if ev['success'] else 'failure', ev['reason'], 'evaluator')
            return True, None
        self.disagreements += 1
        if self.disagreements > self.limits['max_eval_disagreements']:
            self.set_outcome('success' if ev['success'] else 'failure', ev['reason'], 'evaluator',
                             note=f'에이전트와 평가가 {self.disagreements}번 엇갈림, 평가를 따름')
            return True, None
        text = (f'평가 에이전트는 다르게 봅니다: 진행도 {ev["progress"]}, '
                f'{"성공" if ev["success"] else "성공 아님"}. 이유: {ev["reason"]}\n'
                '사진을 다시 보고 이어서 하거나, 맞다고 보면 다시 finish 하세요.')
        return False, [{'type': 'text', 'text': text}] + self.image_blocks(after, '지금')

    def set_outcome(self, status: str, reason: str, decided_by: str, note: str | None = None) -> None:
        self.rec['outcome'] = {'status': status, 'reason': reason, 'decided_by': decided_by, 'note': note}
        self.save()

    # ------------------------------------------------------------ observation

    def observe(self) -> tuple[SkillResult, dict]:
        state = self.run_skill(['state'], by_agent=False)
        if not state.ok:
            raise Stop('not_ready', f'state 종료 코드 {state.exit}: {json.dumps(state.out.get("error"), ensure_ascii=False)}')
        result, look = self.look(by_agent=False)
        if not look:
            raise Stop('not_ready', f'look 종료 코드 {result.exit}: {json.dumps(result.out.get("error"), ensure_ascii=False)}')
        return state, look

    def nudge(self, conv: Conversation, reply: Reply, done_tool: str) -> None:
        if reply.stop_reason == 'max_tokens':
            raise Stop('max_tokens', '답이 max_tokens 에서 끊겼습니다')
        if reply.stop_reason == 'pause_turn':
            return
        conv.nudges += 1
        if conv.nudges > self.limits['max_nudges']:
            raise Stop('no_tool_call', f'{conv.role} 이(가) 도구 없이 {conv.nudges}번 답했습니다')
        conv.user(NUDGE.format(done=done_tool))

    # ------------------------------------------------------------ layouts

    def run(self) -> dict[str, Any]:
        try:
            if self.cfg['layout'] == 'single':
                self.run_single()
            else:
                self.run_split()
        except Stop as stop:
            self.set_outcome('stopped', stop.detail, 'runner', note=stop.code)
        except KeyboardInterrupt:
            self.set_outcome('stopped', 'Ctrl+C: 도구에 멈춤 신호를 보냈고 더 보내지 않았습니다', 'runner',
                             note='interrupted')
        finally:
            self.rec['ended_at'] = _now_iso()
            self.save()
        return self.rec

    def run_single(self) -> None:
        conv = Conversation('single', self.prompt('single'))
        tools = tool_list(self.tool_names + ['finish'], self.prompt_values)
        state, look = self.observe()
        conv.user([{'type': 'text', 'text': f'작업: {self.task}\n지금 상태(state): {json.dumps(state.out, ensure_ascii=False)}'}]
                  + self.image_blocks(look, '시작'))
        while True:
            reply = self.llm(conv, tools)
            uses = reply.tool_uses
            if not uses:
                self.nudge(conv, reply, 'finish')
                continue
            results, done = [], False
            for k, tu in enumerate(uses):
                if k > 0:
                    results.append(self.not_run(tu, '한 번에 도구 하나만 실행합니다'))
                elif get(tu, 'name') == 'finish':
                    done, more = self.finish(get(tu, 'input') or {})
                    results.append({'type': 'tool_result', 'tool_use_id': get(tu, 'id'),
                                    'content': more or '기록했습니다.'})
                else:
                    results.append(self.execute(tu))
            if done:
                return
            conv.user(results)

    def run_split(self) -> None:
        conv = Conversation('planner', self.prompt('planner'))
        tools = tool_list(['set_subtask', 'finish'])
        state, look = self.observe()
        conv.user([{'type': 'text', 'text': f'작업: {self.task}\n지금 상태(state): {json.dumps(state.out, ensure_ascii=False)}'}]
                  + self.image_blocks(look, '시작'))
        subtasks = 0
        while True:
            reply = self.llm(conv, tools)
            uses = reply.tool_uses
            if not uses:
                self.nudge(conv, reply, 'finish')
                continue
            results, done = [], False
            for k, tu in enumerate(uses):
                name, inp = get(tu, 'name'), get(tu, 'input') or {}
                if k > 0:
                    results.append(self.not_run(tu, '한 번에 도구 하나만 실행합니다'))
                elif name == 'finish':
                    done, more = self.finish(inp)
                    results.append({'type': 'tool_result', 'tool_use_id': get(tu, 'id'),
                                    'content': more or '기록했습니다.'})
                elif name == 'set_subtask':
                    subtasks += 1
                    if subtasks > self.limits['max_subtasks']:
                        raise Stop('max_subtasks', f'하위 작업이 {self.limits["max_subtasks"]}개를 넘었습니다')
                    results.append({'type': 'tool_result', 'tool_use_id': get(tu, 'id'),
                                    'content': self.run_subtask(inp)})
                else:
                    results.append(self.not_run(tu, f'계획 에이전트는 {name} 을 쓰지 않습니다'))
            if done:
                return
            conv.user(results)

    def run_subtask(self, inp: dict) -> list[dict]:
        sub = {'plan': str(inp.get('plan', '')), 'memory': str(inp.get('memory', '')),
               'subtask': str(inp.get('subtask', '')), 'start_step': self.step}
        self.rec['subtasks'].append(sub)
        before = self.looks[-1] if self.looks else None
        report = self.run_actor(sub)
        sub.update(report=report, end_step=self.step)
        after = self.looks[-1] if self.looks else None
        content = [{'type': 'text', 'text': '동작 에이전트 보고: ' + json.dumps(report, ensure_ascii=False)}]
        if self.cfg.get('evaluator') and self.cfg.get('evaluate_subtasks', True) and after is not before:
            ev = self.evaluate(before, after, f'하위 작업: {sub["subtask"]}\n동작 에이전트 보고: {report.get("note", "")}')
            sub['evaluation'] = ev
            content.append({'type': 'text', 'text': '평가 에이전트: ' + json.dumps(
                {k: ev.get(k) for k in ('progress', 'success', 'reason', 'error')}, ensure_ascii=False)})
        self.save()
        return content + self.image_blocks(after, '지금')

    def run_actor(self, sub: dict) -> dict[str, Any]:
        conv = Conversation('actor', self.prompt('actor'))
        tools = tool_list(self.tool_names + ['subtask_done'], self.prompt_values)
        current = self.looks[-1] if self.looks else None
        text = (f'전체 작업: {self.task}\n계획: {sub["plan"]}\n기억: {sub["memory"]}\n'
                f'맡은 하위 작업: {sub["subtask"]}')
        conv.user([{'type': 'text', 'text': text}] + self.memory_blocks(exclude=current)
                  + self.image_blocks(current, '지금'))
        steps = 0
        while True:
            reply = self.llm(conv, tools)
            uses = reply.tool_uses
            if not uses:
                self.nudge(conv, reply, 'subtask_done')
                continue
            results = []
            for k, tu in enumerate(uses):
                name = get(tu, 'name')
                if k > 0:
                    results.append(self.not_run(tu, '한 번에 도구 하나만 실행합니다'))
                elif name == 'subtask_done':
                    inp = get(tu, 'input') or {}
                    return {'success': bool(inp.get('success')), 'note': str(inp.get('note', '')), 'steps': steps}
                else:
                    if steps >= self.limits['actor_steps_per_subtask']:
                        return {'success': False, 'steps': steps,
                                'note': f'하위 작업 명령 수 상한 {self.limits["actor_steps_per_subtask"]}에 닿아 돌아옴'}
                    steps += 1
                    results.append(self.execute(tu))
            conv.user(results)


# ---------------------------------------------------------------- reflection (R9)

def trial_summary(rec: dict) -> dict[str, Any]:
    tools = []
    for s in rec.get('steps', []):
        if s.get('kind') == 'tool' and s.get('by') == 'agent':
            err = (s.get('out') or {}).get('error') or {}
            tools.append({'args': s.get('args') or [s.get('name')], 'exit': s.get('exit'), 'error': err.get('code'),
                          'tcp': (s.get('out') or {}).get('final_tcp_mm')})
        elif s.get('kind') == 'llm' and s.get('role') in ('single', 'planner', 'actor'):
            texts = [c.get('text') for c in (s.get('output') or {}).get('content', []) if c.get('type') == 'text']
            if texts:
                tools.append({'say': ' '.join(t for t in texts if t)[:400], 'role': s.get('role')})
    return {k: rec.get(k) for k in ('profile', 'task', 'outcome', 'claims', 'evaluations', 'human', 'duration_s',
                                    'totals')} | {'subtasks': [{k: v for k, v in s.items() if k != 'evaluation'}
                                                               for s in rec.get('subtasks', [])],
                                                  'sequence': tools}


def reflect(cfg: dict, claude: Claude, runs_dir: str, secret: str | None = None) -> str:
    """Ask the reflector for prompt changes from the trial records under runs_dir; returns the output file."""
    files = sorted(glob.glob(os.path.join(runs_dir, '**', 'trial.json'), recursive=True))
    if not files:
        raise ConfigError(f'{runs_dir} 아래에 trial.json 이 없습니다')
    summaries = []
    for path in files:
        with open(path, encoding='utf-8') as f:
            summaries.append({'file': os.path.relpath(path, runs_dir), **trial_summary(json.load(f))})
    prompts = {}
    for role in ('common', 'single', 'planner', 'actor', 'evaluator'):
        p = cfg.get('common_prompt') if role == 'common' else (cfg['roles'].get(role) or {}).get('prompt')
        if p and os.path.exists(agent_config.resolve(p)):
            with open(agent_config.resolve(p), encoding='utf-8') as f:
                prompts[p] = f.read()
    role_cfg = cfg['roles']['reflector']
    system = agent_config.load_prompt(cfg, 'reflector') if role_cfg.get('prompt') else ''
    text = ('지금 지침 파일들:\n' + json.dumps(prompts, ensure_ascii=False, indent=1)
            + f'\n\n경험 기록 {len(summaries)}개 요약:\n' + json.dumps(summaries, ensure_ascii=False, indent=1))
    t0 = time.monotonic()
    reply, _ = claude.call('reflector', role_cfg, system, [{'role': 'user', 'content': text}], tools=None)
    out_dir = os.path.join(runs_dir, 'reflections')
    os.makedirs(out_dir, exist_ok=True)
    stamp = time.strftime('%Y%m%d-%H%M%S')
    out = os.path.join(out_dir, f'{stamp}.md')
    with open(out, 'w', encoding='utf-8') as f:
        f.write(reply.text + '\n')
    _write_json(os.path.join(out_dir, f'{stamp}.json'),
                {'trials': [s['file'] for s in summaries], 'model': role_cfg['model'], 'usage': reply.usage,
                 'duration_s': round(time.monotonic() - t0, 3), 'stop_reason': reply.stop_reason, 'output': out},
                secret)
    return out


# ---------------------------------------------------------------- command line

def omx_command(cfg: dict) -> list[str]:
    cmd = cfg['omx_command']
    parts = cmd if isinstance(cmd, list) else [cmd]
    return [agent_config.resolve(parts[0])] + [str(p) for p in parts[1:]]


def make_claude(cfg: dict, fake_script: str | None, key: str | None) -> Claude:
    if fake_script:
        try:
            with open(fake_script, encoding='utf-8') as f:
                return Claude(FakeBackend(json.load(f)), cfg['api'])
        except (OSError, ValueError) as exc:
            raise ConfigError(f'가짜 Claude 대본을 읽을 수 없습니다: {fake_script}: {exc}') from exc
    from llm import SdkBackend
    return Claude(SdkBackend(key, cfg['api']), cfg['api'])


def make_skills(cfg: dict, set_name: str, fake: bool, skill_dry_run: bool):
    if fake:
        from skill_tools import FakeSkill
        return FakeSkill(set_name=set_name)
    from skill_tools import SkillRunner
    return SkillRunner(omx_command(cfg), set_name, cfg['limits']['tool_timeout_s'], cfg['limits']['interrupt_wait_s'],
                       ['--dry-run'] if skill_dry_run else None)


def trial_dir(cfg: dict, record_dir: str) -> str:
    stamp = time.strftime('%Y%m%d-%H%M%S')
    base = os.path.join(record_dir, f'{stamp}_{cfg.get("profile") or cfg["layout"]}')
    path, n = base, 1
    while os.path.exists(path):
        n += 1
        path = f'{base}_{n}'
    os.makedirs(path)
    return path


def parse_args(argv):
    p = argparse.ArgumentParser(prog='rua_agent', description='OMX RUA agent runner (Claude API + ./omx skill).')
    sub = p.add_subparsers(dest='command', required=True)
    for name in ('check', 'run', 'reflect'):
        s = sub.add_parser(name)
        s.add_argument('--config', help='default configs/agent.yaml, or configs/agent.example.yaml')
        s.add_argument('--profile', help='R8a, R8b, R8c, ... (profiles in the config)')
        s.add_argument('--fake-claude', metavar='SCRIPT_JSON', help='scripted answers instead of the API (no key)')
        if name in ('check', 'run'):
            s.add_argument('--set', help='set name in configs/sets.yaml (default: config set, or the only set)')
        if name == 'run':
            s.add_argument('--task', help='task sentence (default: config task)')
            s.add_argument('--trials', type=int, default=1)
            s.add_argument('--record-dir', help='default: config record_dir')
            s.add_argument('--fake-tools', action='store_true', help='recorded stand-in tools, no arm, no ROS')
            s.add_argument('--skill-dry-run', action='store_true', help='pass --dry-run to ./omx skill (no motion)')
            s.add_argument('--ask-human', action='store_true', help='ask the person for the real result after a trial')
        if name == 'reflect':
            s.add_argument('--runs', required=True, help='folder with trial records (searched recursively)')
    return p.parse_args(argv)


def main(argv=None) -> int:
    args = parse_args(argv)
    try:
        cfg = agent_config.load_config(args.config, args.profile)
        key = None
        if not args.fake_claude:
            key = agent_config.check_key_file(cfg['api_key_file'])
        if args.command == 'reflect':
            print(reflect(cfg, make_claude(cfg, args.fake_claude, key), agent_config.resolve(args.runs), key))
            return 0
        set_name = args.set or agent_config.default_set(cfg)
        if args.command == 'check':
            print(json.dumps({'ok': True, 'profile': cfg['profile'], 'layout': cfg['layout'],
                              'evaluator': bool(cfg.get('evaluator')), 'set': set_name,
                              'models': {r: cfg['roles'][r]['model'] for r in agent_config.role_names(cfg)},
                              'key_file': 'ok' if key else 'not checked (fake)'}, ensure_ascii=False))
            return 0
        if args.task:
            cfg['task'] = args.task
        record_dir = agent_config.resolve(args.record_dir or cfg['record_dir'], os.getcwd())
        claude = make_claude(cfg, args.fake_claude, key)
        code = 0
        for n in range(args.trials):
            skills = make_skills(cfg, set_name, args.fake_tools, args.skill_dry_run)
            out_dir = trial_dir(cfg, record_dir)
            trial = Trial(copy.deepcopy(cfg), claude, skills, out_dir, set_name, secret=key)
            rec = trial.run()
            if args.ask_human:
                try:
                    answer = input('사람 판정: 큐브가 컵 안에 있나요? (y/n, 엔터 = 건너뜀) ').strip().lower()
                    note = input('메모(엔터 = 없음): ').strip()
                except EOFError:
                    answer, note = '', ''
                rec['human'] = {'success': {'y': True, 'n': False}.get(answer), 'note': note or None}
                _write_json(trial.path, rec, key)
            o = rec['outcome'] or {}
            print(json.dumps({'trial': n + 1, 'record': trial.path, 'status': o.get('status'), 'by': o.get('decided_by'),
                              'note': o.get('note'), 'reason': o.get('reason'), 'duration_s': rec['duration_s'],
                              'tokens_in': rec['totals']['input_tokens'], 'tokens_out': rec['totals']['output_tokens']},
                             ensure_ascii=False))
            if o.get('note') == 'interrupted':
                return 130
            code = {'success': 0, 'failure': 1}.get(o.get('status'), 3)
        return code
    except (ConfigError, KeyFileError) as exc:
        print(f'시작하지 않습니다: {exc}', file=sys.stderr)
        return 2
    except LlmError as exc:
        print(f'API 오류: {exc}', file=sys.stderr)
        return 3


if __name__ == '__main__':
    sys.exit(main())
