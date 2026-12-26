"""RUA agent runner (omx/agent, plan 2026-12-21 A0) with a scripted Claude and stand-in tools.

No API, no ROS, no arm: FakeBackend answers from a script and FakeSkill records the commands.
"""
import copy
import json
import os
import re
import signal
import sys
import textwrap
import threading
import time

import pytest
import yaml

AGENT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, AGENT)

import agent_config  # noqa: E402
import rua_agent  # noqa: E402
from llm import Claude, FakeBackend, prepare_image  # noqa: E402
import skill_tools  # noqa: E402
from skill_tools import FakeSkill, Interrupted, SkillRunner, ToolInputError, skill_args  # noqa: E402


# ---------------------------------------------------------------- helpers

def tool(name, **inp):
    return {'type': 'tool_use', 'name': name, 'input': inp}


def say(text, *blocks):
    return {'content': [{'type': 'text', 'text': text}, *blocks]}


def verdict(progress, success, reason):
    return {'content': [{'type': 'text', 'text': json.dumps({'progress': progress, 'success': success, 'reason': reason})}],
            'stop_reason': 'end_turn'}


PICK_AND_PLACE = [
    say('계획: 큐브 위로. 큐브는 위 사진 (412, 288).', tool('move_to', x_mm=200, y_mm=-50, z_mm=80)),
    say('그리퍼를 연다.', tool('open')),
    say('수직 하강.', tool('move_to', x_mm=200, y_mm=-50, z_mm=14)),
    say('닫는다.', tool('close')),
    say('손목 사진에 큐브가 손가락 사이. 든다.', tool('move_by', dx_mm=0, dy_mm=0, dz_mm=30)),
    say('컵 위로 높이 이동.', tool('move_to', x_mm=150, y_mm=60, z_mm=175)),
    say('놓는다.', tool('open')),
    say('확인.', tool('look')),
]


def make_cfg(profile='R8a', **limits):
    cfg = agent_config.load_config(agent_config.EXAMPLE, profile)
    cfg['limits'].update(limits)
    return cfg


def make_trial(tmp_path, cfg, script, skills=None, clock=None, secret=None):
    backend = FakeBackend(script)
    skills = skills or FakeSkill(image_dir=str(tmp_path / 'look'))
    kwargs = {'clock': clock} if clock else {}
    trial = rua_agent.Trial(cfg, Claude(backend, cfg['api']), skills, str(tmp_path / 'trial'), 'arm_a',
                            secret=secret, **kwargs)
    return trial, backend, skills


def load_record(trial):
    with open(trial.path, encoding='utf-8') as f:
        return json.load(f)


def agent_tool_steps(rec):
    return [s for s in rec['steps'] if s['kind'] == 'tool' and s['by'] == 'agent']


# ---------------------------------------------------------------- completion criterion 1: R8a, R8b

def test_r8a_one_trial_end_to_end(tmp_path):
    cfg = make_cfg('R8a')
    script = {'single': PICK_AND_PLACE + [say('큐브가 컵 안.', tool('finish', success=True, reason='위 사진 컵 안에 큐브'))]}
    trial, backend, skills = make_trial(tmp_path, cfg, script)
    rec = trial.run()

    assert rec['outcome'] == {'status': 'success', 'reason': '위 사진 컵 안에 큐브', 'decided_by': 'agent', 'note': None}
    assert [c[0] for c in skills.calls] == ['state', 'look', 'move_to', 'look', 'open', 'look', 'move_to', 'look',
                                           'close', 'look', 'move_by', 'look', 'move_to', 'look', 'open', 'look', 'look']
    assert skills.calls[2] == ['move_to', '200', '-50', '80']
    assert skills.calls[10] == ['move_by', '0', '0', '30']
    # Only single was called, one tool per turn, no forced tool choice.
    assert {r for r, _ in backend.requests} == {'single'}
    req = backend.requests[0][1]
    assert req['model'] == 'claude-opus-5-5' and req['tool_choice'] == {'type': 'auto', 'disable_parallel_tool_use': True}
    assert [t['name'] for t in req['tools']][-1] == 'finish'
    # Pictures go with the first message and after every motion.
    first = req['messages'][0]['content']
    assert sum(1 for b in first if b['type'] == 'image') == 2
    last_results = backend.requests[-1][1]['messages'][-1]['content']
    assert last_results[0]['type'] == 'tool_result' and any(b['type'] == 'image' for b in last_results[0]['content'])

    # The experience record on disk.
    disk = load_record(trial)
    assert disk['outcome']['status'] == 'success' and disk['profile'] == 'R8a' and disk['set'] == 'arm_a'
    assert disk['totals']['llm_calls'] == 9 and disk['totals']['tool_calls'] == 8
    assert disk['totals']['input_tokens'] == 900 and disk['totals']['output_tokens'] == 180
    llm_steps = [s for s in disk['steps'] if s['kind'] == 'llm']
    assert all('usage' in s and 'duration_s' in s and s['output']['content'] for s in llm_steps)
    tools = agent_tool_steps(disk)
    assert [t['args'][0] for t in tools] == ['move_to', 'open', 'move_to', 'close', 'move_by', 'move_to', 'open', 'look']
    assert all(t['exit'] == 0 and 'duration_s' in t for t in tools)
    saved = [p for s in disk['steps'] for p in s.get('saved_images', [])]
    assert saved and all(os.path.exists(p) for p in saved)
    text = json.dumps(disk)
    assert '"data"' not in text and 'base64' not in text          # paths only, no picture data
    img_in = [c for s in llm_steps for m in s['input']['new'] for c in m['content'] if c['type'] == 'image']
    assert img_in and all(c['path'] and os.path.exists(c['path']) for c in img_in[:2])
    assert disk['ended_at'] and disk['duration_s'] >= 0


def test_r8b_one_trial_end_to_end_with_evaluator(tmp_path):
    cfg = make_cfg('R8b')
    script = {
        'single': PICK_AND_PLACE + [say('끝.', tool('finish', success=True, reason='컵 안에 큐브'))],
        'evaluator': [verdict(1.0, True, '후 사진 컵 안 (320, 210)에 큐브')],
    }
    trial, backend, skills = make_trial(tmp_path, cfg, script)
    rec = trial.run()
    assert rec['outcome']['status'] == 'success' and rec['outcome']['decided_by'] == 'evaluator'
    assert rec['claims'][0]['success'] is True
    assert rec['evaluations'][0]['progress'] == 1.0 and rec['evaluations'][0]['success'] is True
    # The evaluator is a separate conversation: before (start) and after (now) pictures, structured output, no tools.
    ev_req = [r for role, r in backend.requests if role == 'evaluator'][0]
    assert len(ev_req['messages']) == 1 and 'tools' not in ev_req
    assert ev_req['output_config']['format']['type'] == 'json_schema'
    assert sum(1 for b in ev_req['messages'][0]['content'] if b['type'] == 'image') == 4
    disk = load_record(trial)
    assert [s['role'] for s in disk['steps'] if s['kind'] == 'llm'][-1] == 'evaluator'
    assert disk['evaluator'] is True and set(disk['roles']) == {'single', 'evaluator'}


def test_r8b_evaluator_disagrees_then_decides(tmp_path):
    cfg = make_cfg('R8b')
    script = {
        'single': [say('끝.', tool('finish', success=True, reason='넣음')),
                   say('다시 봐도 넣음.', tool('finish', success=True, reason='넣음'))],
        'evaluator': [verdict(0.5, False, '큐브가 컵 밖 (120, 300)'), verdict(0.5, False, '여전히 밖')],
    }
    trial, backend, _ = make_trial(tmp_path, cfg, script)
    rec = trial.run()
    assert rec['outcome']['status'] == 'failure' and rec['outcome']['decided_by'] == 'evaluator'
    assert '엇갈림' in rec['outcome']['note'] and len(rec['claims']) == 2
    # The first disagreement went back to the agent with the evaluator's reason and a picture.
    back = [r for role, r in backend.requests if role == 'single'][1]['messages'][-1]['content'][0]['content']
    assert '큐브가 컵 밖' in back[0]['text'] and any(b['type'] == 'image' for b in back)


def test_r8c_planner_actor_split(tmp_path):
    cfg = make_cfg('R8c')
    script = {
        'planner': [say('계획.', tool('set_subtask', plan='집기, 넣기', memory='큐브 (412,288)', subtask='큐브를 쥐고 든다')),
                    say('다음.', tool('set_subtask', plan='넣기', memory='쥠', subtask='컵에 넣는다')),
                    say('끝.', tool('finish', success=True, reason='컵 안'))],
        'actor': [say('위로.', tool('move_to', x_mm=200, y_mm=-50, z_mm=80)),
                  say('완료.', tool('subtask_done', success=True, note='쥠')),
                  say('컵 위.', tool('move_to', x_mm=150, y_mm=60, z_mm=175)),
                  say('놓음.', tool('open')),
                  say('완료.', tool('subtask_done', success=True, note='놓음'))],
        'evaluator': [verdict(0.5, True, '쥠'), verdict(1.0, True, '컵 안'), verdict(1.0, True, '컵 안')],
    }
    trial, backend, skills = make_trial(tmp_path, cfg, script)
    rec = trial.run()
    assert rec['outcome']['status'] == 'success'
    assert [s['subtask'] for s in rec['subtasks']] == ['큐브를 쥐고 든다', '컵에 넣는다']
    assert rec['subtasks'][0]['report'] == {'success': True, 'note': '쥠', 'steps': 1}
    planner_tools = [t['name'] for t in backend.requests[0][1]['tools']]
    assert planner_tools == ['set_subtask', 'finish']
    actor_reqs = [r for role, r in backend.requests if role == 'actor']
    assert 'move_to' in [t['name'] for t in actor_reqs[0]['tools']]
    # Second subtask: fresh actor conversation with visual memory (earlier top pictures) and the current ones.
    second = [r for r in actor_reqs if len(r['messages']) == 1][1]['messages'][0]['content']
    labels = [b['text'] for b in second if b['type'] == 'text' and b['text'].startswith('[')]
    assert any(lbl.startswith('[이전 사진') for lbl in labels) and any(lbl.startswith('[지금]') for lbl in labels)


# ---------------------------------------------------------------- completion criterion 2: safety

def test_exit_codes_go_back_to_the_agent_as_errors(tmp_path):
    cfg = make_cfg('R8a')
    skills = FakeSkill(image_dir=str(tmp_path / 'look'), responses={'move_to': [(1, {}), (3, {}), (4, {})]})
    script = {'single': [say('a', tool('move_to', x_mm=400, y_mm=0, z_mm=20)),
                         say('b', tool('move_to', x_mm=200, y_mm=0, z_mm=20)),
                         say('c', tool('move_to', x_mm=200, y_mm=0, z_mm=20))]}
    trial, backend, _ = make_trial(tmp_path, cfg, script, skills=skills)
    rec = trial.run()
    results = [r[1]['messages'][-1]['content'][0] for r in backend.requests[1:]]
    assert [r['is_error'] for r in results] == [True, True]
    assert '종료 코드 1 (안전 검사가 거부함' in results[0]['content'][0]['text']
    assert '종료 코드 3 (준비 안 됨' in results[1]['content'][0]['text']
    # Exit 4 means the arm may have moved: the runner looks again.
    assert [c[0] for c in skills.calls][-2:] == ['move_to', 'look']
    assert rec['outcome']['status'] == 'stopped' and rec['outcome']['note'] == 'consecutive_failures'


def test_three_refusals_in_a_row_stop_the_trial(tmp_path):
    cfg = make_cfg('R8a')
    skills = FakeSkill(image_dir=str(tmp_path / 'look'), responses={'move_to': [(1, {})] * 5})
    script = {'single': [say(str(i), tool('move_to', x_mm=400, y_mm=0, z_mm=20)) for i in range(5)]}
    trial, backend, _ = make_trial(tmp_path, cfg, script, skills=skills)
    rec = trial.run()
    assert rec['outcome']['status'] == 'stopped' and rec['outcome']['note'] == 'consecutive_failures'
    assert [c[0] for c in skills.calls].count('move_to') == 3
    assert len(backend.requests) == 3                    # no Claude call after the third refusal


def test_a_success_resets_the_failure_count(tmp_path):
    cfg = make_cfg('R8a')
    skills = FakeSkill(image_dir=str(tmp_path / 'look'), responses={'move_to': [(1, {}), (1, {}), (0, {}), (1, {}), (1, {})]})
    script = {'single': [say(str(i), tool('move_to', x_mm=200, y_mm=0, z_mm=20)) for i in range(5)]
              + [say('끝', tool('finish', success=False, reason='못 함'))]}
    trial, _, _ = make_trial(tmp_path, cfg, script, skills=skills)
    rec = trial.run()
    assert rec['outcome']['status'] == 'failure' and rec['outcome']['decided_by'] == 'agent'


def test_bad_tool_input_is_not_run_and_counts_as_failure(tmp_path):
    cfg = make_cfg('R8a')
    script = {'single': [say('a', tool('move_to', x_mm='far', y_mm=0, z_mm=20)),
                         say('b', tool('grip', fraction=3)),
                         say('c', tool('move_joints', q_rad=[0, 0]))]}
    trial, _, skills = make_trial(tmp_path, cfg, script)
    rec = trial.run()
    assert [c[0] for c in skills.calls] == ['state', 'look']
    assert rec['outcome']['note'] == 'consecutive_failures'


def test_time_limit(tmp_path):
    now = [0.0]
    cfg = make_cfg('R8a', trial_time_s=150)

    def slow(args):
        if args[0] == 'move_to':
            now[0] += 100.0
    skills = FakeSkill(image_dir=str(tmp_path / 'look'), on_call=slow)
    script = {'single': [say(str(i), tool('move_to', x_mm=200, y_mm=0, z_mm=80)) for i in range(5)]}
    trial, backend, _ = make_trial(tmp_path, cfg, script, skills=skills, clock=lambda: now[0])
    rec = trial.run()
    assert rec['outcome']['status'] == 'stopped' and rec['outcome']['note'] == 'time_limit'
    assert [c[0] for c in skills.calls].count('move_to') == 2
    assert len(backend.requests) == 2


def test_tool_call_limit(tmp_path):
    cfg = make_cfg('R8a', max_tool_calls=2)
    script = {'single': [say(str(i), tool('state')) for i in range(5)]}
    trial, backend, skills = make_trial(tmp_path, cfg, script)
    rec = trial.run()
    assert rec['outcome']['note'] == 'max_tool_calls'
    assert len(agent_tool_steps(rec)) == 2 and len(backend.requests) == 3


def test_llm_call_limit(tmp_path):
    cfg = make_cfg('R8a', max_llm_calls=2)
    script = {'single': [say(str(i), tool('state')) for i in range(5)]}
    trial, backend, _ = make_trial(tmp_path, cfg, script)
    rec = trial.run()
    assert rec['outcome']['note'] == 'max_llm_calls' and len(backend.requests) == 2


def test_ctrl_c_during_a_tool_sends_nothing_more(tmp_path):
    cfg = make_cfg('R8a')

    def interrupt(args):
        if args[0] == 'move_to':
            raise KeyboardInterrupt
    skills = FakeSkill(image_dir=str(tmp_path / 'look'), on_call=interrupt)
    script = {'single': [say('a', tool('move_to', x_mm=200, y_mm=0, z_mm=80)), say('b', tool('open'))]}
    trial, backend, _ = make_trial(tmp_path, cfg, script, skills=skills)
    rec = trial.run()
    assert rec['outcome']['note'] == 'interrupted' and rec['outcome']['status'] == 'stopped'
    assert [c[0] for c in skills.calls] == ['state', 'look', 'move_to']
    assert len(backend.requests) == 1
    assert load_record(trial)['steps'][-1]['interrupted'] is True


def test_one_tool_per_turn(tmp_path):
    cfg = make_cfg('R8a')
    script = {'single': [say('둘', tool('open'), tool('move_to', x_mm=200, y_mm=0, z_mm=80)),
                         say('끝', tool('finish', success=False, reason='x'))]}
    trial, backend, skills = make_trial(tmp_path, cfg, script)
    trial.run()
    assert 'move_to' not in [c[0] for c in skills.calls]
    results = backend.requests[1][1]['messages'][-1]['content']
    assert results[1]['is_error'] and '하나만' in results[1]['content']


def test_text_only_answers_are_nudged_then_stopped(tmp_path):
    cfg = make_cfg('R8a', max_nudges=2)
    script = {'single': [say('생각 중'), say('아직'), say('글만')]}
    trial, backend, _ = make_trial(tmp_path, cfg, script)
    rec = trial.run()
    assert rec['outcome']['note'] == 'no_tool_call' and len(backend.requests) == 3


def test_refusal_stops(tmp_path):
    cfg = make_cfg('R8a')
    script = {'single': [{'content': [], 'stop_reason': 'refusal'}]}
    trial, _, skills = make_trial(tmp_path, cfg, script)
    rec = trial.run()
    assert rec['outcome']['note'] == 'refusal' and [c[0] for c in skills.calls] == ['state', 'look']


def test_robot_not_ready_stops_before_any_claude_call(tmp_path):
    cfg = make_cfg('R8a')
    skills = FakeSkill(image_dir=str(tmp_path / 'look'), responses={'state': [(3, {})]})
    trial, backend, _ = make_trial(tmp_path, cfg, {'single': []}, skills=skills)
    rec = trial.run()
    assert rec['outcome']['note'] == 'not_ready' and backend.requests == []


def test_the_key_never_reaches_the_record(tmp_path):
    secret = 'sk-ant-test-0123456789'
    cfg = make_cfg('R8a')
    skills = FakeSkill(image_dir=str(tmp_path / 'look'), responses={'state': [(0, {'echo': secret})]})
    script = {'single': [say('끝', tool('finish', success=False, reason='x'))]}
    trial, _, _ = make_trial(tmp_path, cfg, script, skills=skills, secret=secret)
    trial.run()
    with open(trial.path, encoding='utf-8') as f:
        text = f.read()
    assert secret not in text and '[REDACTED]' in text


# ---------------------------------------------------------------- key file

def key_file(tmp_path, mode=0o600, folder_mode=0o700, content='sk-ant-abc\n'):
    folder = tmp_path / 'cafe-anthropic'
    folder.mkdir()
    path = folder / 'api_key'
    path.write_text(content)
    os.chmod(path, mode)
    os.chmod(folder, folder_mode)
    return str(path)


def test_key_file_ok(tmp_path):
    assert agent_config.check_key_file(key_file(tmp_path)) == 'sk-ant-abc'


@pytest.mark.parametrize('mode', [0o644, 0o640, 0o400, 0o700, 0o666])
def test_key_file_must_be_600(tmp_path, mode):
    with pytest.raises(agent_config.KeyFileError, match='600'):
        agent_config.check_key_file(key_file(tmp_path, mode=mode))


def test_key_folder_must_be_700(tmp_path):
    with pytest.raises(agent_config.KeyFileError, match='700'):
        agent_config.check_key_file(key_file(tmp_path, folder_mode=0o755))


def test_key_file_missing_empty_or_link(tmp_path):
    with pytest.raises(agent_config.KeyFileError, match='없습니다'):
        agent_config.check_key_file(str(tmp_path / 'nothing' / 'api_key'))
    with pytest.raises(agent_config.KeyFileError, match='비었거나'):
        agent_config.check_key_file(key_file(tmp_path, content='\n'))
    (tmp_path / 'other').mkdir()
    real = key_file(tmp_path / 'other')
    link = os.path.join(os.path.dirname(real), 'link')
    os.symlink(real, link)
    with pytest.raises(agent_config.KeyFileError, match='링크'):
        agent_config.check_key_file(link)


def test_key_error_never_shows_the_key(tmp_path):
    path = key_file(tmp_path, mode=0o644, content='sk-ant-secret-value')
    with pytest.raises(agent_config.KeyFileError) as err:
        agent_config.check_key_file(path)
    assert 'sk-ant-secret-value' not in str(err.value)


def write_config(tmp_path, key_path):
    with open(agent_config.EXAMPLE, encoding='utf-8') as f:
        cfg = yaml.safe_load(f)
    cfg['api_key_file'] = key_path
    cfg['record_dir'] = str(tmp_path / 'runs')
    for role in cfg['roles'].values():
        role['prompt'] = os.path.join(agent_config.REPO, role['prompt'])
    cfg['common_prompt'] = os.path.join(agent_config.REPO, cfg['common_prompt'])
    path = tmp_path / 'agent.yaml'
    path.write_text(yaml.safe_dump(cfg, allow_unicode=True))
    return str(path)


def test_runner_refuses_to_start_without_a_private_key(tmp_path, capsys):
    missing = write_config(tmp_path, str(tmp_path / 'no' / 'api_key'))
    assert rua_agent.main(['run', '--config', missing, '--set', 'arm_a', '--fake-tools']) == 2
    assert '키 파일이 없습니다' in capsys.readouterr().err
    sub = tmp_path / 'open'
    sub.mkdir()
    loose = write_config(sub, key_file(sub, mode=0o644))
    assert rua_agent.main(['run', '--config', loose, '--set', 'arm_a', '--fake-tools']) == 2
    assert '600' in capsys.readouterr().err
    assert not (tmp_path / 'runs').exists() and not (sub / 'runs').exists()


def test_command_line_rehearsal_without_key(tmp_path, capsys):
    """run --fake-claude --fake-tools: the whole loop from the command line, records written."""
    cfg_path = write_config(tmp_path, str(tmp_path / 'no' / 'api_key'))
    script = tmp_path / 'script.json'
    script.write_text(json.dumps({'single': [say('끝', tool('finish', success=True, reason='컵 안'))],
                                  'evaluator': [verdict(1.0, True, '컵 안')]}))
    code = rua_agent.main(['run', '--config', cfg_path, '--profile', 'R8b', '--set', 'arm_a',
                           '--fake-claude', str(script), '--fake-tools'])
    out = json.loads(capsys.readouterr().out.strip().splitlines()[-1])
    assert code == 0 and out['status'] == 'success' and out['by'] == 'evaluator'
    assert os.path.exists(out['record'])


# ---------------------------------------------------------------- reflector (R9)

def test_reflect_writes_suggestions_from_records(tmp_path):
    cfg = make_cfg('R8a')
    script = {'single': [say('a', tool('move_to', x_mm=400, y_mm=0, z_mm=20)),
                         say('끝', tool('finish', success=False, reason='닿지 않음'))]}
    trial, _, _ = make_trial(tmp_path, cfg, script,
                             skills=FakeSkill(image_dir=str(tmp_path / 'look'), responses={'move_to': [(1, {})]}))
    trial.run()
    backend = FakeBackend({'reflector': [say('## 제안\n- common.md: 상자 x 범위를 강조')]})
    out = rua_agent.reflect(cfg, Claude(backend, cfg['api']), str(tmp_path))
    assert open(out, encoding='utf-8').read().startswith('## 제안')
    req = backend.requests[0][1]
    text = req['messages'][0]['content']
    assert '닿지 않음' in text and '"exit": 1' in text and 'tools' not in req


# ---------------------------------------------------------------- tools, images, config

def test_skill_args():
    assert skill_args('move_to', {'x_mm': 200, 'y_mm': -50.5, 'z_mm': 14}) == ['move_to', '200', '-50.5', '14']
    assert skill_args('move_to', {'x_mm': 1, 'y_mm': 2, 'z_mm': 3, 'pitch_deg': 60, 'yaw_deg': -30}) == \
        ['move_to', '1', '2', '3', '--pitch', '60', '--yaw', '-30']
    assert skill_args('move_by', {'dx_mm': 0, 'dy_mm': 0, 'dz_mm': -15}) == ['move_by', '0', '0', '-15']
    assert skill_args('grip', {'fraction': 0.5}) == ['grip', '0.5']
    assert skill_args('home', {}) == ['home']
    for name, inp in [('move_to', {'x_mm': 1, 'y_mm': 2}), ('move_to', {'x_mm': float('nan'), 'y_mm': 0, 'z_mm': 0}),
                      ('move_to', {'x_mm': True, 'y_mm': 0, 'z_mm': 0}), ('grip', {'fraction': 1.5}),
                      ('move_joints', {'q_rad': [0] * 6}), ('open', {'force': 1}), ('state', {'x': 1})]:
        with pytest.raises(ToolInputError):
            skill_args(name, inp)


FAKE_OMX = textwrap.dedent('''\
    import json, signal, sys, time
    args = sys.argv[1:]
    marker = %r
    def on_int(sig, frame):
        open(marker, 'w').write('SIGINT')
        print(json.dumps({'ok': False, 'cmd': args[1], 'error': {'code': 'interrupted'}}))
        sys.exit(130)
    signal.signal(signal.SIGINT, on_int)
    if args[1] == 'move_to':
        time.sleep(30)
    print('log line')
    print(json.dumps({'ok': args[1] != 'open', 'cmd': args[1], 'argv': args}))
    sys.exit(0 if args[1] != 'open' else 1)
''')


def test_skill_runner_subprocess(tmp_path):
    marker = str(tmp_path / 'marker')
    script = tmp_path / 'fake_omx.py'
    script.write_text(FAKE_OMX % marker)
    runner = SkillRunner([sys.executable, str(script)], 'arm_a', timeout_s=20, interrupt_wait_s=5)
    r = runner.run(['state'])
    assert r.exit == 0 and r.out['argv'] == ['skill', 'state', '--set', 'arm_a']
    r = runner.run(['open'])
    assert r.exit == 1 and r.out['ok'] is False


def test_skill_runner_forwards_ctrl_c(tmp_path):
    marker = str(tmp_path / 'marker')
    script = tmp_path / 'fake_omx.py'
    script.write_text(FAKE_OMX % marker)
    runner = SkillRunner([sys.executable, str(script)], 'arm_a', timeout_s=20, interrupt_wait_s=5)
    # A real SIGINT to the main thread, as the terminal's Ctrl+C (interrupt_main would not wake a blocked wait).
    main = threading.main_thread().ident
    timer = threading.Timer(1.0, lambda: signal.pthread_kill(main, signal.SIGINT))
    timer.start()
    t0 = time.monotonic()
    with pytest.raises(Interrupted) as err:
        runner.run(['move_to', '200', '0', '80'])
    timer.cancel()
    assert time.monotonic() - t0 < 8
    assert open(marker).read() == 'SIGINT'            # the tool got exactly one SIGINT and stopped itself
    assert err.value.result.exit == 130 and err.value.result.out['error']['code'] == 'interrupted'


def test_skill_runner_timeout(tmp_path):
    marker = str(tmp_path / 'marker')
    script = tmp_path / 'fake_omx.py'
    script.write_text(FAKE_OMX % marker)
    runner = SkillRunner([sys.executable, str(script)], 'arm_a', timeout_s=1, interrupt_wait_s=5)
    r = runner.run(['move_to', '200', '0', '80'])
    assert r.exit == 4 and r.out['error']['code'] == 'tool_timeout' and open(marker).read() == 'SIGINT'


def test_prepare_image_shrinks(tmp_path):
    from PIL import Image
    src = tmp_path / 'big.png'
    Image.new('RGB', (1280, 960), (10, 20, 30)).save(src)
    p = prepare_image(str(src), str(tmp_path / 'out' / 'small.jpg'), 640, 80)
    assert (p['width'], p['height']) == (640, 480)
    with Image.open(p['path']) as img:
        assert img.size == (640, 480)
    p = prepare_image(str(src), str(tmp_path / 'same.jpg'), 2000, 80)
    assert (p['width'], p['height']) == (1280, 960)


def test_example_config_profiles():
    for name, layout, ev in [('R8a', 'single', False), ('R8b', 'single', True), ('R8c', 'split', True),
                             ('R8c-fast', 'split', True), ('R9', 'single', True)]:
        cfg = agent_config.load_config(agent_config.EXAMPLE, name)
        assert (cfg['layout'], bool(cfg['evaluator'])) == (layout, ev)
    fast = agent_config.load_config(agent_config.EXAMPLE, 'R8c-fast')
    assert fast['roles']['actor']['model'] == 'claude-sonnet-5-5' and fast['roles']['actor']['max_tokens'] == 16000
    with pytest.raises(agent_config.ConfigError):
        agent_config.load_config(agent_config.EXAMPLE, 'R99')


def test_prompts_have_the_numbers():
    cfg = agent_config.load_config(agent_config.EXAMPLE, 'R8c')
    for role in ('single', 'planner', 'actor', 'evaluator'):
        text = agent_config.load_prompt(cfg, role)
        assert '23 mm' in text and '90 mm' in text and '135 mm' in text and '130~170 mm' in text
        assert '{box_x}' not in text and '100~280' in text
    assert '수평 이동' in agent_config.load_prompt(cfg, 'actor')


def test_prompts_fill_every_placeholder_and_use_base_z():
    """R2c: no {placeholder} left; heights are base-frame z computed from the table height of skill.yaml."""
    cfg = agent_config.load_config(agent_config.EXAMPLE, 'R8c')
    for role in agent_config.ROLES:
        text = agent_config.load_prompt(cfg, role)
        left = agent_config.PLACEHOLDER.findall(text)
        assert not left, (role, left)
    v = agent_config.skill_values(objects=cfg['objects'], heights=cfg['heights'])
    text = agent_config.load_prompt(cfg, 'single')
    for key in ('grasp_z', 'approach_z', 'lift_z', 'release_z', 'travel_z', 'cup_rim_z', 'table_z', 'box_z_base'):
        assert key in v
    assert f'z {v["grasp_z"]}' in text and f'z {v["release_z"]}' in text and 'table_z_mm' in text
    assert '베이스 좌표' in text
    tools = {t['name']: t['description'] for t in skill_tools.tool_list(['state', 'move_to'], v)}
    assert 'table_z_mm' in tools['state'] and f'z {v["table_z"]}' in tools['move_to']


def test_heights_follow_the_table(tmp_path):
    cfg = agent_config.load_config(agent_config.EXAMPLE)
    with open(agent_config.SKILL_EXAMPLE, encoding='utf-8') as f:
        skill = yaml.safe_load(f)
    for table_z, grasp, release, travel, box in ((0.0, '12~15', '157~177', '170', '10~200'),
                                                 (-20.0, '-8~-5', '137~157', '150', '-10~180')):
        skill['table']['z_mm'] = table_z
        path = tmp_path / f'skill{table_z}.yaml'
        path.write_text(yaml.safe_dump(skill))
        v = agent_config.skill_values(str(path), cfg['objects'], cfg['heights'])
        assert (v['grasp_z'], v['release_z'], v['travel_z'], v['box_z_base']) == (grasp, release, travel, box)
        assert v['cup_rim_z'] == '{:g}'.format(table_z + 135)
        # Every height a prompt asks for is inside the box of grip point goals.
        nums = lambda text: [float(x) for x in re.findall(r'-?\d+(?:\.\d+)?', text)]
        lo, hi = nums(v['box_z_base'])
        for key in ('grasp_z', 'approach_z', 'lift_z', 'release_z', 'travel_z'):
            assert all(lo <= n <= hi for n in nums(v[key])), (table_z, key, v[key])


def test_object_and_height_settings_are_checked():
    base = agent_config.load_config(agent_config.EXAMPLE)
    for section, key, value in (('objects', 'cube_mm', None), ('heights', 'grasp_above_table_mm', [15, 12]),
                                ('heights', 'rim_clearance_mm', -1), ('heights', 'travel_above_rim_mm', True)):
        cfg = copy.deepcopy(base)
        if value is None:
            del cfg[section][key]
        else:
            cfg[section][key] = value
        with pytest.raises(agent_config.ConfigError):
            agent_config.check_config(cfg)
    cfg = copy.deepcopy(base); del cfg['heights']
    with pytest.raises(agent_config.ConfigError):
        agent_config.check_config(cfg)


def test_default_set_from_sets_file(tmp_path):
    one = tmp_path / 'one.yaml'
    one.write_text('sets:\n  arm_a: {}\n')
    assert agent_config.default_set({'set': None}, str(one)) == 'arm_a'
    assert agent_config.default_set({'set': 'arm_b'}, str(one)) == 'arm_b'
    two = tmp_path / 'two.yaml'
    two.write_text('sets:\n  arm_a: {}\n  arm_b: {}\n')
    with pytest.raises(agent_config.ConfigError, match='--set'):
        agent_config.default_set({'set': None}, str(two))



# ---------------------------------------------------------------- the real SDK against a local stand-in server

def test_sdk_backend_request_shape_with_local_server(tmp_path, monkeypatch):
    """SdkBackend through the installed anthropic SDK to a local HTTP server (never the real API).

    Skipped where the SDK is not installed (system python); run it with omx/agent/.venv/bin/python.
    """
    pytest.importorskip('anthropic')
    import http.server
    from llm import SdkBackend
    seen = []

    class Handler(http.server.BaseHTTPRequestHandler):
        def do_POST(self):
            body = json.loads(self.rfile.read(int(self.headers['content-length'])))
            seen.append((self.path, dict(self.headers), body))
            reply = {'id': 'msg_local', 'type': 'message', 'role': 'assistant', 'model': body['model'],
                     'content': [{'type': 'text', 'text': '위로.'},
                                 {'type': 'tool_use', 'id': 'toolu_1', 'name': 'move_to',
                                  'input': {'x_mm': 200, 'y_mm': 0, 'z_mm': 80}}],
                     'stop_reason': 'tool_use', 'stop_sequence': None,
                     'usage': {'input_tokens': 1234, 'output_tokens': 56, 'cache_read_input_tokens': 7,
                               'cache_creation_input_tokens': 0}}
            data = json.dumps(reply).encode()
            self.send_response(200)
            self.send_header('content-type', 'application/json')
            self.send_header('content-length', str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def log_message(self, *args):
            pass

    server = http.server.HTTPServer(('127.0.0.1', 0), Handler)
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    monkeypatch.setenv('ANTHROPIC_BASE_URL', f'http://127.0.0.1:{server.server_port}')
    try:
        cfg = make_cfg('R8a', max_tool_calls=1)
        claude = Claude(SdkBackend('sk-ant-local-test', cfg['api']), cfg['api'])
        trial = rua_agent.Trial(cfg, claude, FakeSkill(image_dir=str(tmp_path / 'look')), str(tmp_path / 'trial'),
                                'arm_a', secret='sk-ant-local-test')
        rec = trial.run()
    finally:
        server.shutdown()
    assert rec['outcome']['note'] == 'max_tool_calls'          # 1st call moved, 2nd was over the limit
    path, headers, body = seen[0]
    assert path.startswith('/v1/messages')
    # SDK 2.x sends the key as a bearer token (1.x used x-api-key).
    assert 'sk-ant-local-test' in (headers.get('x-api-key') or headers.get('Authorization') or '')
    assert 'server-side-fallback-2026-07-01' in headers.get('anthropic-beta', '')
    assert body['fallbacks'] == 'default' and body['model'] == 'claude-opus-5-5'
    assert body['output_config'] == {'effort': 'high'} and body['cache_control'] == {'type': 'ephemeral'}
    assert body['tool_choice'] == {'type': 'auto', 'disable_parallel_tool_use': True}
    assert 'thinking' not in body
    img = [b for b in body['messages'][0]['content'] if b['type'] == 'image'][0]
    assert img['source']['media_type'] == 'image/jpeg' and len(img['source']['data']) > 100
    # The second request sends the assistant turn back as it came and a tool_result with pictures.
    body2 = seen[1][2]
    assert body2['messages'][1]['role'] == 'assistant' and body2['messages'][1]['content'][1]['type'] == 'tool_use'
    result = body2['messages'][2]['content'][0]
    assert result['type'] == 'tool_result' and result['tool_use_id'] == 'toolu_1'
    assert any(b['type'] == 'image' for b in result['content'])
    assert rec['totals']['input_tokens'] == 2468 and rec['totals']['cache_read_input_tokens'] == 14
    assert 'sk-ant-local-test' not in open(trial.path, encoding='utf-8').read()


def test_ctrl_c_in_the_real_runner_path_is_recorded(tmp_path):
    """SkillRunner raises Interrupted (child stopped by SIGINT); the trial records it and stops."""
    from skill_tools import SkillResult
    cfg = make_cfg('R8a')

    def interrupted(args):
        if args[0] == 'move_to':
            raise Interrupted(SkillResult(130, {'ok': False, 'error': {'code': 'interrupted'}}, ['omx', 'skill'] + args, 0.4))
    skills = FakeSkill(image_dir=str(tmp_path / 'look'), on_call=interrupted)
    script = {'single': [say('a', tool('move_to', x_mm=200, y_mm=0, z_mm=80)), say('b', tool('open'))]}
    trial, backend, _ = make_trial(tmp_path, cfg, script, skills=skills)
    rec = trial.run()
    assert rec['outcome']['note'] == 'interrupted' and len(backend.requests) == 1
    last = load_record(trial)['steps'][-1]
    assert last['interrupted'] is True and last['exit'] == 130
