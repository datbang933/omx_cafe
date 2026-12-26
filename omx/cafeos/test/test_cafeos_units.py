"""CafeOS node without ROS: grams to cubes, the records, the real arm's adapter against a pretended ./omx."""
import json
import os
import signal
import subprocess
import sys
import threading
import time

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))

import cafeos_ask  # noqa: E402
import cafeos_control as control  # noqa: E402
import cafeos_rules as rules  # noqa: E402
from cafeos_arm import RealArm  # noqa: E402
from cafeos_store import History, Store  # noqa: E402

CFG = rules.load_config()
ICE = CFG['ice']


def ice(qty, material='MAT-010'):
    return [{'material': material, 'qty': qty, 'unit': 'g'}]


@pytest.mark.parametrize('qty, cubes', [(100, 2), (80, 2), (50, 1), (40, 1), (60, 2), (30, 1), (100.0, 2), (50.0, 1),
                                        (45, 2), (44, 1), (15, 1), (74, 2)])
def test_cubes(qty, cubes):
    assert rules.cubes_for(ice(qty), ICE) == cubes


@pytest.mark.parametrize('steps, code', [
    (ice(14), rules.QTY_NOT_SUPPORTED), (ice(75), rules.QTY_NOT_SUPPORTED), (ice(200), rules.QTY_NOT_SUPPORTED),
    (ice(60, 'MAT-002'), rules.UNSUPPORTED_MATERIAL), (ice(30) + ice(30), rules.UNSUPPORTED_MATERIAL)])
def test_not_supported(steps, code):
    with pytest.raises(rules.Refused) as raised:
        rules.cubes_for(steps, ICE)
    assert raised.value.code == code


def test_used_is_what_went_in():
    assert rules.used(2, ICE) == [{'material': 'MAT-010', 'qty': 60, 'unit': 'g'}]


def test_config_with_too_many_cubes_is_refused(tmp_path):
    path = tmp_path / 'c.yaml'
    path.write_text(open(rules.CONFIG, encoding='utf-8').read().replace('100: 2', '100: 3'), encoding='utf-8')
    with pytest.raises(ValueError):
        rules.load_config(str(path))


# ---------- run.sh: which ROS_DOMAIN_ID. Nothing real is started, python3 is a stand-in that prints its environment

RUN = os.path.join(os.path.dirname(HERE), 'run.sh')
TEAM = '67'                                     # what was agreed with CafeOS
SHOW = 'echo "GOT $ROS_DOMAIN_ID $ROS_AUTOMATIC_DISCOVERY_RANGE $RMW_IMPLEMENTATION"'


@pytest.fixture
def run_sh(tmp_path):
    if not os.path.exists('/opt/ros/jazzy/setup.bash'):
        pytest.skip('run.sh needs ROS 2 Jazzy')
    (tmp_path / 'bin').mkdir()
    (tmp_path / 'install').mkdir()
    fake = tmp_path / 'bin' / 'python3'
    fake.write_text(f'#!/bin/bash\n{SHOW}\n')
    fake.chmod(0o755)
    (tmp_path / 'install' / 'setup.bash').write_text(f'export PATH="{tmp_path}/bin:$PATH"\n')

    def run(*args, **env):
        base = {k: v for k, v in os.environ.items() if not k.startswith('CAFE_')}
        return subprocess.run([RUN, *args], env={**base, 'CAFE_WS': str(tmp_path), 'ROS_DOMAIN_ID': '98', **env},
                              capture_output=True, text=True, timeout=30)
    return run


def got(done):
    assert done.returncode == 0, done.stderr
    return next(line for line in done.stdout.splitlines() if line.startswith('GOT ')).split()[1:]


STARTS = [('start',), ('env', 'bash', '-c', SHOW)]


@pytest.mark.parametrize('args', STARTS)
@pytest.mark.parametrize('shell', ['98', '67', ''])
def test_domain(run_sh, args, shell):
    team = run_sh(*args, ROS_DOMAIN_ID=shell, CAFE_NET='1')
    assert got(team) == [TEAM, 'SUBNET', 'rmw_fastrtps_cpp']
    assert f'ROS_DOMAIN_ID {TEAM},' in team.stdout + team.stderr
    alone = run_sh(*args, ROS_DOMAIN_ID=shell)
    number, reach, _ = got(alone)
    assert number not in (TEAM, '98', '') and reach == 'LOCALHOST'
    assert f'ROS_DOMAIN_ID {number},' in alone.stdout + alone.stderr


@pytest.mark.parametrize('args', STARTS)
def test_domain_changes_only_when_asked(run_sh, args):
    assert got(run_sh(*args, CAFE_NET='1', CAFE_DOMAIN_ID='41'))[:2] == ['41', 'SUBNET']
    assert got(run_sh(*args, CAFE_DOMAIN_ID='41'))[:2] == ['41', 'LOCALHOST']
    for bad in (TEAM, '067', '0x43', '102', 'x'):
        done = run_sh(*args, CAFE_DOMAIN_ID=bad)
        assert done.returncode == 1 and 'GOT' not in done.stdout


@pytest.mark.parametrize('env', [{}, {'CAFE_NET': '1'}, {'CAFE_NET': '1', 'CAFE_DOMAIN_ID': TEAM}, {'CAFE_DOMAIN_ID': TEAM}])
def test_tests_never_run_on_the_team_domain(run_sh, env):
    number, reach, _ = got(run_sh('test', ROS_DOMAIN_ID=TEAM, **env))
    assert number != TEAM and reach == 'LOCALHOST'


# ---------- records

def answer(task_id, error=None):
    return json.dumps({'task_id': task_id, 'success': error is None, 'error': error, 'detail': 'd'})


def test_records_outlive_a_restart(tmp_path):
    store = Store(str(tmp_path))
    history = History(store, pytest.fail)
    store.set_ice([2, 1], False, True)
    store.start('A', {'task': 'ADD'})
    history['A'] = ({'task': 'ADD'}, answer('A'))
    assert store.error is None
    store.start('B', {'task': 'ADD'})
    history['B'] = ({'task': 'ADD'}, answer('B', 'GRIP_FAILED'))
    store.close()
    again = Store(str(tmp_path))
    assert again.finished == dict(history)
    assert again.ice == {'piles': [2, 1], 'fresh': False, 'sure': True}
    assert again.error == {'task_id': 'B', 'code': 'GRIP_FAILED', 'detail': 'd'}


def test_power_cut_in_a_task(tmp_path):
    store = Store(str(tmp_path))
    store.start('A', {'task': 'ADD'})
    store.close()
    with open(tmp_path / 'history.jsonl', 'a', encoding='utf-8') as f:
        f.write('{"task_id": "half')
    for _ in range(2):                       # the second start must read the same
        again = Store(str(tmp_path))
        assert again.broken_lines == 1
        assert json.loads(again.finished['A'][1])['error'] == rules.INTERRUPTED
        assert again.error['code'] == rules.INTERRUPTED
        again.close()


def test_one_node_per_folder(tmp_path):
    store = Store(str(tmp_path))
    with pytest.raises(RuntimeError):
        Store(str(tmp_path))
    store.close()
    Store(str(tmp_path)).close()


def test_unwritable_result_is_told(tmp_path, monkeypatch):
    store, said = Store(str(tmp_path)), []
    history = History(store, said.append)
    monkeypatch.setattr(store, 'finish', lambda *_: (_ for _ in ()).throw(OSError('full')))
    history['A'] = ({}, answer('A'))
    assert said and 'A' in history


def test_control_socket(tmp_path, capsys):
    folder = str(tmp_path)
    assert control.ask(folder, ['status']) is None
    server = control.serve(folder, lambda words: {'ok': words != ['bad'], 'text': ' '.join(words)})
    assert control.ask(folder, ['ice', '3', '2']) == {'ok': True, 'text': 'ice 3 2'}
    assert cafeos_ask.main(['bad', '--state-dir', folder]) == 1
    assert cafeos_ask.main(['ready', '--state-dir', folder]) == 0      # a pretended arm: not asked
    server.close()


# ---------- the real arm's adapter. ./omx is a small program that answers what the test wants.

OMX = '''#!/usr/bin/env python3
import json, os, signal, sys, time
here = os.path.dirname(os.path.abspath(__file__))
with open(os.path.join(here, 'calls'), 'a') as f:
    f.write(json.dumps(sys.argv[1:]) + '\\n')
plan = json.load(open(os.path.join(here, 'plan.json')))
if sys.argv[1] == 'skill':
    if sys.argv[2] == 'state':
        print(json.dumps(plan['state']))
        sys.exit(0 if plan['state']['ok'] else 3)
    sys.exit(plan.get('move', 0))
dry = '--dry-run' in sys.argv
todo = plan['dry'] if dry else plan['pick']
def write(result):
    if not dry:
        json.dump(result, open(os.path.join(here, 'left.pick_result.json'), 'w'))
if todo.get('hang'):
    write({**todo['result'], 'state': 'running'})
    signal.signal(signal.SIGINT, lambda *_: sys.exit(130))
    time.sleep(60)
if todo.get('words'):
    print(todo['words'])
if todo.get('result'):
    write(todo['result'])
    if not todo.get('silent'):
        print(json.dumps(todo['result']))
sys.exit(todo['code'])
'''
CLEAR = [0.0, -0.67, 0.13, 1.84, 0.05]


def result(code=0, **more):
    base = {'state': 'done' if code == 0 else 'stopped', 'ok': code == 0, 'exit': code, 'set': 'left', 'started': 'now',
            'asked': 1, 'placed': 1 if code == 0 else 0, 'unsure': 0, 'left': 5,
            'piles': [{'u': 1, 'v': 1, 'high': 2}, {'u': 2, 'v': 2, 'high': 2}, {'u': 3, 'v': 3, 'high': 1}],
            'resumable': code == 0, 'moved': True, 'error': None}
    return {**base, **more}


@pytest.fixture
def real(tmp_path):
    path = tmp_path / 'omx'
    path.write_text(OMX)
    path.chmod(0o755)
    (tmp_path / 'left.cube.json').write_text(json.dumps(
        {'clear': {'command': [*CLEAR, 0.5], 'measured': [*CLEAR, 0.5]}}))
    arm = RealArm({**CFG['real'], 'cube_timeout_s': 5}, None, lambda _: None, str(path), str(tmp_path))

    def plan(**what):
        (tmp_path / 'plan.json').write_text(json.dumps(
            {'state': {'ok': True, 'set': 'left', 'q': [*CLEAR, 0.5], 'gate_problem': None, 'other_sources': []}, **what}))
    arm.plan = plan
    arm.calls = lambda: [json.loads(x) for x in (tmp_path / 'calls').read_text().splitlines()]
    plan()
    arm.check()
    return arm


FRESH = {'piles': [2, 2, 2], 'fresh': True, 'sure': True}
REST = {'piles': [2, 2, 2], 'fresh': False, 'sure': True}


def test_real_state(real):
    assert real.set_name == 'left' and real.is_clear()
    real.plan(state={'ok': True, 'set': 'left', 'q': [0.1, *CLEAR[1:], 0.5], 'gate_problem': None, 'other_sources': []})
    assert not real.is_clear()
    for bad in ({'ok': False, 'error': {'detail': 'x'}}, {'ok': True, 'set': 'left', 'q': CLEAR, 'gate_problem': '막힘'},
                {'ok': True, 'set': 'left', 'q': CLEAR, 'gate_problem': None, 'other_sources': ['leader']}):
        real.plan(state=bad)
        with pytest.raises(rules.Refused) as raised:
            real.check()
        assert raised.value.code == rules.ARM_NOT_READY


def test_real_take_asks_for_one_cube(real):
    real.plan(pick={'code': 0, 'result': result()})
    taken = real.take(FRESH)
    assert (taken.placed, taken.piles, taken.sure, taken.fresh, taken.error) == (1, [2, 2, 1], True, False, None)
    assert real.calls()[-1] == ['cube', 'pick', '--piles', '3', '--high', '2', '--take', '1', '--json', '--set', 'left']
    real.take(REST)
    assert real.calls()[-1] == ['cube', 'pick', '--piles', 'rest', '--take', '1', '--json', '--set', 'left']


def test_real_look_moves_nothing(real):
    real.plan(dry={'code': 0, 'result': result(placed=0, moved=False)})
    real.look(FRESH, 2)
    assert real.calls()[-1] == ['cube', 'pick', '--piles', '3', '--high', '2', '--take', '2', '--json', '--set', 'left', '--dry-run']


def why(code, detail, **more):
    return {'code': code, 'result': result(code, error={'code': 'cube', 'detail': detail}, **more)}


@pytest.mark.parametrize('dry, code', [
    (why(1, '컵이 가르칠 때보다 사진에서 오른쪽 12 px 벗어나 있습니다', moved=False), rules.CUP_NOT_FOUND),
    (why(1, '사진에서 컵을 찾지 못했습니다. 여러 개를 넣을 때는', moved=False), rules.CUP_NOT_FOUND),
    (why(1, '컵 밖에 큐브가 6개 있어야 하는데 5개 보입니다', moved=False), rules.PICK_REFUSED),
    (why(3, '관문', moved=False), rules.ARM_NOT_READY),
    ({'code': 1, 'words': '팔이 꺼져 있습니다'}, rules.PICK_REFUSED)])
def test_real_look_refused(real, dry, code):
    real.plan(dry=dry)
    with pytest.raises(rules.Refused) as raised:
        real.look(FRESH, 2)
    assert raised.value.code == code and raised.value.detail


@pytest.mark.parametrize('pick, ice_before, code, placed, sure, fresh', [
    (why(1, '집게가 비어 있습니다'), REST, rules.GRIP_FAILED, 0, False, False),
    (why(1, '사진이 다름', unsure=1), REST, rules.PLACE_UNCONFIRMED, 0, False, False),
    (why(4, '도착하지 않음'), REST, rules.ARM_STOPPED, 0, False, False),
    (why(1, '범위 밖', moved=False), FRESH, rules.PICK_REFUSED, 0, True, True),      # nothing touched
    (why(1, '기록이 없음', moved=False), REST, rules.PICK_REFUSED, 0, False, False),
    ({'code': 1, 'words': '팔이 꺼져 있습니다'}, REST, rules.PICK_REFUSED, 0, True, False),
    ({**why(4, '도착하지 않음', placed=1), 'silent': True}, REST, rules.ARM_STOPPED, 1, False, False)])
def test_real_take_failed(real, pick, ice_before, code, placed, sure, fresh):
    real.plan(pick=pick)
    taken = real.take(ice_before)
    assert (taken.error.code, taken.placed, taken.sure, taken.fresh) == (code, placed, sure, fresh)


def test_real_take_counts_must_agree(real):
    real.plan(pick={'code': 0, 'result': result(piles=[{'high': 2}])})
    taken = real.take(FRESH)
    assert taken.placed == 1 and not taken.error and not taken.sure


def test_real_old_result_is_not_taken_for_this_one(real):
    real.plan(pick={'code': 0, 'result': result()})
    real.take(REST)
    real.plan(pick={'code': 1, 'words': '팔이 꺼져 있습니다'})
    assert real.take(REST).placed == 0


@pytest.mark.parametrize('stopped_by', ['timeout', 'abort'])
def test_real_stopped_under_way(real, stopped_by):
    real.plan(pick={'code': 0, 'hang': True, 'result': result(1)})
    if stopped_by == 'abort':
        threading.Thread(target=lambda: (time.sleep(1.0), real.abort()), daemon=True).start()
    else:
        real.cfg['cube_timeout_s'] = 1.0
    taken = real.take(REST)
    assert taken.error.code == (rules.ARM_TIMEOUT if stopped_by == 'timeout' else rules.ARM_STOPPED)
    assert not taken.sure
    assert signal.getsignal(signal.SIGINT) is signal.default_int_handler


def test_real_move_clear_is_only_by_a_person(real):
    assert not real.moves_alone_to_clear
    real.plan(move=0)
    real.move_clear()
    assert real.calls()[-1][:3] == ['skill', 'move_joints', '0.00000']
