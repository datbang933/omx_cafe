"""Our OMX node with the pretended CafeOS, robot arm and Pinky of the shared package, over real ROS 2.

Skipped without ROS 2 and the built shared package: ./omx cafeos test runs it. No arm: FakeArm.
Own ROS_DOMAIN_IDs, never the team's 67, this PC only.
"""
import json
import os
import subprocess
import sys
import threading
import time

import pytest

os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
os.environ['ROS_DOMAIN_ID'] = '59'
pytest.importorskip('rclpy')
pytest.importorskip('cafe_interfaces')
pytest.importorskip('cafe_common')

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))

import rclpy  # noqa: E402
from cafe_common import messages, names, recipes  # noqa: E402
from cafe_common.fake.arm import FakeArm as FakeRobotArm  # noqa: E402
from cafe_common.fake.cafeos import FakeCafeOS  # noqa: E402
from cafe_common.fake.serving import FakeServing  # noqa: E402
from cafe_interfaces.action import JsonTask  # noqa: E402
from cafe_interfaces.srv import JsonCall  # noqa: E402
from rclpy.action import ActionClient  # noqa: E402
from rclpy.executors import MultiThreadedExecutor  # noqa: E402
from rclpy.parameter import Parameter  # noqa: E402
from std_msgs.msg import String  # noqa: E402

import cafeos_control as control  # noqa: E402
import cafeos_node  # noqa: E402
import cafeos_rules as rules  # noqa: E402
from cafeos_arm import FakeArm  # noqa: E402
from cafeos_store import Store  # noqa: E402

PLACE = 'LOC-ASSIST-01'


class Cafe:
    domain = 70

    def __init__(self, folder, **arm):
        Cafe.domain += 1
        assert 70 < Cafe.domain <= 101
        rclpy.init(domain_id=Cafe.domain)
        self.folder, self.cfg = str(folder), rules.load_config()
        self.robot, self.serving, self.cafeos = FakeRobotArm(), FakeServing(), FakeCafeOS()
        for node in (self.robot, self.serving):
            node.set_parameters([Parameter('step_sec', value=0.05)])
        self.robot_tasks = []
        do = self.robot.execute_task
        self.robot.execute_task = lambda goal, *a: (self.robot_tasks.append(goal['task']), do(goal, *a))[1]
        self.client = rclpy.create_node('test_client')
        self.orders, self.omx_states = [], []
        self.client.create_subscription(
            String, names.ORDER_STATUS, lambda m: self.orders.append(messages.parse_order_status(m.data)), 10)
        self.client.create_subscription(
            String, names.OMX_STATUS, lambda m: self.omx_states.append(messages.parse_robot_status(m.data)), 10)
        self.order_client = self.client.create_client(JsonCall, names.ORDER_SERVICE)
        self.omx_client = ActionClient(self.client, JsonTask, names.OMX_TASK)
        self.executor = MultiThreadedExecutor(12)
        for node in (self.robot, self.serving, self.cafeos, self.client):
            self.executor.add_node(node)
        self.start_omx(**arm)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()
        assert self.order_client.wait_for_service(10) and self.omx_client.wait_for_server(10)
        self.until(lambda: self.omx_states)

    def start_omx(self, **arm):
        self.arm = FakeArm(**{'step_sec': 0.1, **arm})
        self.store = Store(self.folder)
        self.omx = cafeos_node.OmxNode(self.arm, self.store, self.cfg)
        self.server = control.serve(self.folder, self.omx.command)
        self.executor.add_node(self.omx)

    def stop_omx(self):
        self.server.close()
        self.executor.remove_node(self.omx)
        self.omx.destroy_node()
        self.store.close()

    def say(self, *words):
        return control.ask(self.folder, words)

    @staticmethod
    def until(what, seconds=15):
        end = time.time() + seconds
        while not what():
            assert time.time() < end, '기다리다 끝남'
            time.sleep(0.02)

    def order(self, menu='RCP-COLDBREW', *options):
        text = messages.make_order(menu, 'TABLE-01', [{'code': c, 'count': 1} for c in options])
        future = self.order_client.call_async(JsonCall.Request(request=text))
        self.until(future.done)
        order_id = messages.parse_order_response(future.result().response)['order_id']
        ends = (names.DONE, names.HOLD)
        self.until(lambda: any(o['order_id'] == order_id and o['state'] in ends for o in self.orders), 30)
        return next(o for o in self.orders if o['order_id'] == order_id and o['state'] in ends)

    def send(self, text):
        future = self.omx_client.send_goal_async(JsonTask.Goal(goal=text))
        self.until(future.done)
        return future.result()

    def answer(self, handle):
        future = handle.get_result_async()
        self.until(future.done)
        return messages.parse_result(future.result().result.result)

    def task(self, task, order='ORD-T', **fields):
        return self.answer(self.send(messages.make_task(order, task, location=PLACE, **fields)))

    def close(self):
        self.executor.shutdown()
        self.thread.join(5)
        self.stop_omx()
        for node in (self.robot, self.serving, self.cafeos, self.client):
            node.destroy_node()
        rclpy.try_shutdown()


@pytest.fixture
def cafe(tmp_path):
    made = []

    def make(ice='3', **arm):
        item = Cafe(tmp_path, **arm)
        made.append(item)
        if ice:
            assert item.say('ice', ice)['ok']
        return item
    yield make
    for item in made:
        item.close()


@pytest.fixture
def recipe_60(monkeypatch):
    """The recipe proposed to the team, in memory only."""
    for item in recipes.load('recipes').values():
        for step in item['steps']:
            if step['material'] == 'MAT-010':
                monkeypatch.setitem(step, 'qty', 60)


def test_order_to_the_end_with_60_g(cafe, recipe_60):
    c = cafe()
    assert c.order()['state'] == names.DONE
    assert c.store.ice['piles'] == [2, 2]
    assert c.robot_tasks == [names.BRING, names.MAKE, names.LOAD]
    assert c.arm.log == ['look', 'take', 'take']
    assert c.order('RCP-COLDBREW', 'OPT-LESS-ICE')['state'] == names.DONE       # 30 g, one cube
    assert c.store.cubes == 3
    assert c.order('RCP-COLDBREW', 'OPT-NO-ICE')['state'] == names.DONE
    assert c.store.cubes == 3
    assert [s['state'] for s in c.omx_states if s['state'] == names.ERROR] == []


def test_todays_recipe_holds_because_we_tell_the_truth(cafe):
    c = cafe()
    end = c.order()
    assert (end['state'], end['error']) == (names.HOLD, 'AMOUNT_OUT_OF_RANGE')
    result = json.loads(next(iter(c.omx._history.values()))[1])
    assert result['used'] == [{'material': 'MAT-010', 'qty': 60, 'unit': 'g'}]


def test_no_ice_is_told_before_the_cup_is_asked_for(cafe, recipe_60):
    c = cafe(ice=None)
    end = c.order()
    assert (end['state'], end['error']) == (names.HOLD, rules.ICE_EMPTY)
    assert c.robot_tasks == [] and c.arm.log == []
    c.until(lambda: c.omx_states[-1]['state'] == names.ERROR)
    assert c.say('ice', '1', '2')['ok'] and c.say('reset')['ok']
    c.until(lambda: c.omx_states[-1]['state'] == names.IDLE)


@pytest.mark.parametrize('fail, code, placed, left', [
    ('cup', rules.CUP_NOT_FOUND, None, 6), ('grip:1', rules.GRIP_FAILED, 0, 6),
    ('grip:2', rules.GRIP_FAILED, 1, 5), ('refuse:2', rules.PICK_REFUSED, 1, 5)])
def test_arm_failure(cafe, recipe_60, fail, code, placed, left):
    c = cafe(fail=fail)
    end = c.order()
    assert (end['state'], end['error']) == (names.HOLD, code)
    assert c.robot_tasks == [names.BRING]
    detail = json.loads(next(iter(c.omx._history.values()))[1])['detail']
    assert placed is None or f'2개 중 {placed}개({placed * 30} g)' in detail
    assert c.store.cubes == left
    # Only a person gets it going again, and only after telling the ice and clearing the arm.
    assert c.task(names.CLEAR, item=names.CUP)['error'] == 'ROBOT_ERROR'
    if fail.startswith('grip'):
        assert not c.say('reset')['ok'] and '얼음' in c.say('reset')['text']
        assert c.say('ice', '3', '2')['ok']
        assert not c.say('reset')['ok'] and 'ready' in c.say('reset')['text']
        assert c.say('ready')['ok']
    assert c.say('reset')['ok']
    assert c.task(names.CLEAR, 'ORD-U', item=names.CUP)['success']


def test_arm_not_ready_before_the_cup(cafe, recipe_60):
    c = cafe(fail='not_ready')
    assert c.order()['error'] == rules.ARM_NOT_READY
    assert c.robot_tasks == []


def add_text(c, order_id):
    """ADD as part of an order CafeOS knows about, so that our request for the cup is let through."""
    text = messages.make_task(order_id, names.ADD, steps=[{'material': 'MAT-010', 'qty': 60, 'unit': 'g'}], location=PLACE)
    c.cafeos._active[names.OMX_TASK] = f'{order_id}-ADD'
    return text


def test_same_task_runs_once_and_after_a_restart(cafe):
    c = cafe()
    text = add_text(c, 'ORD-1')
    first = c.answer(c.send(text))
    assert first['success'] and c.store.cubes == 4
    assert c.answer(c.send(text)) == first
    c.stop_omx()
    c.start_omx()
    c.until(lambda: c.omx_client.server_is_ready())
    time.sleep(0.5)
    assert c.answer(c.send(text)) == first
    assert c.arm.log == [] and c.store.cubes == 4
    changed = messages.make_task('ORD-1', names.ADD, steps=[{'material': 'MAT-010', 'qty': 30, 'unit': 'g'}], location=PLACE)
    assert c.answer(c.send(changed))['error'] == 'TASK_ID_CONFLICT'


def test_error_outlives_a_restart(cafe):
    c = cafe(fail='grip:1')
    assert c.answer(c.send(add_text(c, 'ORD-1')))['error'] == rules.GRIP_FAILED
    c.stop_omx()
    c.start_omx()
    time.sleep(0.5)
    assert c.answer(c.send(add_text(c, 'ORD-2')))['error'] == 'ROBOT_ERROR'
    assert c.arm.log == []


def test_cancel_finishes_the_cube_under_way(cafe):
    c = cafe(step_sec=0.8)
    handle = c.send(add_text(c, 'ORD-1'))
    c.until(lambda: 'take' in c.arm.log)
    c.until(handle.cancel_goal_async().done)
    result = c.answer(handle)
    assert result['error'] == rules.CANCELLED and '2개 중 1개(30 g)' in result['detail']
    assert c.arm.log.count('take') == 1 and c.arm.is_clear()
    assert c.store.ice == {'piles': [2, 2, 1], 'fresh': False, 'sure': True}
    assert c.say('reset')['ok']                    # nothing to clear up in the ice


def test_cancel_while_the_cup_is_coming(cafe):
    c = cafe()
    c.robot.set_parameters([Parameter('step_sec', value=2.0)])
    handle = c.send(add_text(c, 'ORD-1'))
    c.until(lambda: c.robot_tasks)
    c.until(handle.cancel_goal_async().done)
    assert c.answer(handle)['error'] == rules.CANCELLED
    assert c.arm.log == [] and c.store.cubes == 6


def test_clear(cafe):
    c = cafe()
    assert c.task(names.CLEAR, 'ORD-1', item=names.CUP)['success'] and c.arm.log == []
    c.arm.clear = False
    assert c.task(names.CLEAR, 'ORD-2', item=names.CUP)['success'] and c.arm.log == ['clear']
    c.arm.clear, c.arm.moves_alone_to_clear = False, False            # as the real arm
    assert c.task(names.CLEAR, 'ORD-3', item=names.CUP)['error'] == rules.ARM_NOT_CLEAR
    assert c.arm.log == ['clear']


@pytest.mark.parametrize('task, fields', [
    (names.BRING, {'item': names.CUP}), (names.DECORATE, {'decoration': 'DECO-LEMON-SLICE'}), (names.CLEAR, {'item': 'MAT-010'})])
def test_unsupported(cafe, task, fields):
    c = cafe()
    assert c.task(task, **fields)['error'] == rules.UNSUPPORTED_TASK
    assert c.arm.log == [] and c.robot_tasks == []


def test_commands_wait_for_the_task(cafe):
    c = cafe(step_sec=0.5)
    handle = c.send(add_text(c, 'ORD-1'))
    c.until(lambda: 'take' in c.arm.log)
    assert not c.say('ice', '3')['ok'] and not c.say('reset')['ok']
    assert c.say('status')['ok']
    assert c.answer(handle)['success'] and c.store.cubes == 4
    for bad in (('ice',), ('ice', '4'), ('ice', '1', '3'), ('ice', 'x'), ('ice', '1', '2', '1')):
        assert not c.say(*bad)['ok']


# ---------- the program itself

NODE = os.path.join(os.path.dirname(HERE), 'cafeos_node.py')


def test_real_needs_a_person(tmp_path):
    done = subprocess.run([sys.executable, NODE, '--real', '--state-dir', str(tmp_path / 's')], stdin=subprocess.DEVNULL,
                          capture_output=True, text=True, timeout=30)
    assert done.returncode == 1 and '사람이 터미널에서' in done.stderr
    assert not (tmp_path / 's').exists()


def test_program_starts_stops_and_refuses_a_second_omx(tmp_path):
    env = dict(os.environ)
    first = subprocess.Popen([sys.executable, NODE, '--state-dir', str(tmp_path / 'a')], env=env, stdout=subprocess.PIPE, text=True)
    try:
        assert 'IDLE' in first.stdout.readline()
        second = subprocess.run([sys.executable, NODE, '--state-dir', str(tmp_path / 'b')], env=env,
                                capture_output=True, text=True, timeout=30)
        assert second.returncode == 1 and '이미' in second.stderr
    finally:
        first.send_signal(2)
        assert first.wait(15) == 0
