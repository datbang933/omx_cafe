"""Unit tests for the SPEC-200 monitor. No ROS graph is needed."""
import csv
from io import StringIO
import json
from pathlib import Path
import sys
from types import SimpleNamespace

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import dxl_monitor as dxl  # noqa: E402


MOTORS = dxl.motor_list(['left'])
XL430, XL330, LEADER = MOTORS[0], MOTORS[3], MOTORS[6]
T0 = '2026-12-04T08:00:00+00:00'
T1 = '2026-12-04T08:00:01+00:00'
T2 = '2026-12-04T08:00:02+00:00'


def samples(motors, temp=30):
    cycle = dxl.Cycle(motors)
    for motor in motors:
        cycle.sample(motor, 'temp_c', temp)
        cycle.sample(motor, 'hw_error', 0)
        cycle.sample(motor, 'voltage_v', 5.0)
        if motor.effort:
            cycle.sample(motor, motor.effort, 0)
    return cycle


def test_motor_list():
    """TC-MON-003-01"""
    motors = dxl.motor_list(['right', 'left'], no_leader=True)
    assert [(m.set, m.id) for m in motors] == [
        (name, i) for name in ('left', 'right') for i in range(11, 17)]
    assert [m.id for m in MOTORS] == [*range(11, 17), *range(1, 7)]
    assert MOTORS[5].joint == MOTORS[-1].joint == 'gripper_joint_1'
    assert [m.effort for m in MOTORS] == ['load_pct'] * 3 + ['current_ma'] * 3 + [None] * 6


def test_period_extremes():
    """TC-MON-004-01"""
    cycle = dxl.Cycle([XL430])
    for field, values in [('temp_c', [40, 42, 41]), ('load_pct', [-80, 5]),
                          ('voltage_v', [12.0, 11.6])]:
        for value in values:
            cycle.sample(XL430, field, value)
    for hw, comm in [(1, 0), (32, -5), (0, 0)]:
        cycle.state([XL430], SimpleNamespace(id=[15, 11], dxl_hw_state=[4, hw], comm_state=comm))
    row, = cycle.finish(T0)
    assert [row[k] for k in dxl.FIELDS[5:]] == [42, -80, 'na', 33, 11.6, 0]
    assert dxl.pick('current_ma', -400, 302) == -400


def test_missing_temperature():
    """TC-MON-005-01"""
    cycle = samples([XL430], temp=None)
    row, = cycle.finish(T0)
    assert row['temp_c'] is None and row['comm_ok'] == 0
    assert not dxl.cooled([row])
    cycle = samples([XL430])
    cycle.state([XL430], SimpleNamespace(id=[12, 11], dxl_hw_state=[0], comm_state=0))
    assert cycle.finish(T0)[0]['comm_ok'] == 0


def test_record_two_periods(tmp_path):
    """TC-MON-006-01"""
    path = tmp_path / 'sessions.csv'
    seen, alerts = [], []
    with path.open('x', encoding='utf-8', newline='') as stream:
        def status(data):
            # A separate reader can already see this entire period.
            with path.open(encoding='utf-8', newline='') as reader:
                seen.append((data, list(csv.DictReader(reader))))
        recorder = dxl.Recorder(stream, dxl.AlarmState(alerts.append), status)
        recorder.record(samples([XL430, XL330, LEADER]), T0)
        recorder.record(samples([XL430, XL330, LEADER], temp=None), T1)
    assert [len(rows) for _, rows in seen] == [3, 6]
    assert tuple(seen[-1][1][0]) == dxl.FIELDS
    assert [row['id'] for row in seen[-1][1]] == ['11', '14', '1'] * 2
    assert seen[0][0]['alarm'] is False
    assert seen[1][0]['reasons'] == ['comm_error']
    assert seen[1][1][-1]['temp_c'] == ''
    assert seen[1][1][-1]['current_ma'] == seen[1][1][-1]['load_pct'] == 'na'
    assert json.loads(json.dumps(seen[1][0]))['motors'][0]['temp_c'] is None


def test_overheat_once_per_motor():
    """TC-MON-007-01"""
    events = []
    alarms = dxl.AlarmState(events.append)
    for temp in (59, 60, 61):
        alarms.observe(samples([XL430, LEADER], temp).finish(T0))
        assert len(events) == (0 if temp == 59 else 2)
    assert [(e['arm'], e['reason'], e['value']) for e in events] == [
        ('follower', 'overheat', 60), ('leader', 'overheat', 60)]


def test_hardware_error():
    """TC-MON-007-02"""
    for hw in (0, 1, 32):
        events = []
        cycle = samples([XL430])
        cycle.sample(XL430, 'hw_error', hw)
        alarms = dxl.AlarmState(events.append)
        alarms.observe(cycle.finish(T0))
        alarms.observe(samples([XL430]).finish(T1))
        assert [e['reason'] for e in events] == (['hw_error'] if hw else [])
        assert bool(alarms.active) == bool(hw)


def test_read_and_write_errors():
    """TC-MON-007-03"""
    class BrokenStream(StringIO):
        def flush(self):
            if T0 in self.getvalue():
                raise OSError('disk full')

    events, status = [], []
    recorder = dxl.Recorder(BrokenStream(), dxl.AlarmState(events.append), status.append)
    with pytest.raises(OSError):
        recorder.record(samples([XL430], temp=None), T0)
    assert [e['reason'] for e in events] == ['comm_error', 'record_error']
    assert events[-1]['id'] is None and events[0]['id'] == 11
    assert not status


def test_restart_after_cooling(tmp_path):
    """TC-MON-007-04"""
    motors = [XL430, LEADER]

    def session():
        history, alarms = dxl.HeatHistory(tmp_path, motors), dxl.AlarmState(lambda e: None)

        def tick(temp, leader_temp):
            cycle = samples(motors, temp=temp)
            cycle.rows[LEADER]['temp_c'] = leader_temp
            dxl.Recorder(StringIO(), alarms, lambda data: None).record(cycle, T0, history)
            return {e['reason'] for e in alarms.active.values()}
        return tick

    tick = session()
    assert tick(60, 35) == {'overheat'}
    assert tick(40, 39) == {'overheat'}
    assert tick(39, 39) == {'overheat'}
    assert 'overheat' in session()(39, None)
    assert 'overheat' in session()(40, 39)
    assert not session()(39, 39)
    assert not session()(45, 45)


def test_watch_gap():
    """TC-MON-008-01"""
    for period in (1.0, 2.0):
        for last, base in ((None, 2.0), (10.0, 10.0)):
            threshold = base + 3 * period
            for delta, gap in ((-0.01, False), (0, True), (0.01, True)):
                assert dxl.is_gap(threshold + delta, last, 2.0, period, 3) == gap


def trial_log(path):
    motors = [XL430, XL330, LEADER]
    with path.open('x', encoding='utf-8', newline='') as stream:
        recorder = dxl.Recorder(stream, dxl.AlarmState(lambda e: None), lambda status: None)
        # Wall-clock order differs from file order. Keep valid cells of partial reads.
        for stamp, temp, load, current, voltage in [(T2, None, 3, 8, 4.9), (T0, 30, -82, -300, 5),
                                                    (T1, 37, 5, -4, 4.7)]:
            cycle = samples(motors, temp=temp)
            cycle.sample(XL430, 'load_pct', load)
            cycle.sample(XL330, 'current_ma', current)
            cycle.sample(XL430, 'voltage_v', voltage)
            cycle.sample(LEADER, 'temp_c', 55)
            if stamp != T2:
                cycle.sample(XL430, 'hw_error', 32)
            recorder.record(cycle, stamp)


def test_trial_summary(tmp_path, capsys):
    """TC-MON-010-01"""
    path = tmp_path / 'motors.csv'
    trial_log(path)
    args = ['summary', str(path), '--from', '2026-12-04T17:00:00+09:00', '--to', T2, '--format']
    assert dxl.main([*args, 'motors-csv', '--trial-id', 's2-001']) == 0
    rows = list(csv.reader(StringIO(capsys.readouterr().out)))
    assert rows == [
        ['s2-001', 'left', 'follower', 'joint1', '30.0', T0, '37.0', T1, '37.0', '82.0', 'na', '4.7', '3'],
        ['s2-001', 'left', 'follower', 'joint4', '30.0', T0, '37.0', T1, '37.0', 'na', '300.0', '5.0', '1'],
        ['s2-001', 'left', 'leader', 'joint1', '55.0', T0, '55.0', T2, '55.0', 'na', 'na', '5.0', '1']]
    assert dxl.main([*args, 'eval-row']) == 0
    assert capsys.readouterr().out.strip() == '55.0,82.0,300.0'
    rows = dxl.summarize(path, T2, T2, 's2-001')
    assert all(rows[0][key] is None for key in ('start_temp_c', 'start_temp_time', 'end_temp_c',
                                                'end_temp_time', 'max_temp_c'))


def test_invalid_summary(tmp_path, capsys):
    """TC-MON-011-01"""
    path = tmp_path / 'motors.csv'
    trial_log(path)
    assert dxl.main(['summary', str(path), '--from', T0, '--format', 'eval-row']) == 1
    assert '명령 인자' in capsys.readouterr().err
    for trial in ('na', 'trial id', '한글'):
        assert dxl.main(['summary', str(path), '--from', T0, '--to', T1, '--format', 'motors-csv',
                         '--trial-id', trial]) == 1
        assert 'trial-id' in capsys.readouterr().err
    for file, start, end in [(path.with_name('missing'), T0, T1), (path, T2, T1),
                             (path, T0[:10], T1), (path, 'bad-date', T2),
                             (path, T2.replace('04T', '05T'), T2.replace('04T', '05T'))]:
        assert dxl.main(['summary', str(file), '--from', start, '--to', end, '--format', 'eval-row']) == 1
        output = capsys.readouterr()
        assert '오류' in output.err and not output.out
    with path.open('w', newline='') as stream:
        recorder = dxl.Recorder(stream, dxl.AlarmState(lambda e: None), lambda data: None)
        recorder.record(dxl.Cycle([XL430]), T0)
    with pytest.raises(ValueError, match='유효한'):
        dxl.summarize(path, T0, T2, 'trial')


def test_sequential_service_reads():
    pending, requests, queued = [], [], {}
    motors = [XL430, XL330, LEADER]

    class Client:
        def __init__(self, arm):
            self.arm = arm

        def call_async(self, request):
            assert not pending
            assert request.timeout_sec == 0.001
            key = self.arm, request.id, request.item_name
            requests.append(key)
            pending.append(key)
            return key

    raw = {'Present Temperature': 36, 'Present Current': 65536 - 400,
           'Present Input Voltage': 117, 'Present Load': 65536 - 810}

    def wait(key):
        assert pending.pop() == key
        old = queued.get(key)
        queued[key] = raw[key[-1]]
        return SimpleNamespace(result=old is not None, item_data=old or 0)

    clients = {('left', arm): Client(arm) for arm in ('leader', 'follower')}
    unavailable = set()
    def read(arm, client, request):
        return wait(client.call_async(request))

    previous = None
    for current_temp, expected in ((36, None), (33, 36), (30, 33)):
        raw['Present Temperature'] = current_temp
        dxl.read_registers(motors, previous, clients, SimpleNamespace, read,
                           unavailable, set(clients))
        if previous is not None:
            assert all(row['temp_c'] == expected and row['voltage_v'] == 11.7
                       for row in previous.rows.values())
            assert previous.rows[XL430]['load_pct'] == -81
            assert previous.rows[XL330]['current_ma'] == -400
        previous = dxl.Cycle(motors)
    assert len(requests) == 3 * (3 + 3 + 2)
    assert requests[:8] == requests[8:16] == requests[16:]
    assert not unavailable


def test_unanswered_request_stops_all_clients():
    requests = []

    def send(request):
        requests.append(request)
        return object()

    def read(arm, client, request):
        client.call_async(request)
        raise TimeoutError

    with pytest.raises(TimeoutError):
        dxl.read_registers(MOTORS, None, {('left', 'follower'): SimpleNamespace(call_async=send)},
                           SimpleNamespace, read, set(), set())
    assert len(requests) == 1


def test_pair_typed_endpoints():
    arms = [('left', 'leader'), ('left', 'follower'), ('right', 'leader'), ('right', 'follower')]
    parents = ['/left/omx_l', '/left/dynamixel_hardware_interface', '/right/leader/new', '/right/custom']
    topics = [(p + '/states', [dxl.TOPIC_TYPE]) for p in parents]
    services = [(p + '/read', [dxl.SERVICE_TYPE]) for p in parents]
    assert dxl.pair_endpoints(arms, topics + [('/left/noise', ['other'])], services) == {
        arm: (p + '/states', p + '/read') for arm, p in zip(arms, parents)}
    for ts, ss in [(topics[:-1], services), (topics, services + [('/left/omx_l/extra', [dxl.SERVICE_TYPE])]),
                   (topics, [('/right/different/get', [dxl.SERVICE_TYPE]), *services[:-1]])]:
        with pytest.raises(ValueError, match='모터 인터페이스'):
            dxl.pair_endpoints(arms, ts, ss)
    root = '/dynamixel_hardware_interface/'
    pair = ([(root + 'sample', [dxl.TOPIC_TYPE])], [(root + 'get', [dxl.SERVICE_TYPE])])
    assert dxl.pair_endpoints([arms[1]], *pair)[arms[1]] == (root + 'sample', root + 'get')
    with pytest.raises(ValueError):
        dxl.pair_endpoints([arms[1], arms[3]], *pair)


def test_missing_or_unconfirmed_service_values():
    motors = [XL430]
    clients = {('left', 'follower'): object()}
    unavailable = set()
    requests = []

    def read(arm, client, request):
        requests.append(request.item_name)
        return SimpleNamespace(result=request.item_name != 'Present Temperature', item_data=100)

    first = dxl.Cycle(motors)
    dxl.read_registers(motors, first, clients, SimpleNamespace, read, unavailable, set())
    assert first.rows[XL430]['load_pct'] is None
    assert first.rows[XL430]['temp_c'] is None
    assert unavailable == {(XL430, 'temp_c')}
    requests.clear()
    second = dxl.Cycle(motors)
    dxl.read_registers(motors, second, clients, SimpleNamespace, read, unavailable, set(clients))
    assert requests == ['Present Input Voltage', 'Present Load']
    assert second.rows[XL430]['load_pct'] == 10
    assert second.finish(T1)[0]['comm_ok'] == 0


def test_run_keeps_registers_and_topic_in_same_period(tmp_path, monkeypatch):
    clock = SimpleNamespace(seconds=0.0)
    statuses, requests, queued, pending = [], [], {}, []
    rclpy = SimpleNamespace(ok=lambda: len(statuses) < 2)
    monkeypatch.setattr(dxl.time, 'monotonic', lambda: clock.seconds)
    monkeypatch.setattr(dxl, 'now_stamp', lambda: (T0, T1, T2, T2)[int(clock.seconds)])
    monkeypatch.setitem(sys.modules, 'dynamixel_interfaces.msg', SimpleNamespace(DynamixelState=object))
    monkeypatch.setitem(sys.modules, 'dynamixel_interfaces.srv', SimpleNamespace(
        GetDataFromDxl=SimpleNamespace(Request=SimpleNamespace)))

    class Node:
        def get_clock(self):
            return SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=int(clock.seconds * 1e9)))

        def get_topic_names_and_types(self):
            return [('/left/telemetry', [dxl.TOPIC_TYPE])]

        def get_service_names_and_types(self):
            return [('/left/read', [dxl.SERVICE_TYPE])]

        def count_publishers(self, topic):
            return 1

        def count_services(self, service):
            return 1

        def create_subscription(self, typ, topic, callback, depth):
            self.on_state = callback

        def create_publisher(self, typ, topic, depth):
            def publish(message):
                if topic == dxl.STATUS:
                    statuses.append(json.loads(message.data))
            return SimpleNamespace(publish=publish)

        def create_client(self, typ, service):
            def call(request):
                key = request.id, request.item_name
                assert not pending
                assert request.timeout_sec == 0.001
                pending.append(key)
                requests.append(key)
                old = queued.get(key)
                queued[key] = 30 + int(clock.seconds)
                return SimpleNamespace(done=lambda: not pending, result=lambda: SimpleNamespace(
                    result=old is not None, item_data=old))
            return SimpleNamespace(call_async=call)

    node = Node()

    def spin(node, timeout_sec):
        if pending:
            clock.seconds += min(timeout_sec, 0.005)
            pending.pop()
            return
        before = int(clock.seconds)
        clock.seconds += timeout_sec
        # The last state published strictly inside this period arrives before closing it.
        stamp = SimpleNamespace(sec=before, nanosec=990_000_000)
        node.on_state(SimpleNamespace(id=list(range(11, 17)), dxl_hw_state=[before] * 6,
                                      comm_state=0, header=SimpleNamespace(stamp=stamp)))

    rclpy.spin_once = spin
    args = SimpleNamespace(sets=['left'], no_leader=True, period_s=1.0, discovery_timeout=2,
                           out=tmp_path)
    dxl.run(args, rclpy, node, SimpleNamespace)
    assert len(requests) == 3 * 18
    assert [data['time'] for data in statuses] == [T1, T2]
    assert [(data['motors'][0]['temp_c'], data['motors'][0]['hw_error'], data['alarm'])
            for data in statuses] == [(30, 0, False), (31, 1, True)]
    assert all(row['comm_ok'] for data in statuses for row in data['motors'])
    path, = (tmp_path / 'monitor').glob('*.csv')
    with path.open() as stream:
        assert len(list(csv.DictReader(stream))) == 12
