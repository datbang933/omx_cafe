#!/usr/bin/env python3
"""Record and summarize OMX motor telemetry (SPEC-200)."""
import argparse
import csv
from dataclasses import dataclass
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import re
import sys
import time

from config_tool import JOINTS

TOPIC_TYPE = 'dynamixel_interfaces/msg/DynamixelState'
SERVICE_TYPE = 'dynamixel_interfaces/srv/GetDataFromDxl'
STATUS = '/dxl_monitor/status'
ALARM = '/dxl_monitor/alarm'
REQUEST_TIMEOUT_S = 0.001
FIELDS = ('time', 'set', 'arm', 'id', 'joint', 'temp_c', 'load_pct', 'current_ma',
          'hw_error', 'voltage_v', 'comm_ok')
EVAL_FIELDS = ('max_temp_c', 'max_load_pct', 'max_current_ma')
SUMMARY_FIELDS = ('trial_id', 'set', 'arm', 'joint', 'start_temp_c', 'start_temp_time',
                  'end_temp_c', 'end_temp_time', *EVAL_FIELDS, 'min_voltage_v', 'error_periods')
ITEMS = {'temp_c': 'Present Temperature', 'voltage_v': 'Present Input Voltage',
         'load_pct': 'Present Load', 'current_ma': 'Present Current'}


@dataclass(frozen=True)
class Motor:
    set: str
    arm: str
    id: int
    joint: str

    @property
    def effort(self):
        if self.arm == 'follower':
            return 'load_pct' if self.id <= 13 else 'current_ma'
        return None


def motor_list(sets, no_leader=False):
    if not sets or len(set(sets)) != len(sets) or set(sets) - {'left', 'right'}:
        raise ValueError('세트 이름은 left, right 중에서 중복 없이 지정하세요.')
    return [Motor(name, arm, base + index, joint)
            for name in sorted(sets)
            for arm, base in [('follower', 11), ('leader', 1)]
            if arm == 'follower' or not no_leader
            for index, joint in enumerate(JOINTS)]


def units(field, raw):
    if field in ('current_ma', 'load_pct'):
        raw = (raw + 32768) % 65536 - 32768
    return raw / 10 if field in ('load_pct', 'voltage_v') else raw


def pick(field, old, value):
    if old is None:
        return value
    if field == 'hw_error':
        return old | value
    if field == 'voltage_v':
        return min(old, value)
    if field in ('load_pct', 'current_ma'):
        return max((old, value), key=abs)
    return max(old, value)


class Cycle:
    def __init__(self, motors):
        self.rows = {}
        for motor in motors:
            row = dict.fromkeys(FIELDS)
            row.update(set=motor.set, arm=motor.arm, id=motor.id, joint=motor.joint, comm_ok=1)
            for field in ('load_pct', 'current_ma'):
                if field != motor.effort:
                    row[field] = 'na'
            self.rows[motor] = row

    def sample(self, motor, field, value):
        row = self.rows[motor]
        if value is None:
            row['comm_ok'] = 0
        else:
            row[field] = pick(field, row[field], value)

    def state(self, motors, message):
        errors = dict(zip(message.id, message.dxl_hw_state))
        for motor in motors:
            self.sample(motor, 'hw_error', errors.get(motor.id))
            if message.comm_state != 0:
                self.rows[motor]['comm_ok'] = 0

    def finish(self, stamp):
        for row in self.rows.values():
            row['time'] = stamp
            if None in row.values():
                row['comm_ok'] = 0
        return list(self.rows.values())


def pair_endpoints(arms, topics, services):
    sets = {name for name, arm in arms}
    result, errors = {}, []
    for name, arm in arms:
        def candidates(graph, wanted):
            found = []
            for path, types in graph:
                parent = path.rsplit('/', 1)[0]
                parts = parent.strip('/').split('/')
                if wanted not in types:
                    continue
                if parts[0] != name and not (len(sets) == 1 and parent in
                                              ('/omx_l', '/dynamixel_hardware_interface')):
                    continue
                role = 'leader' if {'leader', 'omx_l'}.intersection(parts) else 'follower'
                if role == arm:
                    found.append(path)
            return found

        ts, ss = candidates(topics, TOPIC_TYPE), candidates(services, SERVICE_TYPE)
        if len(ts) == len(ss) == 1 and ts[0].rsplit('/', 1)[0] == ss[0].rsplit('/', 1)[0]:
            result[name, arm] = (ts[0], ss[0])
        else:
            errors.append(f'{name}/{arm} 토픽 {TOPIC_TYPE} {ts or "없음"}, '
                          f'서비스 {SERVICE_TYPE} {ss or "없음"}')
    if errors:
        raise ValueError('모터 인터페이스를 짝지을 수 없습니다. ' + ' / '.join(errors))
    return result


def read_registers(motors, previous, clients, request_type, read, unavailable, confirmed):
    """Each reply collects the preceding sweep and queues a read for the new one."""
    for motor in motors:
        arm = motor.set, motor.arm
        fields = ['temp_c', 'voltage_v']
        if motor.effort:
            fields.append(motor.effort)
        for field in fields:
            key = motor, field
            if key in unavailable:
                continue
            request = request_type()
            request.id, request.item_name = motor.id, ITEMS[field]
            # The hardware cannot read its newly queued item until this callback returns.
            request.timeout_sec = REQUEST_TIMEOUT_S
            response = read(arm, clients[arm], request)
            if previous is None:
                continue
            if not response.result:
                # Another enqueue would grow the buffer and make sample age ambiguous.
                unavailable.add(key)
            elif arm in confirmed:
                previous.sample(motor, field, units(field, response.item_data))


def now_stamp():
    return datetime.now(timezone.utc).isoformat(timespec='microseconds')


def cooled(rows):
    return bool(rows) and all(row['comm_ok'] and row['temp_c'] is not None
                              and row['temp_c'] < 40 for row in rows)


class AlarmState:
    def __init__(self, emit):
        self.active = {}
        self.emit = emit

    def latch(self, stamp, reason, value, row=None):
        event = {k: (row[k] if row else None) for k in ('set', 'arm', 'id')}
        key = (*event.values(), reason)
        if key not in self.active:
            event.update(time=stamp, reason=reason, value=value)
            self.active[key] = event
            self.emit(event)

    def observe(self, rows):
        for row in rows:
            if row['temp_c'] is not None and row['temp_c'] >= 60:
                self.latch(row['time'], 'overheat', row['temp_c'], row)
            if row['hw_error']:
                self.latch(row['time'], 'hw_error', row['hw_error'], row)
            if not row['comm_ok']:
                self.latch(row['time'], 'comm_error', 0, row)


class Recorder:
    def __init__(self, stream, alarms, status):
        self.stream, self.alarms, self.status = stream, alarms, status
        self.writer = csv.DictWriter(stream, FIELDS)
        self.writer.writeheader()
        stream.flush()

    def record(self, cycle, stamp, history=None):
        rows = cycle.finish(stamp)
        self.alarms.observe(rows)
        offset = None
        try:
            if history is not None:
                history.update(cycle, stamp, self.alarms)
            offset = self.stream.tell()
            self.writer.writerows(rows)
            self.stream.flush()
        except OSError as error:
            if offset is not None:
                try:
                    self.stream.seek(offset)
                    self.stream.truncate()
                except OSError:
                    pass
            self.alarms.latch(stamp, 'record_error', str(error))
            raise
        reasons = sorted({e['reason'] for e in self.alarms.active.values()})
        self.status(dict(time=stamp, alarm=bool(reasons), reasons=reasons, motors=rows))


def is_gap(now, last_status, started, period_s, gap_factor):
    return now - (started if last_status is None else last_status) >= gap_factor * period_s


def timestamp(value):
    if isinstance(value, str) and re.fullmatch(
            r'\d{4}-\d{2}-\d{2}T\d{2}:\d{2}:\d{2}(?:\.\d+)?(?:Z|[+-]\d{2}:\d{2})', value):
        try:
            return datetime.fromisoformat(value.replace('Z', '+00:00'))
        except ValueError:
            pass
    raise ValueError(f'시간대를 포함한 ISO 8601 시각이 필요합니다 ({value}).')


def numeric(row, field):
    if row[field] == '':
        return None
    value = float(row[field])
    if not math.isfinite(value):
        raise ValueError(f'{field} 값이 유한한 수가 아닙니다.')
    return value


def summarize(path, start, end, trial_id):
    first, last = timestamp(start), timestamp(end)
    if first > last:
        raise ValueError('시작 시각이 끝 시각보다 늦습니다.')
    motors = {(m.set, m.arm, str(m.id)): m for m in motor_list(['left', 'right'])}
    groups, times = {}, {}
    observed = False
    with path.open(encoding='utf-8', newline='') as stream:
        reader = csv.DictReader(stream, strict=True)
        if reader.fieldnames != list(FIELDS):
            raise ValueError('모터 기록의 열 이름 또는 순서가 다릅니다.')
        for row in reader:
            try:
                stamp = timestamp(row['time'])
                if not first <= stamp <= last:
                    continue
                motor = motors.get((row['set'], row['arm'], row['id']))
                if not motor or row['joint'] != motor.joint or None in row or None in row.values():
                    raise ValueError('모터 식별자 또는 열 개수가 잘못되었습니다.')
                if row['comm_ok'] not in ('0', '1'):
                    raise ValueError('comm_ok는 0 또는 1이어야 합니다.')
                if motor not in groups:
                    data = dict.fromkeys(SUMMARY_FIELDS)
                    data.update(trial_id=trial_id, set=motor.set, arm=motor.arm,
                                joint=motor.joint, error_periods=0)
                    groups[motor] = data
                data = groups[motor]
                for field, dest in [('temp_c', 'max_temp_c'), ('load_pct', 'max_load_pct'),
                                    ('current_ma', 'max_current_ma'), ('voltage_v', 'min_voltage_v')]:
                    if field in ('load_pct', 'current_ma') and field != motor.effort:
                        if row[field] != 'na':
                            raise ValueError(f'{field}에는 na가 필요합니다.')
                        data[dest] = 'na'
                        continue
                    value = numeric(row, field)
                    if value is None:
                        if row['comm_ok'] == '1':
                            raise ValueError(f'{field} 값이 빠졌습니다.')
                        continue
                    observed = True
                    if field == motor.effort:
                        value = abs(value)
                    data[dest] = pick(field, data[dest], value)
                    if field == 'temp_c':
                        for edge in ('start', 'end'):
                            old = times.get((motor, edge))
                            if old is None or (stamp < old if edge == 'start' else stamp > old):
                                times[motor, edge] = stamp
                                data[f'{edge}_temp_time'] = row['time']
                                data[f'{edge}_temp_c'] = value
                hw_error = int(row['hw_error']) if row['hw_error'] else None
                if hw_error is None and row['comm_ok'] == '1':
                    raise ValueError('hw_error 값이 빠졌습니다.')
                observed |= hw_error is not None
                data['error_periods'] += int(bool(hw_error) or row['comm_ok'] == '0')
            except ValueError as error:
                raise ValueError(f'{reader.line_num}번째 줄의 모터 기록 오류 ({error})') from error
    if not observed:
        raise ValueError('지정한 구간에 유효한 모터 기록이 없습니다.')
    return [groups[motor] for motor in motors.values() if motor in groups]


def summary(args):
    if args.format == 'motors-csv' and (args.trial_id == 'na' or not re.fullmatch(
            r'[!-~]+', args.trial_id or '')):
        raise ValueError('motors-csv에는 --trial-id로 ASCII 시도 ID를 지정하세요.')
    rows = summarize(args.file, args.start, args.end, args.trial_id)
    if args.format == 'motors-csv':
        csv.DictWriter(sys.stdout, SUMMARY_FIELDS).writerows(rows)
    else:
        csv.writer(sys.stdout).writerow(max((row[k] for row in rows if row[k] not in (None, 'na')),
                                            default=None) for k in EVAL_FIELDS)


def discover(node, rclpy, arms, timeout):
    deadline = time.monotonic() + timeout
    while rclpy.ok():
        try:
            endpoints = pair_endpoints(arms, node.get_topic_names_and_types(),
                                       node.get_service_names_and_types())
            for arm, (topic, service) in endpoints.items():
                count = node.count_publishers(topic)
                if count != 1:
                    raise ValueError(f'{arm[0]}/{arm[1]} 토픽 {topic}의 발행자가 {count}개입니다.')
                count = node.count_services(service)
                if count != 1:
                    raise ValueError(f'{arm[0]}/{arm[1]} 서비스 {service}의 서버가 {count}개입니다.')
            return endpoints
        except ValueError:
            if time.monotonic() >= deadline:
                raise
        rclpy.spin_once(node, timeout_sec=min(0.1, max(0, deadline - time.monotonic())))
    raise KeyboardInterrupt


def publisher(node, msg_type, topic):
    pub = node.create_publisher(msg_type, topic, 10)

    def publish(data):
        pub.publish(msg_type(data=json.dumps(data, ensure_ascii=False, separators=(',', ':'))))
    return publish


class HeatHistory:
    """Only a manual restart with a completely cool first cycle clears previous trips."""
    def __init__(self, folder, motors):
        self.markers = {m: folder / f'.overheat-{m.set}-{m.arm}-{m.id}' for m in motors}
        self.previous = {m for m, path in self.markers.items() if path.is_file()}

    def update(self, cycle, stamp, alarms):
        can_resume = cooled(cycle.rows.values())
        for motor in self.previous:
            if can_resume:
                self.markers[motor].unlink()
            else:
                row = cycle.rows[motor]
                alarms.latch(stamp, 'overheat', row['temp_c'], row)
        self.previous.clear()
        for motor, row in cycle.rows.items():
            if row['temp_c'] is not None and row['temp_c'] >= 60:
                if not self.markers[motor].exists():
                    self.markers[motor].touch(exist_ok=True)


def run(args, rclpy, node, string):
    from dynamixel_interfaces.msg import DynamixelState
    from dynamixel_interfaces.srv import GetDataFromDxl

    motors = motor_list(args.sets, args.no_leader)
    arms = {}
    for motor in motors:
        arms.setdefault((motor.set, motor.arm), []).append(motor)
    endpoints = discover(node, rclpy, arms, args.discovery_timeout)
    send_alarm = publisher(node, string, ALARM)

    def alarm(event):
        send_alarm(event)
        print('경고! 모터 경보', json.dumps(event, ensure_ascii=False), file=sys.stderr, flush=True)

    alarms = AlarmState(alarm)
    status = publisher(node, string, STATUS)
    clients = {}
    latest_state = {}
    booked_at = {}

    def state(group, message):
        stamp = message.header.stamp
        ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        if ns >= since_ns:
            latest_state[group] = ns
            active.state(arms[group], message)
            if message.comm_state or any(message.dxl_hw_state) or len(message.id) != len(arms[group]):
                rows = [dict(active.rows[m], time=now_stamp()) for m in arms[group]]
                alarms.observe(rows)

    for group, (topic, service) in endpoints.items():
        node.create_subscription(DynamixelState, topic,
                                 lambda msg, group=group: state(group, msg), 10)
        clients[group] = node.create_client(GetDataFromDxl, service)

    def read(arm, client, request):
        if time.monotonic() >= deadline:
            raise TimeoutError('모터 읽기 순회가 기록 주기를 넘겼습니다.')
        future = client.call_async(request)
        while rclpy.ok() and not future.done():
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise TimeoutError('모터 읽기 응답이 기록 주기 안에 도착하지 않았습니다.')
            rclpy.spin_once(node, timeout_sec=remaining)
        if not rclpy.ok():
            raise KeyboardInterrupt
        if time.monotonic() > deadline:
            raise TimeoutError('모터 읽기 응답이 기록 주기를 넘겼습니다.')
        response = future.result()
        if response is None:
            raise RuntimeError('모터 읽기 응답이 없습니다.')
        booked_at[arm] = node.get_clock().now().nanoseconds
        return response

    unavailable = set()
    folder = (args.out / 'monitor').resolve()
    if folder.is_relative_to(Path(__file__).resolve().parents[1]):
        raise ValueError('모터 기록 폴더는 저장소 밖이어야 합니다.')
    try:
        folder.mkdir(parents=True, exist_ok=True)
        history = HeatHistory(folder, motors)
        path = folder / (now_stamp().replace(':', '-') + '.csv')
        with path.open('x', newline='', encoding='utf-8') as stream:
            recorder = Recorder(stream, alarms, status)
            print(f'모터 기록 파일 {path}', flush=True)
            previous = previous_stamp = None
            confirmed = set()
            deadline = time.monotonic()
            while rclpy.ok():
                since_ns = node.get_clock().now().nanoseconds
                deadline += args.period_s
                active = Cycle(motors)
                latest_state.clear()
                booked_at.clear()
                try:
                    read_registers(motors, previous, clients, GetDataFromDxl.Request, read,
                                   unavailable, confirmed)
                except (RuntimeError, TimeoutError) as error:
                    # Leave uncollected items empty; never enqueue behind a lost response.
                    if previous is not None:
                        recorder.record(previous, previous_stamp, history)
                    else:
                        recorder.record(active, now_stamp(), history)
                    raise ValueError(f'모터 읽기를 계속할 수 없습니다 ({error}).') from error
                if previous is not None:
                    recorder.record(previous, previous_stamp, history)
                while rclpy.ok() and (remaining := deadline - time.monotonic()) > 0:
                    rclpy.spin_once(node, timeout_sec=remaining)
                # A subsequent hardware cycle must have had a chance to drain each arm's queue.
                confirmed = {arm for arm, ns in booked_at.items() if latest_state.get(arm, -1) > ns}
                previous, previous_stamp = active, now_stamp()
    except OSError as error:
        alarms.latch(now_stamp(), 'record_error', str(error))
        raise


def watch(args, rclpy, node, string):
    started = time.monotonic()
    last_received = last_stamp = None
    warned = False

    def check_gap(now):
        nonlocal warned
        if not warned and is_gap(now, last_received, started, args.period_s, args.gap_factor):
            warned = True
            print('경고! 모터 상태 기록이 끊겼습니다. 구동을 멈추세요.', file=sys.stderr, flush=True)

    def status(message):
        nonlocal last_received, last_stamp, warned
        try:
            data = json.loads(message.data)
            stamp = timestamp(data['time'])
            if not isinstance(data['alarm'], bool) or not isinstance(data['reasons'], list):
                raise ValueError
            motors = data['motors']
            if not isinstance(motors, list) or not motors:
                raise ValueError
            if last_stamp is not None and stamp <= last_stamp:
                return
            temps = [r['temp_c'] for r in motors if r['temp_c'] is not None]
            hottest = f'{max(temps)} °C' if temps else '측정값 없음'
            condition = '경고! ' + ', '.join(data['reasons']) if data['alarm'] else '정상'
        except (KeyError, TypeError, ValueError):
            print('경고! 모터 상태 메시지를 읽을 수 없습니다.', file=sys.stderr, flush=True)
            return
        received = time.monotonic()
        check_gap(received)
        last_received, last_stamp, warned = received, stamp, False
        print(f'{data["time"]}  {condition}  모터 {len(motors)}개  최고 온도 {hottest}', flush=True)

    def alarm(message):
        print(f'경고! 모터 경보 {message.data}', file=sys.stderr, flush=True)

    node.create_subscription(string, STATUS, status, 1)
    node.create_subscription(string, ALARM, alarm, 10)
    while rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.1)
        check_gap(time.monotonic())


class CommandParser(argparse.ArgumentParser):
    def error(self, message):
        raise ValueError(f'명령 인자를 확인하세요 ({message}).')


def main(argv=None):
    parser = CommandParser(description='OMX 모터 상태 기록과 감시')
    subs = parser.add_subparsers(dest='command', required=True)
    record = subs.add_parser('run', help='모터 상태를 읽어 기록')
    record.add_argument('--sets', nargs='+', required=True, metavar='SET', help='켠 세트 이름(left, right)')
    record.add_argument('--no-leader', action='store_true', help='팔로워만 읽기')
    record.add_argument('--out', type=Path, required=True, metavar='DATA_DIR', help='저장소 밖 데이터 폴더')
    record.add_argument('--discovery-timeout', type=float, default=30.0, help='인터페이스 탐색 시간(초, 기본 30)')
    monitor = subs.add_parser('watch', help='모터 상태와 끊김 경고 표시')
    for sub in (record, monitor):
        sub.add_argument('--period-s', type=float, default=1.0, help='기록 주기(1–2초, 기본 1)')
    monitor.add_argument('--gap-factor', type=float, default=3.0, help='끊김으로 판정하는 주기 수(기본 3)')
    report = subs.add_parser('summary', help='시도 구간의 모터 요약 출력')
    report.add_argument('file', type=Path)
    report.add_argument('--from', dest='start', required=True)
    report.add_argument('--to', dest='end', required=True)
    report.add_argument('--trial-id')
    report.add_argument('--format', required=True, choices=('motors-csv', 'eval-row'))
    argv = list(sys.argv[1:] if argv is None else argv)
    ros_args = []
    if '--ros-args' in argv:
        index = argv.index('--ros-args')
        ros_args, argv = argv[index:], argv[:index]
    try:
        args = parser.parse_args(argv)
    except ValueError as error:
        print(error, file=sys.stderr)
        return 1
    try:
        if args.command == 'summary':
            summary(args)
            return 0
        if not 1 <= args.period_s <= 2:
            raise ValueError('--period-s는 1.0 이상 2.0 이하로 지정하세요.')
        if args.command == 'run':
            motor_list(args.sets, args.no_leader)
            positive = args.discovery_timeout
        else:
            positive = args.gap_factor
        if not math.isfinite(positive) or positive <= 0:
            raise ValueError('탐색 시간과 끊김 배수는 양의 유한한 수여야 합니다.')

        import rclpy
        from rclpy.executors import ExternalShutdownException
        from std_msgs.msg import String

        rclpy.init(args=ros_args)
        node = rclpy.create_node('dxl_monitor' if args.command == 'run' else 'dxl_monitor_watch')
        try:
            (run if args.command == 'run' else watch)(args, rclpy, node, String)
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
        finally:
            node.destroy_node()
            rclpy.try_shutdown()
    except (ValueError, OSError, ImportError, csv.Error) as error:
        print(f'모터 {args.command} 오류 ({error})', file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
