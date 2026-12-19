#!/usr/bin/env python3
"""Move both followers to an episode pose of configs/poses.yaml, one set at a time (SPEC-300 4.5).

Before anything moves: the pose and both arms' values are read, no leader or
running policy trial sends commands, both followers report a joint1 that
passes the start check from fresh joint states, and the collision guard
reports both followers ready. On a real arm the operator confirms.

Each set gets a timed trajectory that starts at its fresh present pose and is
sent to the collision guard input. The next set moves only once all six joints
of the first are within the arrival tolerance. A guard rejection, hold or
stop, joint states that stop, or no arrival in time ends the command with the
reason and the next set does not move.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys
import time
from collections.abc import Sequence

try:
    from dual_arm import ARMS, JOINTS, get_pose, load_poses
    from dual_relay import command_input
    from policy_gate import DEFAULT_CONFIG, GATE_STATE_TOPIC, POSE_ACTIVE_TOPIC, load_config
except ImportError:  # pragma: no cover - package import fallback
    from scripts.dual_arm import ARMS, JOINTS, get_pose, load_poses
    from scripts.dual_relay import command_input
    from scripts.policy_gate import DEFAULT_CONFIG, GATE_STATE_TOPIC, POSE_ACTIVE_TOPIC, load_config

REPO = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))
DEFAULT_POSES = os.path.join(REPO, 'configs', 'poses.yaml')
GUARD_STATE_TOPIC = '/collision_guard/state'
GUARD_EVENTS_TOPIC = '/collision_guard/events'
GATE_NODE = 'policy_gate'
FIRST_POINT_S = 0.1        # the present pose, as the first point of each trajectory
POINT_SPACING_S = 0.5      # time between the points of a trajectory
MIN_DURATION_S = 1.0
INPUT_WAIT_S = 5.0         # how long the checks wait for joint states and the guard state
HEARTBEAT_S = 0.2
CONFIRM_WAIT_S = 60.0      # the confirmation question gives up after this


def confirmed(stream, wait_s: float = CONFIRM_WAIT_S) -> bool:
    """True when a line comes from stream within wait_s; False on end of input or no answer."""
    import select
    ready, _, _ = select.select([stream], [], [], wait_s)
    if not ready:
        return False
    return stream.readline() != ''


def build_trajectory(current: Sequence[float], target: Sequence[float], speed: float):
    """[(positions, seconds from start)]: the present pose first, then evenly timed points to target."""
    if len(current) != len(JOINTS) or len(target) != len(JOINTS):
        raise ValueError('a pose has six joint values')
    if not all(math.isfinite(v) for v in [*current, *target]) or not speed > 0:
        raise ValueError('poses and speed must be finite, speed above 0')
    largest = max(abs(t - c) for c, t in zip(current, target))
    duration = max(MIN_DURATION_S, largest / speed)
    steps = max(1, math.ceil(duration / POINT_SPACING_S))
    points = [(list(current), FIRST_POINT_S)]
    for k in range(1, steps):
        f = k / steps
        points.append(([c + (t - c) * f for c, t in zip(current, target)], FIRST_POINT_S + duration * f))
    points.append((list(target), FIRST_POINT_S + duration))
    return points


def arrived(current: Sequence[float], target: Sequence[float], tolerance_rad: float) -> bool:
    return all(abs(c - t) <= tolerance_rad for c, t in zip(current, target))


def event_failure(text: str, arm: str) -> str | None:
    """Why a /collision_guard/events message ends the move of arm, else None."""
    try:
        event = json.loads(text)
        kind, arms, reason = event['kind'], event['arms'], event['reason']
    except (ValueError, KeyError, TypeError):
        return f'충돌 방지 사건을 읽지 못했습니다: {text}'
    if kind == 'stop':
        return f'충돌 방지가 두 팔을 세웠습니다: {reason}'
    if arm in arms and kind in ('reject', 'hold'):
        word = '거부했습니다' if kind == 'reject' else '세웠습니다'
        return f'충돌 방지가 {arm} 명령을 {word}: {reason}'
    return None


def command_sources(publishers: Sequence[str], me: str) -> list[str]:
    """Other programs that publish to a collision guard input, the policy gate left aside."""
    return sorted({n for n in publishers if n not in (me, GATE_NODE)})


def gate_problem(text: str | None) -> str | None:
    """Why the policy gate state stops a pose move, else None."""
    if text is None:
        return '정책 명령 관문의 상태를 받지 못했습니다'
    try:
        state = json.loads(text)
    except ValueError:
        return f'정책 명령 관문의 상태를 읽지 못했습니다: {text}'
    if state.get('blocked'):
        return f'정책 명령 관문이 정지 미확인으로 막혀 있습니다: {state["blocked"]}'
    if state.get('active') or state.get('stopping'):
        return '정책이 두 팔을 움직이는 중입니다. 웹 화면에서 추론을 멈추세요'
    return None


class Mover:  # pragma: no cover - needs ROS

    def __init__(self, node, state_timeout_s):
        from sensor_msgs.msg import JointState
        from std_msgs.msg import String
        from trajectory_msgs.msg import JointTrajectory

        self.node = node
        self.String = String
        self.JointTrajectory = JointTrajectory
        self.state_timeout_s = state_timeout_s
        self.started = time.monotonic()
        self.pose = {arm: None for arm in ARMS}       # (time, six values) of the latest valid state
        self.guard_state = None
        self.gate_state = None
        self.events = []                              # (time, text)
        self.out = {arm: node.create_publisher(JointTrajectory, command_input(arm), 10) for arm in ARMS}
        self.active_pub = node.create_publisher(String, POSE_ACTIVE_TOPIC, 10)
        for arm in ARMS:
            node.create_subscription(JointState, f'/{arm}/joint_states',
                                     lambda m, a=arm: self.on_state(a, m), 10)
        node.create_subscription(String, GUARD_STATE_TOPIC, lambda m: setattr(self, 'guard_state', m.data), 10)
        node.create_subscription(String, GATE_STATE_TOPIC, self.on_gate, 10)
        node.create_subscription(String, GUARD_EVENTS_TOPIC,
                                 lambda m: self.events.append((time.monotonic(), m.data)), 100)
        node.create_timer(HEARTBEAT_S, self.heartbeat)
        self.heartbeat()

    def heartbeat(self):
        self.active_pub.publish(self.String(data=json.dumps({'node': self.node.get_name()})))

    def on_gate(self, msg):
        if time.monotonic() - self.started > 3 * HEARTBEAT_S:
            self.gate_state = msg.data

    def on_state(self, arm, msg):
        found = {}
        for name, value in zip(msg.name, msg.position):
            if name in JOINTS:
                if name in found:
                    return
                found[name] = value
        if len(found) == len(JOINTS):
            self.pose[arm] = (time.monotonic(), [float(found[j]) for j in JOINTS])

    def fresh(self, arm):
        entry = self.pose[arm]
        if entry is None or time.monotonic() - entry[0] > self.state_timeout_s:
            return None
        return entry[1]

    def spin(self, seconds, until=None):
        import rclpy
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.02)
            if until is not None and until():
                return True
        return until is not None and until()

    def send(self, arm, points):
        from builtin_interfaces.msg import Duration
        from trajectory_msgs.msg import JointTrajectoryPoint

        msg = self.JointTrajectory(joint_names=list(JOINTS))
        for positions, t in points:
            sec = int(t)
            msg.points.append(JointTrajectoryPoint(
                positions=[float(v) for v in positions],
                time_from_start=Duration(sec=sec, nanosec=int(round((t - sec) * 1e9)))))
        self.out[arm].publish(msg)


def checks(mover, node) -> list[str]:  # pragma: no cover - needs ROS
    from omx_collision_guard.joint1 import REASONS, check, guard_problems

    problems = []
    mover.spin(INPUT_WAIT_S, lambda: all(mover.fresh(a) is not None for a in ARMS)
               and mover.guard_state is not None and (mover.gate_state is not None or not gate_running(node)))
    for arm in ARMS:
        sources = command_sources(
            [i.node_name for i in node.get_publishers_info_by_topic(command_input(arm))], node.get_name())
        if sources:
            problems.append(f'{command_input(arm)} 에 다른 명령이 들어옵니다({", ".join(sources)}). '
                            '리더가 연결돼 있으면 ./omx stop 뒤 ./omx start --no-leader 로 켜세요')
    if gate_running(node):
        problem = gate_problem(mover.gate_state)
        if problem:
            problems.append(problem)
    for arm in ARMS:
        pose = mover.fresh(arm)
        reason = check(None if pose is None else pose[0])
        if reason:
            value = '' if pose is None else f' ({math.degrees(pose[0]):.1f}°)'
            problems.append(f'{arm} 팔로워 1번 관절 검사 실패{value}: {REASONS[reason]}')
    guard = guard_problems(mover.guard_state, list(ARMS)) if mover.guard_state else {a: 'no state message' for a in ARMS}
    for arm, detail in guard.items():
        problems.append(f'충돌 방지가 {arm} 팔로워를 준비하지 않았습니다: {detail}')
    return problems


def gate_running(node) -> bool:  # pragma: no cover - needs ROS
    return any(i.node_name == GATE_NODE
               for a in ARMS for i in node.get_publishers_info_by_topic(command_input(a)))


def move(mover, arm, target, config) -> str | None:  # pragma: no cover - needs ROS
    """None when arm arrived, else why not."""
    current = mover.fresh(arm)
    if current is None:
        return f'{arm} 팔로워의 새 관절 상태가 없습니다'
    points = build_trajectory(current, target, config['pose']['speed'])
    tolerance = math.radians(config['pose']['tolerance_deg'])
    sent = time.monotonic()
    mover.send(arm, points)
    deadline = sent + points[-1][1] + config['pose']['timeout_s']
    print(f'  {arm}: {points[-1][1]:.1f}초 궤적을 보냈습니다.', flush=True)
    while time.monotonic() < deadline:
        mover.spin(0.05)
        for when, text in mover.events:
            if when >= sent:
                failure = event_failure(text, arm)
                if failure:
                    return failure
        if mover.gate_state is not None and gate_problem(mover.gate_state):
            return gate_problem(mover.gate_state)
        pose = mover.fresh(arm)
        if pose is None:
            return f'{arm} 팔로워의 관절 상태가 끊겼습니다'
        if time.monotonic() > sent + points[-1][1] * 0.5 and arrived(pose, target, tolerance):
            return None
    pose = mover.fresh(arm)
    worst = '' if pose is None else ', '.join(
        f'{j} {math.degrees(p - t):+.1f}°' for j, p, t in zip(JOINTS, pose, target)
        if abs(p - t) > tolerance)
    return f'{arm} 팔로워가 시간 안에 도착하지 않았습니다({worst})'


def main(argv: Sequence[str] | None = None) -> int:  # pragma: no cover - needs ROS
    import rclpy

    args_in = rclpy.utilities.remove_ros_args(sys.argv if argv is None else ['pose', *argv])[1:]
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('name', help='start, end, wait or another pose in the poses file')
    parser.add_argument('--poses-file', default=DEFAULT_POSES)
    parser.add_argument('--config', default=DEFAULT_CONFIG)
    parser.add_argument('--confirm', action='store_true', help='ask the operator before moving (real arms)')
    args = parser.parse_args(args_in)
    try:
        poses = load_poses(args.poses_file, require_standard=False)
        target = get_pose(poses, args.name, radians=True)
        config = load_config(args.config)
    except ValueError as error:
        print(f'자세 명령을 시작하지 않았습니다: {error}', file=sys.stderr)
        return 1

    rclpy.init(args=sys.argv if argv is None else None)
    node = rclpy.create_node('omx_pose')
    mover = Mover(node, config['timeouts']['state_s'])
    result = 1
    try:
        problems = checks(mover, node)
        if problems:
            print('자세 명령을 시작하지 않았습니다. 어느 팔도 움직이지 않았습니다.', file=sys.stderr)
            for problem in problems:
                print(f'  {problem}', file=sys.stderr)
            return 1
        if args.confirm:
            print(f'두 팔로워가 {args.name} 자세로 한 팔씩 움직입니다. 팔로워 주변을 비우세요.')
            print(f'계속하려면 {CONFIRM_WAIT_S:.0f}초 안에 Enter, 그만두려면 Ctrl + C', flush=True)
            if not confirmed(sys.stdin):
                print('\n확인 입력을 받지 못해 그만둡니다. 어느 팔도 움직이지 않았습니다.', file=sys.stderr)
                return 1
        for arm in ARMS:
            failure = move(mover, arm, target[arm], config)
            if failure:
                rest = [a for a in ARMS if ARMS.index(a) > ARMS.index(arm)]
                tail = f' {", ".join(rest)} 팔로워는 움직이지 않았습니다.' if rest else ''
                print(f'자세 {args.name}: {failure}.{tail}', file=sys.stderr)
                return 1
            print(f'  {arm}: 도착했습니다.', flush=True)
        print(f'두 팔로워가 {args.name} 자세에 도착했습니다.')
        result = 0
    except KeyboardInterrupt:
        print('\n그만뒀습니다. 보낸 궤적은 충돌 방지를 거쳐 계속 실행될 수 있습니다.', file=sys.stderr)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return result


if __name__ == '__main__':
    sys.exit(main())
