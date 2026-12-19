#!/usr/bin/env python3
"""Wait until a leader arm is close to its follower.

Exits 0 once every checked joint of the leader is within --max-diff of the
follower in MATCHES pairs of joint states in a row, each pair made of states
that arrived since the pair before. Exits 1 on timeout. The launch file
connects the leader to the follower only after exit 0, so the follower does
not jump. A joint value that is missing or not a finite number never matches
and does not end the wait.
"""
import argparse
import math
import sys

MATCHES = 3
PERIOD = 0.2


def compare(joints, leader, follower, max_diff):
    """{joint: why it does not match} for one pair of states; empty when they match."""
    problems = {}
    for joint in joints:
        a, b = leader.get(joint), follower.get(joint)
        if a is None or b is None:
            problems[joint] = 'no value'
        elif not (math.isfinite(a) and math.isfinite(b)):
            problems[joint] = 'not a finite number'
        elif abs(a - b) > max_diff:
            diff = a - b
            turns = round(diff / (2 * math.pi))
            near_turn = turns and abs(diff - turns * 2 * math.pi) < max_diff
            problems[joint] = f'{diff:+.2f} rad' + (' (about a full turn)' if near_turn else '')
    return problems


class Matcher:
    """Counts matching pairs of fresh states in a row."""

    def __init__(self, joints, max_diff):
        self.joints = list(joints)
        self.max_diff = max_diff
        self.leader = {}
        self.follower = {}
        self.fresh = {'leader': False, 'follower': False}
        self.matches = 0
        self.problems = {}

    def state(self, side, names, positions):
        target = self.leader if side == 'leader' else self.follower
        target.clear()
        for name, position in zip(names, positions):
            target[name] = float(position)
        self.fresh[side] = True

    def tick(self):
        """Judge the pair received since the last tick. True once MATCHES in a row."""
        if not all(self.fresh.values()):
            stale = [side for side, new in self.fresh.items() if not new]
            self.problems = {'state': f'no new joint state from the {" and ".join(stale)}'}
            self.matches = 0
        else:
            self.problems = compare(self.joints, self.leader, self.follower, self.max_diff)
            self.matches = 0 if self.problems else self.matches + 1
        self.fresh = {'leader': False, 'follower': False}
        return self.matches >= MATCHES


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--leader-states', required=True)
    parser.add_argument('--follower-states', required=True)
    parser.add_argument('--joints', nargs='+', required=True)
    parser.add_argument('--max-diff', type=float, required=True)
    parser.add_argument('--timeout', type=float, required=True)

    import rclpy
    from sensor_msgs.msg import JointState

    args = parser.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])
    rclpy.init()
    node = rclpy.create_node('connect_guard')
    log = node.get_logger()
    matcher = Matcher(args.joints, args.max_diff)
    node.create_subscription(
        JointState, args.leader_states,
        lambda m: matcher.state('leader', m.name, m.position), 10)
    node.create_subscription(
        JointState, args.follower_states,
        lambda m: matcher.state('follower', m.name, m.position), 10)
    deadline = node.get_clock().now().nanoseconds + int(args.timeout * 1e9)
    state = {'result': None, 'ticks': 0}

    def check():
        state['ticks'] += 1
        if node.get_clock().now().nanoseconds > deadline:
            log.error('Leader and follower did not match in time. Not connected.')
            state['result'] = 1
            return
        if matcher.tick():
            log.info('Leader matches the follower. Connecting.')
            state['result'] = 0
            return
        if state['ticks'] % 10 == 0 and matcher.problems:
            parts = ', '.join(f'{joint} {why}' for joint, why in matcher.problems.items())
            log.info(f'Move the leader to the follower pose. Leader minus follower: {parts}')

    node.create_timer(PERIOD, check)
    try:
        while rclpy.ok() and state['result'] is None:
            rclpy.spin_once(node, timeout_sec=0.5)
    except KeyboardInterrupt:
        pass
    result = 1 if state['result'] is None else state['result']
    node.destroy_node()
    rclpy.try_shutdown()
    sys.exit(result)


if __name__ == '__main__':
    main()
