"""joint1 check of the arms at one start point.

Exits 0 when every arm reports a joint1 that passes and, with --guard-sets,
the collision guard reports valid joint states from those followers. Exits 1
otherwise, after logging which arm failed and why. Only messages received
after the check started count.
"""
import argparse
import sys
import time

from .joint1 import BEFORE_LEADER
from .joint1 import BEFORE_READY
from .joint1 import BEFORE_START_POSE
from .joint1 import GUARD_NOT_READY
from .joint1 import Failure
from .joint1 import Report
from .joint1 import check
from .joint1 import guard_problems
from .joint1 import joint1_of

STATE_WAIT = 30.0


class Collector:
    """What the check has received since it started."""

    def __init__(self, arms, guard_sets, started):
        self.arms = list(arms)              # [(set name, 'leader' or 'follower')]
        self.guard_sets = list(guard_sets)
        self.started = started
        self.values = {}                    # arm -> joint1 of its latest joint state
        self.guard = None                   # problems in the latest guard state, {} when ready

    def joint_state(self, arm, names, positions, received):
        if received < self.started:
            return
        value = joint1_of(names, positions)
        if value is not None:
            self.values[arm] = value

    def guard_state(self, text, received):
        if received < self.started:
            return
        self.guard = guard_problems(text, self.guard_sets)

    def decided(self):
        """True once every arm has reported and either one fails or the guard is ready."""
        if any(arm not in self.values for arm in self.arms):
            return False
        if any(check(value) for value in self.values.values()):
            return True
        return not self.guard_sets or self.guard == {}

    def failures(self):
        failures = []
        for arm in self.arms:
            value = self.values.get(arm)
            reason = check(value)
            if reason:
                failures.append(Failure(arm[0], arm[1], reason, value))
        if self.guard_sets:
            problems = self.guard
            if problems is None:
                problems = {name: 'no state message' for name in self.guard_sets}
            for name, detail in problems.items():
                failures.append(Failure(name, 'guard', GUARD_NOT_READY, detail=detail))
        return failures


def parse_arm(text):
    try:
        set_name, role, topic = text.split(':', 2)
    except ValueError:
        raise argparse.ArgumentTypeError(f'--arm {text} must be <set>:<leader|follower>:<topic>')
    if role not in ('leader', 'follower') or not set_name or not topic:
        raise argparse.ArgumentTypeError(f'--arm {text} must be <set>:<leader|follower>:<topic>')
    return set_name, role, topic


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--point', type=int, required=True,
                        choices=(BEFORE_START_POSE, BEFORE_LEADER, BEFORE_READY))
    parser.add_argument('--scope', required=True, help='set name, or all')
    parser.add_argument('--arm', type=parse_arm, action='append', required=True)
    parser.add_argument('--guard-state', default='/collision_guard/state')
    parser.add_argument('--guard-sets', default='', help='comma separated followers the guard must watch')
    parser.add_argument('--timeout', type=float, default=STATE_WAIT)

    import rclpy
    from rclpy.executors import ExternalShutdownException
    from sensor_msgs.msg import JointState
    from std_msgs.msg import String

    args = parser.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])
    guard_sets = [n for n in args.guard_sets.split(',') if n]

    rclpy.init()
    node = rclpy.create_node('joint_check')
    collector = Collector([(s, r) for s, r, _ in args.arm], guard_sets, time.monotonic())
    for set_name, role, topic in args.arm:
        node.create_subscription(
            JointState, topic,
            lambda msg, arm=(set_name, role): collector.joint_state(
                arm, msg.name, msg.position, time.monotonic()),
            10)
    if guard_sets:
        node.create_subscription(
            String, args.guard_state,
            lambda msg: collector.guard_state(msg.data, time.monotonic()), 10)

    result = 1
    try:
        deadline = time.monotonic() + args.timeout
        while rclpy.ok() and not collector.decided() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        report = Report(args.point, collector.failures())
        log = node.get_logger()
        for line in report.lines(args.scope):
            (log.error if report.exit_code else log.info)(line)
        result = report.exit_code
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    node.destroy_node()
    rclpy.try_shutdown()
    sys.exit(result)


if __name__ == '__main__':
    main()
