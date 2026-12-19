"""Check the start pose path of one follower before it moves.

Exits 0 when the path from the present pose through every step keeps clear of
the other followers as they stand now, 1 when it does not, 2 when joint states
do not arrive in time.
"""
import argparse
import sys
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState

from .arbiter import Arbiter
from .distance import clearance
from .layout import load


class StartCheck(Node):

    def __init__(self, layout):
        super().__init__('start_pose_check')
        self.arbiter = Arbiter(layout, rejoin_max_diff=float('inf'))
        self.seen = set()
        for name in layout.arms:
            self.create_subscription(
                JointState, f'/{name}/joint_states',
                lambda msg, n=name: self.on_states(n, msg), 10)

    def on_states(self, name, msg):
        self.arbiter.joint_states(name, msg.name, msg.position, time.monotonic())
        if self.arbiter.followers[name].q is not None:
            self.seen.add(name)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--guard-file', required=True)
    parser.add_argument('--sets', required=True, help='comma separated set names')
    parser.add_argument('--set', required=True, help='the set that moves')
    parser.add_argument('--joints', nargs='+', required=True)
    parser.add_argument('--step', action='append', required=True,
                        help='comma separated positions of one step, in --joints order')
    parser.add_argument('--timeout', type=float, default=30.0)
    args = parser.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])
    layout = load(args.guard_file, [n for n in args.sets.split(',') if n])
    steps = [[float(v) for v in step.split(',')] for step in args.step]

    rclpy.init()
    node = StartCheck(layout)
    log = node.get_logger()
    result = 2
    try:
        deadline = time.monotonic() + args.timeout
        while rclpy.ok() and node.seen != set(layout.arms) and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        missing = sorted(set(layout.arms) - node.seen)
        if missing:
            log.error(f'No joint states from {", ".join(missing)}. Start pose not checked.')
        else:
            now = time.monotonic()
            points = [(step, 5.0 * (k + 1)) for k, step in enumerate(steps)]
            verdict = node.arbiter.command(args.set, args.joints, points, now)
            if verdict.forward:
                arms, f = layout.arms, node.arbiter.followers
                gaps = [
                    clearance(arms[args.set], f[args.set].q[None], arms[o], f[o].q[None])[0]
                    for o in arms if o != args.set]
                log.info(f'Start pose path is clear. Gap now {min(gaps) * 1000:.0f} mm.')
                result = 0
            else:
                log.error(f'Start pose refused: {verdict.reason}.')
                result = 1
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    node.destroy_node()
    rclpy.try_shutdown()
    sys.exit(result)


if __name__ == '__main__':
    main()
