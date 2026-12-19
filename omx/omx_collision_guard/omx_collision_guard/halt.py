"""Stop the followers after the collision guard has exited.

Each follower is sent its present pose and its trajectory action goals are
cancelled. Exits 0 when the joint states of every follower then stay still
(stop confirmed), 1 when that could not be confirmed.
"""
import argparse
import sys
import time

import numpy as np

from .model import JOINTS

DISCOVERY = 0.5     # s to wait for joint states and for the controllers to see the publisher
SETTLE = 0.3        # s after the hold before watching
WATCH = 1.0         # s the joint states must stay still
STILL = 0.005       # rad a joint may move while still


class Watch:
    """Latest joint positions of the followers, and how far they moved while watched."""

    def __init__(self, names):
        self.q = {name: None for name in names}
        self.low = {}
        self.high = {}
        self.watching = False

    def joint_state(self, name, names, positions):
        index = {n: i for i, n in enumerate(names)}
        if any(j not in index or index[j] >= len(positions) for j in JOINTS):
            return
        q = np.array([positions[index[j]] for j in JOINTS], float)
        if not np.all(np.isfinite(q)):
            return
        self.q[name] = q
        if self.watching:
            self.low[name] = np.minimum(self.low.get(name, q), q)
            self.high[name] = np.maximum(self.high.get(name, q), q)

    def start(self):
        self.low, self.high, self.watching = {}, {}, True

    def verdicts(self):
        """{name: None when stopped, else why not confirmed}."""
        out = {}
        for name in self.q:
            if name not in self.low:
                out[name] = 'no joint states'
            else:
                moved = float(np.max(self.high[name] - self.low[name]))
                out[name] = None if moved <= STILL else f'moved {moved:.3f} rad while watched'
        return out


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--sets', required=True, help='comma separated set names')

    import rclpy
    from action_msgs.srv import CancelGoal
    from sensor_msgs.msg import JointState
    from trajectory_msgs.msg import JointTrajectory
    from trajectory_msgs.msg import JointTrajectoryPoint

    args = parser.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])
    names = [n for n in args.sets.split(',') if n]
    rclpy.init()
    node = rclpy.create_node('stop_followers')
    log = node.get_logger()
    watch = Watch(names)
    out, cancel = {}, {}
    for name in names:
        node.create_subscription(
            JointState, f'/{name}/joint_states',
            lambda msg, n=name: watch.joint_state(n, msg.name, msg.position), 10)
        out[name] = node.create_publisher(
            JointTrajectory, f'/{name}/arm_controller/joint_trajectory', 10)
        cancel[name] = node.create_client(
            CancelGoal, f'/{name}/arm_controller/follow_joint_trajectory/_action/cancel_goal')

    def spin(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.02)

    spin(DISCOVERY)
    holds = {}
    for name in names:
        if cancel[name].service_is_ready():
            cancel[name].call_async(CancelGoal.Request())
        if watch.q[name] is None:
            log.warning(f'[{name}] no joint states. Its present pose is unknown, so no hold was sent.')
            continue
        msg = JointTrajectory(joint_names=list(JOINTS))
        msg.points = [JointTrajectoryPoint(positions=[float(v) for v in watch.q[name]])]
        holds[name] = msg
    for _ in range(3):      # the same hold again, in case the first one met no subscriber yet
        for name, msg in holds.items():
            out[name].publish(msg)
        spin(SETTLE / 3)
    watch.start()
    spin(WATCH)
    verdicts = watch.verdicts()
    for name, why in verdicts.items():
        if why is None:
            log.info(f'[{name}] follower stopped.')
        else:
            log.error(f'[{name}] stop not confirmed: {why}.')
    result = 0 if all(v is None for v in verdicts.values()) else 1
    node.destroy_node()
    rclpy.try_shutdown()
    sys.exit(result)


if __name__ == '__main__':
    main()
