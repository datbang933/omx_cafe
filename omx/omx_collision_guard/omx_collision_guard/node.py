"""Collision guard node: one node in front of every follower.

Commands for follower <set> arrive on /<set>/leader/joint_trajectory (the
leader, Cyclo Intelligence inference, or any other program) and are passed to
/<set>/arm_controller/joint_trajectory only when the followers stay apart.

~/state (std_msgs/String) is JSON: gap_m, and per follower mode, has_state,
joint1_ok and last_state_time (ROS time in seconds of the last valid joint
state, or null).

/collision_guard/events (std_msgs/String) carries one JSON event per verdict
as it happens (events.py): a command not passed on (reject), a follower held
where it stands (hold), all followers stopped (stop). The log is throttled;
the events are not.
"""
import argparse
import json
import sys
import time

from action_msgs.srv import CancelGoal
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint

from . import events
from .arbiter import Arbiter
from .layout import load
from .model import ARM_JOINTS

MONITOR_PERIOD = 0.02
STATUS_PERIOD = 0.5
WAIT_WARNING = 10.0
BYPASS_WARNING = 60.0


def command_topic(name):
    return f'/{name}/leader/joint_trajectory'


def controller_topic(name):
    return f'/{name}/arm_controller/joint_trajectory'


def seconds(duration):
    return duration.sec + duration.nanosec * 1e-9


class CollisionGuard(Node):

    def __init__(self, layout, rejoin_max_diff, state_timeout):
        super().__init__('collision_guard')
        self.arbiter = Arbiter(layout, rejoin_max_diff, state_timeout)
        self.names = list(layout.arms)
        self.started = time.monotonic()
        self.warned_wait = False
        self.warned_bypass = {}
        self.out = {}
        self.cancel = {}
        self.last_state = {name: None for name in self.names}
        for name in self.names:
            self.create_subscription(
                JointState, f'/{name}/joint_states',
                lambda msg, n=name: self.on_states(n, msg), 10)
            self.create_subscription(
                JointTrajectory, command_topic(name),
                lambda msg, n=name: self.on_command(n, msg), 10)
            self.out[name] = self.create_publisher(JointTrajectory, controller_topic(name), 10)
            self.cancel[name] = self.create_client(
                CancelGoal, f'/{name}/arm_controller/follow_joint_trajectory/_action/cancel_goal')
        self.gap_pub = self.create_publisher(Float64, '~/gap', 10)
        self.event_pub = self.create_publisher(String, events.TOPIC, 100)
        self.state_pub = self.create_publisher(String, '~/state', 10)
        self.ticks = 0
        self.create_timer(MONITOR_PERIOD, self.on_monitor)
        self.create_timer(STATUS_PERIOD, self.on_status)
        self.get_logger().info(
            f'Watching {", ".join(self.names)}. Commands closer than '
            f'{layout.clearance * 1000:.0f} mm are not passed on; followers closing in on '
            f'{layout.stop_clearance * 1000:.0f} mm are held.')

    def on_states(self, name, msg):
        now = time.monotonic()
        self.arbiter.joint_states(name, msg.name, msg.position, now)
        if self.arbiter.followers[name].time == now:
            self.last_state[name] = self.get_clock().now().nanoseconds * 1e-9

    def on_command(self, name, msg):
        points = [(list(p.positions), seconds(p.time_from_start)) for p in msg.points]
        verdict = self.arbiter.command(name, list(msg.joint_names), points, time.monotonic())
        if verdict.forward:
            self.out[name].publish(msg)
        if verdict.hold is not None:
            self.hold(name, verdict.hold)
        if not verdict.forward:
            self.emit(lambda t: events.events_for_verdict(t, name, verdict))
        if verdict.message:
            self.log(not verdict.forward, verdict.message)

    def emit(self, build):
        """Publish the events build(ros_time) returns. A bad event never stops the guard."""
        try:
            for text in build(self.get_clock().now().nanoseconds * 1e-9):
                self.event_pub.publish(String(data=text))
        except Exception as error:  # noqa: BLE001
            self.get_logger().error(f'event not published: {error}')

    def log(self, warning, text):
        if warning:
            self.get_logger().warning(text)
        else:
            self.get_logger().info(text)

    def hold(self, name, positions):
        msg = JointTrajectory()
        msg.joint_names = list(ARM_JOINTS)
        msg.points = [JointTrajectoryPoint(positions=[float(p) for p in positions])]
        self.out[name].publish(msg)

    def on_monitor(self):
        now = time.monotonic()
        stop = self.arbiter.monitor(now)
        if stop is not None:
            for name, positions in stop.holds.items():
                self.hold(name, positions)
                if self.cancel[name].service_is_ready():
                    self.cancel[name].call_async(CancelGoal.Request())
            self.emit(lambda t: [events.event_for_stop(t, stop)])
            self.get_logger().error(f'STOP: {stop.message}. Holding all followers.')
        for warning, text in self.arbiter.messages(now):
            self.log(warning, text)
        self.ticks += 1
        if self.ticks % 5 == 0 and self.arbiter.gap is not None:
            self.gap_pub.publish(Float64(data=float(self.arbiter.gap)))

    def on_status(self):
        now = time.monotonic()
        status = self.arbiter.status(now)
        for name, entry in status['followers'].items():
            entry['last_state_time'] = self.last_state[name]
        self.state_pub.publish(String(data=json.dumps(status)))
        missing = [n for n, f in self.arbiter.followers.items() if f.q is None]
        if missing and not self.warned_wait and now - self.started > WAIT_WARNING:
            self.get_logger().warning(
                f'No joint states from {", ".join(missing)} yet. Commands are not passed on.')
            self.warned_wait = True
        for name in self.names:
            others = [
                info.node_name for info in self.get_publishers_info_by_topic(controller_topic(name))
                if info.node_name != self.get_name()]
            if others and now - self.warned_bypass.get(name, -BYPASS_WARNING) >= BYPASS_WARNING:
                self.get_logger().warning(
                    f'{", ".join(others)} publish to {controller_topic(name)} directly. '
                    'Those commands are not checked.')
                self.warned_bypass[name] = now


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--guard-file', required=True)
    parser.add_argument('--sets', required=True, help='comma separated set names')
    parser.add_argument('--rejoin-max-diff', type=float, default=0.5)
    parser.add_argument('--state-timeout', type=float, default=0.5)
    args = parser.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])
    try:
        layout = load(args.guard_file, [n for n in args.sets.split(',') if n])
    except ValueError as error:
        print(error, file=sys.stderr)
        sys.exit(2)

    rclpy.init()
    node = CollisionGuard(layout, args.rejoin_max_diff, args.state_timeout)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
