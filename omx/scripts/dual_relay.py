#!/usr/bin/env python3
"""Joint name relay between the two sets and the omx_dual robot type (SPEC-300 4.2).

Cyclo Intelligence keeps every joint state it receives in one dictionary keyed
by joint name and stores each state group in the order the message has it.
The two followers both call their joints joint1 ... gripper_joint_1, so the
relay gives each arm its own names and a fixed order:

    state   /<arm>/joint_states            -> /omx_dual/<arm>/joint_states
    record  /<arm>/leader/joint_trajectory -> /omx_dual/<arm>/joint_trajectory

The record direction runs only while the leaders drive the followers. During
inference the policy publishes on /omx_dual/<arm>/joint_trajectory and the
policy gate (policy_gate.py) sends the checked targets back to
/<arm>/leader/joint_trajectory, so the two never run together.

A message whose six joints are not all present once with finite values is
dropped. Other joints in the message (gripper_joint_2) are left out.
"""
from __future__ import annotations

import argparse
import math
import sys
from collections.abc import Sequence
from typing import Any

try:
    from dual_arm import ARMS, JOINTS, prefixed_joints
except ImportError:  # pragma: no cover - package import fallback
    from scripts.dual_arm import ARMS, JOINTS, prefixed_joints

DUAL_NS = '/omx_dual'
EVENTS = '/collision_guard/events'


def state_input(arm: str) -> str:
    return f'/{arm}/joint_states'


def state_output(arm: str) -> str:
    return f'{DUAL_NS}/{arm}/joint_states'


def command_input(arm: str) -> str:
    """Collision guard input of the set: the leader, the policy gate and ./omx pose publish here."""
    return f'/{arm}/leader/joint_trajectory'


def action_topic(arm: str) -> str:
    """omx_dual action topic: recorded as the action, and where the policy publishes."""
    return f'{DUAL_NS}/{arm}/joint_trajectory'


def select_joints(names: Sequence[str], values: Sequence[Any]) -> list[int]:
    """Indices of JOINTS in a message, in JOINTS order.

    Raises ValueError when a joint is missing or appears twice, when the
    message has fewer values than names, or when a selected value is not finite.
    """
    if len(values) < len(names):
        raise ValueError(f'{len(names)} names but {len(values)} values')
    found: dict[str, int] = {}
    for i, name in enumerate(names):
        if name in JOINTS:
            if name in found:
                raise ValueError(f'{name} appears twice')
            found[name] = i
    missing = [j for j in JOINTS if j not in found]
    if missing:
        raise ValueError(f'missing {", ".join(missing)}')
    index = [found[j] for j in JOINTS]
    for j, i in zip(JOINTS, index):
        value = values[i]
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
            raise ValueError(f'{j} is not a finite number')
    return index


def pick(values: Sequence[Any], index: list[int], names: Sequence[str]) -> list[float]:
    """values reordered by index, or [] when values does not cover every name."""
    if len(values) != len(names):
        return []
    return [float(values[i]) for i in index]


def relay_state(arm: str, names: Sequence[str], position: Sequence[Any],
                velocity: Sequence[Any], effort: Sequence[Any]):
    """(names, position, velocity, effort) for the omx_dual state topic."""
    index = select_joints(names, position)
    return (list(prefixed_joints(arm)), [float(position[i]) for i in index],
            pick(velocity, index, names), pick(effort, index, names))


def relay_points(arm: str, names: Sequence[str], points: Sequence[Sequence[Any]]):
    """(names, [positions per point]) for the omx_dual action topic.

    Every point must give the six joints; the joint order of the message is
    applied to each point.
    """
    if not points:
        raise ValueError('no points')
    index = None
    out = []
    for positions in points:
        if len(positions) != len(names):
            raise ValueError(f'a point has {len(positions)} values for {len(names)} names')
        index = select_joints(names, positions)
        out.append([float(positions[i]) for i in index])
    return list(prefixed_joints(arm)), out


class Relay:  # pragma: no cover - needs ROS

    def __init__(self, node, record: bool):
        from sensor_msgs.msg import JointState
        from trajectory_msgs.msg import JointTrajectory

        self.node = node
        self.JointState = JointState
        self.JointTrajectory = JointTrajectory
        self.dropped = {}
        self.state_pub = {}
        self.action_pub = {}
        for arm in ARMS:
            self.state_pub[arm] = node.create_publisher(JointState, state_output(arm), 10)
            node.create_subscription(
                JointState, state_input(arm), lambda m, a=arm: self.on_state(a, m), 10)
            if record:
                self.action_pub[arm] = node.create_publisher(JointTrajectory, action_topic(arm), 10)
                node.create_subscription(
                    JointTrajectory, command_input(arm), lambda m, a=arm: self.on_command(a, m), 10)
        direction = 'joint states and leader commands' if record else 'joint states'
        node.get_logger().info(f'Relaying {direction} of {", ".join(ARMS)} to {DUAL_NS}.')

    def drop(self, what, error):
        count = self.dropped.get(what, 0) + 1
        self.dropped[what] = count
        if count == 1 or count % 100 == 0:
            self.node.get_logger().warning(f'{what} not relayed ({count} so far): {error}')

    def on_state(self, arm, msg):
        try:
            names, position, velocity, effort = relay_state(
                arm, list(msg.name), list(msg.position), list(msg.velocity), list(msg.effort))
        except ValueError as error:
            self.drop(f'{state_input(arm)}', error)
            return
        out = self.JointState(header=msg.header, name=names, position=position,
                              velocity=velocity, effort=effort)
        self.state_pub[arm].publish(out)

    def on_command(self, arm, msg):
        try:
            names, points = relay_points(arm, list(msg.joint_names), [list(p.positions) for p in msg.points])
        except ValueError as error:
            self.drop(f'{command_input(arm)}', error)
            return
        out = self.JointTrajectory(header=msg.header, joint_names=names)
        for point, positions in zip(msg.points, points):
            point.positions = positions
            point.velocities = []
            point.accelerations = []
            point.effort = []
            out.points.append(point)
        self.action_pub[arm].publish(out)


def main(argv: Sequence[str] | None = None) -> int:  # pragma: no cover - needs ROS
    import rclpy
    from rclpy.executors import ExternalShutdownException

    args_in = rclpy.utilities.remove_ros_args(sys.argv if argv is None else ['dual_relay', *argv])[1:]
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--mode', choices=('record', 'state'), required=True,
                        help='record: joint states and leader commands. state: joint states only (inference)')
    args = parser.parse_args(args_in)
    rclpy.init(args=sys.argv if argv is None else None)
    node = rclpy.create_node('dual_relay')
    Relay(node, args.mode == 'record')
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
