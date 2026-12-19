#!/usr/bin/env python3
"""Copies one set's leader commands onto its policy topic while the leader drives the follower.

    /<set>/leader/joint_trajectory -> /<set>/policy/joint_trajectory

The one-set Cyclo robot type (config_tool.py cyclo_config) has one action topic,
used both as the topic Cyclo records and the topic the policy publishes on
(docs/interfaces.md: /<set>/policy/joint_trajectory). The policy gate reads that
topic and sends the checked targets to /<set>/leader/joint_trajectory.

The launch file starts this relay only with the leaders, and ./omx starts the gate
only without them (--no-leader), so the two never run together. Messages are
copied unchanged: Cyclo records what it recorded before from the leader topic.
"""
from __future__ import annotations

import argparse
import sys
from collections.abc import Sequence

try:
    from policy_gate import command_topic, policy_topic
except ImportError:  # pragma: no cover - package import fallback
    from scripts.policy_gate import command_topic, policy_topic


def relay_topics(set_name: str) -> tuple[str, str]:
    """(input, output) of the relay for one set."""
    if not isinstance(set_name, str) or not set_name or '/' in set_name:
        raise ValueError(f'세트 이름이 올바르지 않습니다: {set_name!r}')
    return command_topic(set_name), policy_topic(set_name)


def main(argv: Sequence[str] | None = None) -> int:  # pragma: no cover - needs ROS
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from trajectory_msgs.msg import JointTrajectory

    args_in = rclpy.utilities.remove_ros_args(sys.argv if argv is None else ['policy_record_relay', *argv])[1:]
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--set', required=True, help='set name in configs/sets.yaml')
    args = parser.parse_args(args_in)
    source, target = relay_topics(args.set)
    rclpy.init(args=sys.argv if argv is None else None)
    node = rclpy.create_node('policy_record_relay')
    publisher = node.create_publisher(JointTrajectory, target, 10)
    node.create_subscription(JointTrajectory, source, publisher.publish, 10)
    node.get_logger().info(f'Relaying leader commands {source} -> {target} (recorded as the action).')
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
