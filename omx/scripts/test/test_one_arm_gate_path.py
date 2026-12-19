"""One-set policy path (plan P1c): policy topic -> policy gate -> follower input.

The ROS node itself is run by hand in the Cyclo container (docs/plan/2026-12-19-ice-to-cup-pi05.md, P1c).
"""
import os
import subprocess
import sys
import tempfile
import unittest

import yaml

SCRIPTS = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
REPO = os.path.dirname(SCRIPTS)
sys.path.insert(0, SCRIPTS)

from config_tool import cyclo_config  # noqa: E402
from dual_arm import ARMS, CAMERAS  # noqa: E402
from dual_relay import action_topic  # noqa: E402
from policy_gate import (  # noqa: E402
    GUARD_INPUT_TOPICS,
    IMAGE_TOPICS,
    STATE_TOPICS,
    command_topic,
    gate_arms,
    gate_topics,
    load_config,
    policy_topic,
)
from policy_record_relay import relay_topics  # noqa: E402

EXAMPLE = os.path.join(REPO, 'configs', 'dual_arm.example.yaml')
ONE_SET = ('sets:\n  left: {leader_port: a, follower_port: b}\n'
           'cameras:\n  top: {device: x}\n  wrist: {device: y}\n')
TWO_SETS = ('sets:\n  left: {leader_port: a, follower_port: b}\n  right: {leader_port: c, follower_port: d}\n'
            'cameras:\n  top: {device: x}\n  side: {device: y}\n')


def tool(content, *args):
    with tempfile.TemporaryDirectory() as d:
        path = os.path.join(d, 'sets.yaml')
        with open(path, 'w', encoding='utf-8') as f:
            f.write(content)
        return subprocess.run([sys.executable, os.path.join(SCRIPTS, 'config_tool.py'), '--file', path, *args],
                              capture_output=True, text=True)


class Topics(unittest.TestCase):

    def test_policy_topic_is_the_interfaces_name(self):
        """docs/interfaces.md: /<set>/policy/joint_trajectory, gate output /<set>/leader/joint_trajectory."""
        self.assertEqual(policy_topic('left'), '/left/policy/joint_trajectory')
        self.assertEqual(command_topic('left'), '/left/leader/joint_trajectory')
        self.assertEqual(policy_topic('arm_b'), '/arm_b/policy/joint_trajectory')

    def test_one_set_gate_topics(self):
        topics = gate_topics(('left',), ('top', 'wrist'))
        self.assertEqual(topics['policy'], {'left': '/left/policy/joint_trajectory'})
        self.assertEqual(topics['output'], {'left': '/left/leader/joint_trajectory'})
        self.assertEqual(topics['state'], {'left': '/left/joint_states'})
        self.assertEqual(topics['image'], {'top': '/top/image_raw/compressed',
                                           'wrist': '/wrist/image_raw/compressed'})
        self.assertNotEqual(topics['policy']['left'], topics['output']['left'])

    def test_dual_gate_topics_unchanged(self):
        """omx_dual: the same topics GateNode used before P1c."""
        topics = gate_topics(ARMS, CAMERAS)
        self.assertEqual(topics['policy'], {arm: action_topic(arm) for arm in ARMS})
        self.assertEqual(topics['output'], GUARD_INPUT_TOPICS)
        self.assertEqual(topics['state'], STATE_TOPICS)
        self.assertEqual(topics['image'], IMAGE_TOPICS)
        self.assertEqual(gate_topics(('right', 'left'), CAMERAS)['policy']['left'], '/omx_dual/left/joint_trajectory')

    def test_other_arm_lists_refused(self):
        for arms in (('a', 'b'), ('left', 'right', 'x'), ()):
            with self.assertRaises(ValueError):
                gate_topics(arms, ('top',))
        with self.assertRaises(ValueError):
            gate_topics(('left',), ())

    def test_record_relay_runs_the_other_way(self):
        self.assertEqual(relay_topics('left'), ('/left/leader/joint_trajectory', '/left/policy/joint_trajectory'))
        source, target = relay_topics('left')
        topics = gate_topics(('left',), ('top',))
        self.assertEqual(target, topics['policy']['left'])
        self.assertEqual(source, topics['output']['left'])
        for bad in ('', 'a/b', None):
            with self.assertRaises(ValueError):
                relay_topics(bad)


class GateArms(unittest.TestCase):

    def write(self, d, content):
        path = os.path.join(d, 'sets.yaml')
        with open(path, 'w', encoding='utf-8') as f:
            f.write(content)
        return path

    def test_without_set_is_omx_dual(self):
        self.assertEqual(gate_arms(None), (tuple(ARMS), tuple(CAMERAS)))

    def test_set_and_cameras_from_sets_yaml(self):
        with tempfile.TemporaryDirectory() as d:
            path = self.write(d, ONE_SET)
            self.assertEqual(gate_arms('left', path), (('left',), ('top', 'wrist')))
            with self.assertRaises(ValueError):
                gate_arms('right', path)
            with self.assertRaises(ValueError):
                gate_arms('left', self.write(d, 'sets:\n  left: {leader_port: a, follower_port: b}\n'))
            with self.assertRaises(ValueError):
                gate_arms('left', os.path.join(d, 'missing.yaml'))

    def test_example_config_loads_for_one_set(self):
        config = load_config(EXAMPLE, ('left',))
        self.assertEqual(config['out_of_range'], 'reject')


class CycloConfig(unittest.TestCase):

    def test_one_set_action_is_the_policy_topic(self):
        """P1c: the one-set robot type publishes the policy on /<set>/policy/joint_trajectory."""
        section = cyclo_config('left', {})['orchestrator']['ros__parameters']['omx_left']
        self.assertEqual(section['action']['arm']['topic'], '/left/policy/joint_trajectory')
        self.assertEqual(section['action']['arm']['msg_type'], 'trajectory_msgs/msg/JointTrajectory')
        self.assertEqual(section['observation']['state']['arm']['topic'], '/left/joint_states')
        other = cyclo_config('arm_b', {})['orchestrator']['ros__parameters']['omx_arm_b']
        self.assertEqual(other['action']['arm']['topic'], '/arm_b/policy/joint_trajectory')

    def test_cli_output(self):
        out = tool(ONE_SET, 'cyclo-config', 'left')
        self.assertEqual(out.returncode, 0, out.stderr)
        section = yaml.safe_load(out.stdout)['orchestrator']['ros__parameters']['omx_left']
        self.assertEqual(section['action']['arm']['topic'], '/left/policy/joint_trajectory')
        self.assertEqual(list(section['observation']['images']), ['top', 'wrist'])

    def test_dual_config_keeps_its_topics(self):
        out = tool(TWO_SETS, 'cyclo-dual-config')
        self.assertEqual(out.returncode, 0, out.stderr)
        action = yaml.safe_load(out.stdout)['orchestrator']['ros__parameters']['omx_dual']['action']
        self.assertEqual({k: v['topic'] for k, v in action.items()},
                         {'arm_left': '/omx_dual/left/joint_trajectory', 'arm_right': '/omx_dual/right/joint_trajectory'})


class DualCheck(unittest.TestCase):

    def test_one_set_check(self):
        out = tool(ONE_SET, 'dual-check', '--dual-file', EXAMPLE, '--set', 'left')
        self.assertEqual(out.returncode, 0, out.stderr)
        out = tool(ONE_SET, 'dual-check', '--dual-file', EXAMPLE, '--set', 'right')
        self.assertNotEqual(out.returncode, 0)

    def test_per_arm_limits_for_two_sets_do_not_fit_one(self):
        with open(EXAMPLE, encoding='utf-8') as f:
            data = yaml.safe_load(f)
        data['limits'] = {'left': data['limits'], 'right': data['limits']}
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, 'dual_arm.yaml')
            with open(path, 'w', encoding='utf-8') as f:
                yaml.safe_dump(data, f)
            self.assertEqual(tool(TWO_SETS, 'dual-check', '--dual-file', path).returncode, 0)
            self.assertNotEqual(tool(ONE_SET, 'dual-check', '--dual-file', path, '--set', 'left').returncode, 0)


if __name__ == '__main__':
    unittest.main()
