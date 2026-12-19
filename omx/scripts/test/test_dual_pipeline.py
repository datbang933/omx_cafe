import json
import math
import os
import subprocess
import sys
import tempfile
import unittest

import yaml

SCRIPTS = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
REPO = os.path.dirname(SCRIPTS)
sys.path.insert(0, SCRIPTS)

from dual_arm import JOINTS, prefixed_joints  # noqa: E402
from dual_relay import action_topic, command_input, relay_points, relay_state, select_joints, state_output  # noqa: E402
from policy_gate import PolicyGate, StepPairer, _ArmStill, _arm_joint_values, load_config  # noqa: E402
from pose import arrived, build_trajectory, command_sources, confirmed, event_failure, gate_problem  # noqa: E402

EXAMPLE = os.path.join(REPO, 'configs', 'dual_arm.example.yaml')
STATE_NAMES = ['gripper_joint_2', 'joint3', 'joint1', 'gripper_joint_1', 'joint5', 'joint2', 'joint4']


def state_values(base):
    """Positions in STATE_NAMES order for joint j = base + index of j in JOINTS."""
    value = {j: base + i for i, j in enumerate(JOINTS)}
    value['gripper_joint_2'] = -99.0
    return [value[n] for n in STATE_NAMES]


class RelayTest(unittest.TestCase):

    def test_state_is_named_per_arm_and_ordered(self):
        """TC-DUA-003-01: the relay picks the six joints by name and leaves gripper_joint_2 out."""
        names, position, velocity, effort = relay_state(
            'left', STATE_NAMES, state_values(10.0), state_values(20.0), [])
        self.assertEqual(names, list(prefixed_joints('left')))
        self.assertEqual(position, [10.0, 11.0, 12.0, 13.0, 14.0, 15.0])
        self.assertEqual(velocity, [20.0, 21.0, 22.0, 23.0, 24.0, 25.0])
        self.assertEqual(effort, [])
        names, position, _, _ = relay_state('right', STATE_NAMES, state_values(30.0), [], [])
        self.assertEqual(names, list(prefixed_joints('right')))
        self.assertEqual(position, [30.0, 31.0, 32.0, 33.0, 34.0, 35.0])

    def test_bad_samples_are_not_relayed(self):
        """TC-DUA-003-01: a missing, repeated or non-finite joint drops the sample."""
        names = list(JOINTS)
        with self.assertRaises(ValueError):
            select_joints(names[:-1], [0.0] * 5)
        with self.assertRaises(ValueError):
            select_joints(names + ['joint2'], [0.0] * 7)
        with self.assertRaises(ValueError):
            select_joints(names, [0.0, math.nan, 0.0, 0.0, 0.0, 0.0])
        with self.assertRaises(ValueError):
            select_joints(names, [0.0] * 5)

    def test_leader_command_points(self):
        """TC-DUA-003-01: every point of a leader command is reordered the same way."""
        names = ['joint5', 'joint4', 'joint3', 'joint2', 'joint1', 'gripper_joint_1']
        out_names, points = relay_points('right', names, [[5, 4, 3, 2, 1, 6], [50, 40, 30, 20, 10, 60]])
        self.assertEqual(out_names, list(prefixed_joints('right')))
        self.assertEqual(points, [[1, 2, 3, 4, 5, 6], [10, 20, 30, 40, 50, 60]])
        with self.assertRaises(ValueError):
            relay_points('right', names, [])
        with self.assertRaises(ValueError):
            relay_points('right', names, [[1, 2, 3]])

    def test_topics(self):
        self.assertEqual(state_output('left'), '/omx_dual/left/joint_states')
        self.assertEqual(action_topic('right'), '/omx_dual/right/joint_trajectory')
        self.assertEqual(command_input('left'), '/left/leader/joint_trajectory')
        self.assertNotEqual(action_topic('left'), command_input('left'))


class DualConfigTest(unittest.TestCase):

    def test_cyclo_dual_config_uses_the_relay_topics(self):
        """TC-DUA-002-01: omx_dual reads the relayed states and records the events and the relay inputs."""
        with tempfile.TemporaryDirectory() as tmp:
            sets = os.path.join(tmp, 'sets.yaml')
            with open(sets, 'w', encoding='utf-8') as f:
                yaml.safe_dump({'sets': {'left': {'leader_port': 'a', 'follower_port': 'b'},
                                         'right': {'leader_port': 'c', 'follower_port': 'd'}},
                                'cameras': {'top': {'device': 'x'}, 'side': {'device': 'y'}}}, f)
            out = subprocess.run(
                [sys.executable, os.path.join(SCRIPTS, 'config_tool.py'), '--file', sets, 'cyclo-dual-config'],
                capture_output=True, text=True, check=True).stdout
        section = yaml.safe_load(out)['orchestrator']['ros__parameters']['omx_dual']
        state, action = section['observation']['state'], section['action']
        self.assertEqual(list(state), ['arm_left', 'arm_right'])
        self.assertEqual(list(action), ['arm_left', 'arm_right'])
        for arm in ('left', 'right'):
            self.assertEqual(state[f'arm_{arm}']['topic'], state_output(arm))
            self.assertEqual(action[f'arm_{arm}']['topic'], action_topic(arm))
            self.assertEqual(state[f'arm_{arm}']['joint_names'], list(prefixed_joints(arm)))
        self.assertEqual(list(section['observation']['images']), ['top', 'side'])
        extra = section['recording']['extra_topics']
        for topic in ('/tf', '/collision_guard/events', '/left/joint_states', '/right/leader/joint_trajectory'):
            self.assertIn(topic, extra)


class ConfigTest(unittest.TestCase):

    def test_example_loads(self):
        config = load_config(EXAMPLE)
        self.assertEqual(set(config['limits']), set(JOINTS))
        PolicyGate(joint_limits=config['limits'], max_step=config['max_step'], state_timeout_s=0.2,
                   image_timeout_s=0.3, monitor_timeout_s=3.0)
        self.assertEqual(set(config['gate']), {'pair_window_s', 'idle_gap_s', 'stop_confirm_s', 'still_rad', 'still_s'})

    def test_nothing_is_filled_in(self):
        with open(EXAMPLE, encoding='utf-8') as f:
            data = yaml.safe_load(f)
        cases = []
        for section in ('limits', 'max_step', 'timeouts', 'gate', 'pose'):
            broken = dict(data)
            del broken[section]
            cases.append(broken)
        broken = dict(data, gate=dict(data['gate']))
        del broken['gate']['still_s']
        cases.append(broken)
        cases.append(dict(data, timeouts=dict(data['timeouts'], state_s=0)))
        cases.append(dict(data, max_step=dict(data['max_step'], joint3=float('nan'))))
        cases.append(dict(data, extra={'a': 1}))
        with tempfile.TemporaryDirectory() as tmp:
            path = os.path.join(tmp, 'dual_arm.yaml')
            for case in cases:
                with open(path, 'w', encoding='utf-8') as f:
                    yaml.safe_dump(case, f)
                with self.assertRaises(ValueError):
                    load_config(path)
            with self.assertRaises(ValueError):
                load_config(os.path.join(tmp, 'missing.yaml'))


class PairerTest(unittest.TestCase):

    def test_left_then_right_pairs(self):
        """TC-DUA-007-01: a step is the left target followed by the right one."""
        p = StepPairer(0.005)
        p.left('L1', 1.000)
        self.assertEqual(p.right('R1', 1.001), ('L1', 'R1'))
        p.left('L2', 1.010)
        self.assertEqual(p.right('R2', 1.012), ('L2', 'R2'))

    def test_one_arm_only_is_never_sent(self):
        """TC-DUA-007-01: a lost message drops that step and does not shift the later pairs."""
        p = StepPairer(0.005)
        p.left('L1', 1.000)
        p.left('L2', 1.010)                      # R1 lost
        self.assertEqual(p.right('R2', 1.011), ('L2', 'R2'))
        self.assertIsNone(p.right('R3', 1.021))  # L3 lost
        p.left('L4', 1.030)
        self.assertEqual(p.right('R4', 1.031), ('L4', 'R4'))
        p.left('L5', 1.040)
        self.assertIsNone(p.right('R5', 1.050))  # too late: both dropped
        self.assertEqual(p.dropped, {'left': 2, 'right': 2})

    def test_clear_drops_the_waiting_left(self):
        """TC-DUA-010-01: a stop drops a left target that waits for its right one."""
        p = StepPairer(0.005)
        p.left('L1', 1.000)
        p.clear()
        self.assertIsNone(p.right('R1', 1.001))


class GateNodePartsTest(unittest.TestCase):

    def test_state_message_with_extra_joints(self):
        names, values = _arm_joint_values(STATE_NAMES, state_values(0.0))
        self.assertEqual(list(names), list(JOINTS))
        self.assertEqual(values, [0.0, 1.0, 2.0, 3.0, 4.0, 5.0])
        without_joint3 = [n for n in STATE_NAMES if n != 'joint3']
        self.assertIsNone(_arm_joint_values(without_joint3, [0.0] * len(without_joint3)))
        self.assertIsNone(_arm_joint_values(list(JOINTS) + ['joint1'], [0.0] * 7))

    def test_arm_still(self):
        """TC-DUA-010-01: an arm counts as stopped only when it stays still, else not by the deadline."""
        still = _ArmStill(0.01, 0.3, deadline=2.0)
        for k in range(40):
            still.sample(k * 0.01, [0.0] * 6)
        self.assertTrue(still.result[0])
        moving = _ArmStill(0.01, 0.3, deadline=2.0)
        for k in range(150):
            moving.sample(k * 0.01, [k * 0.001] * 6)
        self.assertIsNone(moving.result)
        moving.check(2.1)
        self.assertFalse(moving.result[0])

    def test_end_trial_needs_a_new_start(self):
        gate = PolicyGate(joint_limits=load_config(EXAMPLE)['limits'], max_step=load_config(EXAMPLE)['max_step'],
                          state_timeout_s=0.2, image_timeout_s=0.3, monitor_timeout_s=3.0)
        gate.start_trial(0.0)
        gate.end_trial()
        self.assertFalse(gate.active)
        decision = gate.submit_step((JOINTS, [0.0] * 6), (JOINTS, [0.0] * 6), 0.1)
        self.assertFalse(decision.accepted)


class PoseTest(unittest.TestCase):

    def test_trajectory_starts_at_the_present_pose(self):
        """TC-DUA-012-01: the first point is the present pose, so a held follower takes it."""
        current = [0.0, -1.0, 1.0, 0.5, 0.0, 0.2]
        target = [0.3, -0.2, 0.4, 0.5, 0.0, 0.8]
        points = build_trajectory(current, target, 0.3)
        self.assertEqual(points[0][0], current)
        self.assertEqual(points[-1][0], target)
        times = [t for _, t in points]
        self.assertEqual(times, sorted(times))
        self.assertAlmostEqual(times[-1] - times[0], 0.8 / 0.3, places=6)
        for (a, _), (b, _) in zip(points, points[1:]):
            self.assertLessEqual(max(abs(x - y) for x, y in zip(a, b)), 0.5 * 0.3 + 1e-9)
        short = build_trajectory(current, current, 0.3)
        self.assertGreaterEqual(short[-1][1] - short[0][1], 1.0)
        with self.assertRaises(ValueError):
            build_trajectory(current[:5], target, 0.3)
        with self.assertRaises(ValueError):
            build_trajectory(current, target, 0.0)

    def test_confirmation(self):
        """TC-SYS-007-01: only a line typed in time goes on; end of input or silence stops the command."""
        r, w = os.pipe()
        os.write(w, b'\n')
        with os.fdopen(r) as f:
            self.assertTrue(confirmed(f, 1.0))
        os.close(w)
        r, w = os.pipe()
        os.close(w)
        with os.fdopen(r) as f:
            self.assertFalse(confirmed(f, 1.0))
        r, w = os.pipe()
        with os.fdopen(r) as f:
            self.assertFalse(confirmed(f, 0.2))
        os.close(w)

    def test_arrival(self):
        tol = math.radians(2.0)
        self.assertTrue(arrived([0.0] * 6, [0.03] * 6, tol))
        self.assertFalse(arrived([0.0] * 6, [0.0] * 5 + [0.04], tol))

    def test_guard_events_end_the_move(self):
        """TC-DUA-012-01: a rejection or hold of the moving arm, or a stop, ends the move."""
        def event(kind, arms):
            return json.dumps({'time': 1.0, 'arms': arms, 'kind': kind, 'reason': 'r'})
        self.assertIsNotNone(event_failure(event('reject', ['left']), 'left'))
        self.assertIsNotNone(event_failure(event('hold', ['left']), 'left'))
        self.assertIsNone(event_failure(event('reject', ['right']), 'left'))
        self.assertIsNotNone(event_failure(event('stop', ['left', 'right']), 'left'))
        self.assertIsNotNone(event_failure('not json', 'left'))

    def test_other_command_sources(self):
        """TC-DUA-012-01: the leader or any other program on a guard input stops the pose command."""
        self.assertEqual(command_sources(['omx_pose', 'policy_gate'], 'omx_pose'), [])
        self.assertEqual(command_sources(['omx_pose', 'controller_manager'], 'omx_pose'), ['controller_manager'])

    def test_gate_state(self):
        self.assertIsNone(gate_problem(json.dumps({'active': False, 'stopping': False, 'blocked': None})))
        self.assertIsNotNone(gate_problem(json.dumps({'active': True, 'stopping': False, 'blocked': None})))
        self.assertIsNotNone(gate_problem(json.dumps({'active': False, 'stopping': False, 'blocked': 'x'})))
        self.assertIsNotNone(gate_problem(None))


if __name__ == '__main__':
    unittest.main()
