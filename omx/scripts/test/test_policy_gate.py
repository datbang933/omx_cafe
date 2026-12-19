import math
import os
import sys
import unittest

SCRIPTS = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, SCRIPTS)

from dual_arm import JOINTS, prefixed_joints  # noqa: E402
from policy_gate import (  # noqa: E402
    INFERENCE_COMMAND_SERVICE,
    INFERENCE_STOP_COMMAND,
    PolicyGate,
    load_config,
    split_step,
)

JOINT_LIMITS = {
    'joint1': (-1.57, 1.57),
    'joint2': (-1.87, 1.66),
    'joint3': (-1.57, 1.68),
    'joint4': (-1.75, 1.75),
    'joint5': (-1.57, 1.57),
    'gripper_joint_1': (-0.01, 0.02),
}

MAX_STEP = {
    'joint1': 0.10,
    'joint2': 0.10,
    'joint3': 0.10,
    'joint4': 0.12,
    'joint5': 0.15,
    'gripper_joint_1': 0.005,
}


def make_gate(output_prefixed=False):
    return PolicyGate(
        joint_limits=JOINT_LIMITS,
        max_step=MAX_STEP,
        state_timeout_s=0.5,
        image_timeout_s=0.5,
        monitor_timeout_s=3.0,
        output_prefixed=output_prefixed,
    )


def feed_ready(gate, now, left_pose=None, right_pose=None):
    left = list(left_pose if left_pose is not None else [0.0, -0.5, 0.5, 0.4, 0.0, 0.0])
    right = list(right_pose if right_pose is not None else [0.0, -0.5, 0.5, 0.4, 0.0, 0.0])
    assert gate.update_joint_state('left', JOINTS, left, now)
    assert gate.update_joint_state('right', JOINTS, right, now)
    gate.update_image('top', now)
    gate.update_image('side', now)
    gate.update_motor_status(now, ok=True)


class PolicyGateTest(unittest.TestCase):

    def test_tc_dua_007_01_step_validation_and_limits(self):
        """TC-DUA-007-01: reject out-of-range, non-finite, or missing-arm steps without output."""
        # Undecided parameters must not have fabricated defaults.
        with self.assertRaises(TypeError):
            PolicyGate()

        gate = make_gate()
        gate.start_trial(0.0)
        feed_ready(gate, 0.0)

        valid_left = (JOINTS, [0.05, -0.45, 0.55, 0.45, 0.0, 0.005])
        valid_right = (JOINTS, [-0.05, -0.45, 0.55, 0.45, 0.0, 0.005])

        # Normal combined 12-DOF split and acceptance
        l_split, r_split = split_step(
            list(prefixed_joints('left')) + list(prefixed_joints('right')),
            valid_left[1] + valid_right[1],
        )
        ok_decision = gate.submit_step(l_split, r_split, 0.1)
        self.assertTrue(ok_decision.accepted)
        self.assertEqual(set(ok_decision.targets), {'left', 'right'})

        # Upper bound exceeded on arm joint (right joint2 > 1.66) — checked before clamping
        bad_upper = (JOINTS, [-0.05, 1.70, 0.55, 0.45, 0.0, 0.005])
        res = gate.submit_step(valid_left, bad_upper, 0.12)
        self.assertFalse(res.accepted)
        self.assertIsNone(res.targets)
        self.assertIsNone(res.stop_action)

        # Lower bound exceeded on gripper (left gripper_joint_1 < -0.01)
        bad_gripper_low = (JOINTS, [0.05, -0.45, 0.55, 0.45, 0.0, -0.02])
        res = gate.submit_step(bad_gripper_low, valid_right, 0.14)
        self.assertFalse(res.accepted)
        self.assertIsNone(res.targets)

        # Upper bound exceeded on gripper (right gripper_joint_1 > 0.02)
        bad_gripper_high = (JOINTS, [-0.05, -0.45, 0.55, 0.45, 0.0, 0.03])
        res = gate.submit_step(valid_left, bad_gripper_high, 0.16)
        self.assertFalse(res.accepted)
        self.assertIsNone(res.targets)

        # Non-finite values on either arm
        for bad_num in (math.nan, math.inf, -math.inf):
            with self.subTest(bad_num=bad_num):
                bad_pos = list(valid_left[1])
                bad_pos[2] = bad_num
                res = gate.submit_step((JOINTS, bad_pos), valid_right, 0.18)
                self.assertFalse(res.accepted)
                self.assertIsNone(res.targets)

        # Missing one arm bundle (all-or-nothing: neither arm receives output)
        for pair in ((valid_left, None), (None, valid_right)):
            with self.subTest(pair=pair):
                res = gate.submit_step(pair[0], pair[1], 0.2)
                self.assertFalse(res.accepted)
                self.assertIsNone(res.targets)

    def test_tc_dua_008_01_step_limit_and_new_trial_reference(self):
        """TC-DUA-008-01: clamp step deltas per joint and reset reference on a new trial."""
        gate = make_gate()
        gate.start_trial(0.0)
        start_left = [0.0, -0.5, 0.5, 0.4, 0.0, 0.0]
        start_right = [0.0, -0.5, 0.5, 0.4, 0.0, 0.0]
        feed_ready(gate, 0.0, start_left, start_right)

        # Large positive jump on left, large negative jump on right (all within JOINT_LIMITS)
        target_left = [1.0, 1.0, 1.5, 1.4, 1.0, 0.02]
        target_right = [-1.0, -1.5, -1.0, -1.0, -1.0, -0.01]

        d1 = gate.submit_step((JOINTS, target_left), (JOINTS, target_right), 0.1)
        self.assertTrue(d1.accepted)
        out_l1 = d1.targets['left'][1]
        out_r1 = d1.targets['right'][1]
        for idx, joint in enumerate(JOINTS):
            self.assertAlmostEqual(out_l1[idx] - start_left[idx], MAX_STEP[joint], places=12)
            self.assertAlmostEqual(out_r1[idx] - start_right[idx], -MAX_STEP[joint], places=12)

        # Even if measured pose lags behind, step 2 clamps relative to step 1's accepted target
        feed_ready(gate, 0.2, start_left, start_right)
        d2 = gate.submit_step((JOINTS, target_left), (JOINTS, target_right), 0.2)
        self.assertTrue(d2.accepted)
        out_l2 = d2.targets['left'][1]
        out_r2 = d2.targets['right'][1]
        for idx, joint in enumerate(JOINTS):
            self.assertAlmostEqual(out_l2[idx] - out_l1[idx], MAX_STEP[joint], places=12)
            self.assertAlmostEqual(out_r2[idx] - out_r1[idx], -MAX_STEP[joint], places=12)

        # New trial must start from its newly received current pose, not previous trial's target
        gate.start_trial(10.0)
        new_left = [0.5, -0.2, 0.3, -0.1, 0.2, 0.01]
        new_right = [-0.5, -0.2, 0.3, -0.1, -0.2, 0.01]
        feed_ready(gate, 10.1, new_left, new_right)
        d3 = gate.submit_step((JOINTS, target_left), (JOINTS, target_right), 10.2)
        self.assertTrue(d3.accepted)
        out_l3 = d3.targets['left'][1]
        out_r3 = d3.targets['right'][1]
        for idx, joint in enumerate(JOINTS):
            self.assertLessEqual(abs(out_l3[idx] - new_left[idx]), MAX_STEP[joint] + 1e-12)
            self.assertLessEqual(abs(out_r3[idx] - new_right[idx]), MAX_STEP[joint] + 1e-12)
        self.assertAlmostEqual(out_l3[0], new_left[0] + MAX_STEP['joint1'], places=12)
        self.assertAlmostEqual(out_r3[0], new_right[0] - MAX_STEP['joint1'], places=12)

    def test_tc_dua_009_01_stop_conditions_and_reject_only(self):
        """TC-DUA-009-01: stop both arms on hold/stop/motor/stale conditions; reject-only continues."""
        valid_step = ((JOINTS, [0.0, -0.5, 0.5, 0.4, 0.0, 0.0]), (JOINTS, [0.0, -0.5, 0.5, 0.4, 0.0, 0.0]))

        # Must not emit before initial valid state, both images, and normal motor status
        gate = make_gate()
        gate.start_trial(0.0)
        gate.update_joint_state('left', JOINTS, [0.0] * 6, 0.05)
        gate.update_image('top', 0.05)
        gate.update_motor_status(0.05, ok=True)
        pre = gate.submit_step(*valid_step, 0.1)
        self.assertFalse(pre.accepted)
        self.assertIsNone(pre.stop_action)

        # Reject-only collision guard event does NOT stop the trial, but records the event
        feed_ready(gate, 0.2)
        reject_payload = '{"time": 0.25, "arms": ["left"], "kind": "reject", "reason": "too close"}'
        self.assertIsNone(gate.on_guard_event(reject_payload, 0.25))
        self.assertFalse(gate.stopped)
        self.assertEqual(len(gate.trial_events), 1)
        self.assertEqual(gate.trial_events[0]['kind'], 'reject')
        self.assertTrue(gate.submit_step(*valid_step, 0.3).accepted)

        # Each stop trigger independently halts both arms
        scenarios = (
            'guard_hold',
            'guard_stop',
            'motor_alarm_topic',
            'motor_status_alarm',
            'motor_status_stale',
            'left_state_stale',
            'side_image_stale',
        )
        for scenario in scenarios:
            with self.subTest(scenario=scenario):
                g = make_gate()
                g.start_trial(0.0)
                feed_ready(g, 0.1)
                self.assertTrue(g.submit_step(*valid_step, 0.15).accepted)

                if scenario == 'guard_hold':
                    stop = g.on_guard_event(
                        '{"time": 0.2, "arms": ["left"], "kind": "hold", "reason": "would hit"}',
                        0.2,
                    )
                    self.assertIsNotNone(stop)
                elif scenario == 'guard_stop':
                    stop = g.on_guard_event(
                        '{"time": 0.2, "arms": ["left", "right"], "kind": "stop", "reason": "closing"}',
                        0.2,
                    )
                    self.assertIsNotNone(stop)
                elif scenario == 'motor_alarm_topic':
                    stop = g.on_motor_alarm('{"reason": "overheat"}', 0.2)
                    self.assertIsNotNone(stop)
                elif scenario == 'motor_status_alarm':
                    stop = g.update_motor_status_json('{"alarm_active": true, "reason": "hw_error"}', 0.2)
                    self.assertIsNotNone(stop)
                elif scenario == 'motor_status_stale':
                    g.update_joint_state('left', JOINTS, [0.0] * 6, 3.0)
                    g.update_joint_state('right', JOINTS, [0.0] * 6, 3.0)
                    g.update_image('top', 3.0)
                    g.update_image('side', 3.0)
                    res = g.submit_step(*valid_step, 3.1)
                    self.assertFalse(res.accepted)
                    self.assertIsNotNone(res.stop_action)
                elif scenario == 'left_state_stale':
                    g.update_joint_state('right', JOINTS, [0.0] * 6, 0.55)
                    g.update_image('top', 0.55)
                    g.update_image('side', 0.55)
                    g.update_motor_status(0.55, ok=True)
                    res = g.submit_step(*valid_step, 0.6)
                    self.assertFalse(res.accepted)
                    self.assertIsNotNone(res.stop_action)
                elif scenario == 'side_image_stale':
                    g.update_joint_state('left', JOINTS, [0.0] * 6, 0.55)
                    g.update_joint_state('right', JOINTS, [0.0] * 6, 0.55)
                    g.update_image('top', 0.55)
                    g.update_motor_status(0.55, ok=True)
                    res = g.submit_step(*valid_step, 0.6)
                    self.assertFalse(res.accepted)
                    self.assertIsNotNone(res.stop_action)

                self.assertTrue(g.stopped)
                self.assertTrue(g.trial_failed)
                late = g.submit_step(*valid_step, 4.0)
                self.assertFalse(late.accepted)
                self.assertIsNone(late.targets)

    def test_req_dua_010_stop_clears_queue_holds_gripper_and_requires_confirmations(self):
        """REQ-DUA-010: drop queued steps, emit STOP + 6-joint holds, block late targets & unconfirmed restart."""
        gate = make_gate(output_prefixed=True)
        gate.start_trial(0.0)
        pose_l = [0.1, -0.4, 0.4, 0.3, 0.0, 0.015]
        pose_r = [-0.1, -0.4, 0.4, 0.3, 0.0, 0.012]
        feed_ready(gate, 0.0, pose_l, pose_r)

        step = ((JOINTS, pose_l), (JOINTS, pose_r))
        self.assertTrue(gate.enqueue_step(*step))
        self.assertTrue(gate.enqueue_step(*step))
        self.assertEqual(gate.pending_count, 2)

        stop = gate.on_motor_alarm('{"reason": "overheat"}', 0.1)
        self.assertIsNotNone(stop)
        self.assertTrue(stop.request_stop_service)
        self.assertEqual(stop.service_name, INFERENCE_COMMAND_SERVICE)
        self.assertEqual(stop.command, 'STOP')
        self.assertEqual(stop.command_code, INFERENCE_STOP_COMMAND)
        self.assertEqual(stop.dropped_steps, 2)
        self.assertEqual(gate.pending_count, 0)

        # Hold targets include all 6 joints including gripper_joint_1
        self.assertEqual(stop.hold_targets['left'], (prefixed_joints('left'), pose_l))
        self.assertEqual(stop.hold_targets['right'], (prefixed_joints('right'), pose_r))

        # Clearing motor alarm does not auto-resume a failed trial
        self.assertIsNone(gate.update_motor_status(0.2, ok=True))
        self.assertTrue(gate.stopped)
        self.assertFalse(gate.enqueue_step(*step))
        self.assertFalse(gate.submit_step(*step, 0.25).accepted)

        # Cannot start next trial until STOP service AND both arm stops are confirmed
        gate.record_stop_service_result(True)
        gate.record_arm_stop_result('left', True)
        gate.record_arm_stop_result('right', False, 'still moving')
        self.assertFalse(gate.stop_confirmed())
        self.assertEqual(len(gate.unconfirmed_reasons()), 1)
        with self.assertRaises(RuntimeError):
            gate.start_trial(1.0)

        gate.record_arm_stop_result('right', True)
        self.assertTrue(gate.stop_confirmed())
        gate.start_trial(1.0)
        self.assertFalse(gate.stopped)


class OutOfRangeClamp(unittest.TestCase):
    """out_of_range: clamp moves a target past a limit onto the limit instead of dropping the step."""

    def make(self, mode):
        gate = PolicyGate(joint_limits=JOINT_LIMITS, max_step=MAX_STEP, state_timeout_s=0.5,
                          image_timeout_s=0.5, monitor_timeout_s=3.0, out_of_range=mode)
        gate.start_trial(0.0)
        # rest pose at the joint2 limit, as the follower was while recording
        feed_ready(gate, 0.0, [0.0, -1.85, 1.6, 0.4, 0.0, 0.0], [0.0, -1.85, 1.6, 0.4, 0.0, 0.0])
        return gate

    def test_reject_drops_step(self):
        gate = self.make('reject')
        step = (JOINTS, [0.0, -2.1, 1.6, 0.4, 0.0, 0.0])
        decision = gate.submit_step(step, step, 0.01)
        self.assertFalse(decision.accepted)

    def test_clamp_sends_limit(self):
        gate = self.make('clamp')
        step = (JOINTS, [0.0, -2.1, 1.9, 0.4, 0.0, 0.0])
        decision = gate.submit_step(step, step, 0.01)
        self.assertTrue(decision.accepted)
        names, values = decision.targets['left']
        self.assertAlmostEqual(values[1], -1.87)   # joint2 lower limit (within max_step of -1.85)
        self.assertAlmostEqual(values[2], 1.68)    # joint3 upper limit

    def test_clamp_still_rejects_non_finite(self):
        gate = self.make('clamp')
        step = (JOINTS, [0.0, float('nan'), 1.6, 0.4, 0.0, 0.0])
        decision = gate.submit_step(step, step, 0.01)
        self.assertFalse(decision.accepted)

    def test_unknown_mode_refused(self):
        with self.assertRaises(ValueError):
            PolicyGate(joint_limits=JOINT_LIMITS, max_step=MAX_STEP, state_timeout_s=0.5,
                       image_timeout_s=0.5, monitor_timeout_s=3.0, out_of_range='ignore')


def example_one_arm():
    """First set and the cameras of configs/sets.example.yaml (the code does not name sets)."""
    import yaml
    path = os.path.join(os.path.dirname(SCRIPTS), 'configs', 'sets.example.yaml')
    with open(path, encoding='utf-8') as f:
        data = yaml.safe_load(f)
    return next(iter(data['sets'])), tuple(data['cameras'])


class SingleArmGate(unittest.TestCase):
    """One arm (6-DOF steps): arms=(<set>,), cameras from sets.yaml (P1b)."""

    def make(self, out_of_range='reject', arm=None, cameras=None, output_prefixed=False):
        set_name, cams = example_one_arm()
        self.arm = arm or set_name
        self.cameras = cameras or cams
        gate = PolicyGate(joint_limits=JOINT_LIMITS, max_step=MAX_STEP, state_timeout_s=0.5,
                          image_timeout_s=0.5, monitor_timeout_s=3.0, out_of_range=out_of_range,
                          arms=(self.arm,), cameras=self.cameras, output_prefixed=output_prefixed)
        gate.start_trial(0.0)
        self.assertTrue(gate.update_joint_state(self.arm, JOINTS, [0.0, -0.5, 0.5, 0.4, 0.0, 0.0], 0.0))
        for cam in self.cameras:
            gate.update_image(cam, 0.0)
        gate.update_motor_status(0.0, ok=True)
        return gate

    def test_six_dof_step_accepted(self):
        gate = self.make()
        ok, missing = gate.ready(0.01)
        self.assertTrue(ok, missing)
        target = [0.05, -0.45, 0.55, 0.45, 0.0, 0.005]
        decision = gate.submit_vector(target, 0.01)
        self.assertTrue(decision.accepted, decision.reason)
        self.assertEqual(set(decision.targets), {self.arm})
        names, values = decision.targets[self.arm]
        self.assertEqual(names, JOINTS)
        for got, want in zip(values, target):
            self.assertAlmostEqual(got, want)
        # The same step as one (names, values) bundle.
        decision = gate.submit({self.arm: (JOINTS, target)}, 0.02)
        self.assertTrue(decision.accepted, decision.reason)

    def test_out_of_range_clamped_to_limit(self):
        gate = self.make('clamp')
        decision = gate.submit_vector([0.0, -1.95, 1.6, 0.4, 0.0, 0.0], 0.01)
        self.assertTrue(decision.accepted, decision.reason)
        values = decision.targets[self.arm][1]
        # joint2 -1.95 -> lower limit -1.87, then max_step 0.10 from -0.5 -> -0.6
        self.assertAlmostEqual(values[1], -0.6)
        self.assertAlmostEqual(values[2], 0.6)   # joint3 1.6 within limit, max_step from 0.5
        # Close to the limit: the clamp itself shows.
        gate = self.make('clamp')
        gate.update_joint_state(self.arm, JOINTS, [0.0, -1.85, 1.6, 0.4, 0.0, 0.0], 0.0)
        decision = gate.submit_vector([0.0, -1.95, 1.75, 0.4, 0.0, 0.0], 0.01)
        self.assertTrue(decision.accepted, decision.reason)
        self.assertAlmostEqual(decision.targets[self.arm][1][1], -1.87)
        self.assertAlmostEqual(decision.targets[self.arm][1][2], 1.68)
        # reject mode drops the same step.
        gate = self.make('reject')
        decision = gate.submit_vector([0.0, -1.95, 0.5, 0.4, 0.0, 0.0], 0.01)
        self.assertFalse(decision.accepted)
        self.assertIn('joint2', decision.reason)

    def test_wrong_dimension_rejected(self):
        gate = self.make('clamp')
        for bad in ([0.0] * 5, [0.0] * 7, [0.0] * 12):
            decision = gate.submit_vector(bad, 0.01)
            self.assertFalse(decision.accepted)
            self.assertIsNone(decision.targets)
            self.assertIn('차원', decision.reason)
        # A bundle with 5 values, or with a 12-DOF dual step, is refused too.
        decision = gate.submit({self.arm: (JOINTS[:5], [0.0] * 5)}, 0.01)
        self.assertFalse(decision.accepted)
        decision = gate.submit({'left': (JOINTS, [0.0] * 6), 'right': (JOINTS, [0.0] * 6)}, 0.01)
        self.assertFalse(decision.accepted)
        # Nothing was sent, so the next good step still starts from the present pose.
        decision = gate.submit_vector([0.0, -0.5, 0.5, 0.4, 0.0, 0.0], 0.02)
        self.assertTrue(decision.accepted, decision.reason)

    def test_any_set_name_and_prefixed_names(self):
        gate = self.make(arm='arm_a', output_prefixed=True)
        names = [f'arm_a_{j}' for j in JOINTS]
        decision = gate.submit({'arm_a': (names, [0.0, -0.5, 0.5, 0.4, 0.0, 0.0])}, 0.01)
        self.assertTrue(decision.accepted, decision.reason)
        self.assertEqual(decision.targets['arm_a'][0], tuple(names))

    def test_stop_holds_the_one_arm(self):
        gate = self.make()
        self.assertTrue(gate.enqueue({self.arm: (JOINTS, [0.0, -0.5, 0.5, 0.4, 0.0, 0.0])}))
        action = gate.check_stop(0.6)   # joint state older than state_timeout_s
        self.assertIsNotNone(action)
        self.assertEqual(set(action.hold_targets), {self.arm})
        self.assertEqual(action.dropped_steps, 1)
        gate.record_stop_service_result(True)
        self.assertFalse(gate.stop_confirmed())
        gate.record_arm_stop_result(self.arm, True)
        self.assertTrue(gate.stop_confirmed())

    def test_missing_camera_keeps_gate_closed(self):
        gate = self.make()
        gate.start_trial(1.0)
        gate.update_joint_state(self.arm, JOINTS, [0.0, -0.5, 0.5, 0.4, 0.0, 0.0], 1.0)
        gate.update_image(self.cameras[0], 1.0)
        gate.update_motor_status(1.0, ok=True)
        decision = gate.submit_vector([0.0, -0.5, 0.5, 0.4, 0.0, 0.0], 1.01)
        self.assertFalse(decision.accepted)
        if len(self.cameras) > 1:
            self.assertIn(self.cameras[1], decision.reason)
        with self.assertRaises(ValueError):
            gate.update_image('side' if 'side' not in self.cameras else 'nowhere', 1.0)

    def test_load_config_for_one_arm(self):
        import tempfile
        import yaml
        example = os.path.join(os.path.dirname(SCRIPTS), 'configs', 'dual_arm.example.yaml')
        with open(example, encoding='utf-8') as f:
            data = yaml.safe_load(f)
        arm, _ = example_one_arm()
        flat = isinstance(data['limits'], dict) and 'joint1' in data['limits']
        with tempfile.TemporaryDirectory() as tmp:
            path = os.path.join(tmp, 'gate.yaml')
            if not flat:
                data['limits'] = {arm: data['limits'][next(iter(data['limits']))]}
                data['max_step'] = {arm: data['max_step'][next(iter(data['max_step']))]}
            with open(path, 'w', encoding='utf-8') as f:
                yaml.safe_dump(data, f)
            config = load_config(path, arms=(arm,))
            PolicyGate(joint_limits=config['limits'], max_step=config['max_step'], state_timeout_s=0.5,
                       image_timeout_s=0.5, monitor_timeout_s=3.0, arms=(arm,), cameras=('top',))


if __name__ == '__main__':
    unittest.main()
