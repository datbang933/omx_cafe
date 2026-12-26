"""R2d: where a new gate trial starts (PolicyGate._start_reference, resume in configs/dual_arm.yaml)."""

import os
import sys
import tempfile
import unittest

SCRIPTS = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, SCRIPTS)

from dual_arm import JOINTS  # noqa: E402
from policy_gate import PolicyGate, load_config, normalize_resume  # noqa: E402

LIMITS = {
    'joint1': (-1.5708, 1.5708),
    'joint2': (-1.81, 1.60),
    'joint3': (-1.52, 1.65),
    'joint4': (-3.0, 3.0),
    'joint5': (-3.0, 3.0),
    'gripper_joint_1': (-0.11, 1.1),
}
MAX_STEP = {j: 0.01 for j in JOINTS[:-1]}
MAX_STEP['gripper_joint_1'] = 0.02
RESUME = {'arm_rad': 0.08, 'gripper_rad': 0.08, 'gripper_held_rad': 0.6, 'max_age_s': 300.0}
CAMERAS = ('top', 'wrist')

HOLD = [0.0, -0.20, 0.60, 0.80, 0.0, -0.10]     # last output of the previous trial (gripper closed)
SAG = [0.0, 0.04, 0.03, 0.0, 0.0, 0.0]          # R3: joint2/3 0.03 to 0.05 rad short


def make(arms=('arm_a',), resume=RESUME, cameras=CAMERAS, out_of_range='reject'):
    return PolicyGate(joint_limits=LIMITS, max_step=MAX_STEP, state_timeout_s=0.5, image_timeout_s=0.5,
                      monitor_timeout_s=3.0, arms=arms, cameras=cameras, resume=resume,
                      out_of_range=out_of_range)


def feed(gate, now, poses):
    for arm, pose in poses.items():
        assert gate.update_joint_state(arm, JOINTS, list(pose), now)
    for cam in gate.cameras:
        gate.update_image(cam, now)
    gate.update_motor_status(now, ok=True)


def run_trial(gate, start, poses, targets):
    """One trial: fresh inputs, then each {arm: values} step; returns the outputs per step."""
    gate.start_trial(start)
    feed(gate, start, poses)
    out = []
    for i, step in enumerate(targets):
        now = start + 0.01 * (i + 1)
        feed(gate, now, poses)
        decision = gate.submit({arm: (JOINTS, list(v)) for arm, v in step.items()}, now)
        assert decision.accepted, decision.reason
        out.append({arm: decision.targets[arm][1] for arm in step})
    gate.end_trial()
    return out


def settle(gate, arm, target, start=0.0, n=200):
    """A first trial that walks the output to target (from a measured pose already there)."""
    run_trial(gate, start, {arm: target}, [{arm: target}] * 3)
    assert gate.last_output[arm][0] == list(target)


def sagged(q, gripper=None):
    out = [a + b for a, b in zip(q, SAG)]
    if gripper is not None:
        out[-1] = gripper
    return out


class StartReferenceTest(unittest.TestCase):

    def test_near_last_output_starts_there(self):
        gate = make()
        settle(gate, 'arm_a', HOLD)
        out = run_trial(gate, 10.0, {'arm_a': sagged(HOLD)}, [{'arm_a': HOLD}])
        self.assertEqual(out[0]['arm_a'], HOLD)              # nothing new sent: no step toward the sag
        self.assertEqual(gate.start_from['arm_a']['arm'], 'last_output')
        self.assertEqual(gate.start_from['arm_a']['gripper'], 'last_output')
        self.assertEqual(gate.start_from['arm_a']['why'], 'near')
        self.assertAlmostEqual(gate.start_from['arm_a']['diff'][1], 0.04)

    def test_old_rule_would_have_moved_toward_the_sag(self):
        gate = make(resume=None)                             # no resume section: as before R2d
        settle(gate, 'arm_a', HOLD)
        out = run_trial(gate, 10.0, {'arm_a': sagged(HOLD)}, [{'arm_a': HOLD}])
        self.assertAlmostEqual(out[0]['arm_a'][1], -0.17)    # measured -0.16, one 0.01 step back
        self.assertEqual(gate.start_from['arm_a'], {'arm': 'measured', 'gripper': 'measured',
                                                    'why': 'no_resume_config'})

    def test_far_from_last_output_starts_from_measured(self):
        gate = make()
        settle(gate, 'arm_a', HOLD)
        moved = list(HOLD)
        moved[1] += 0.12                                     # pushed by hand / something else moved it
        out = run_trial(gate, 10.0, {'arm_a': moved}, [{'arm_a': HOLD}])
        self.assertAlmostEqual(out[0]['arm_a'][1], moved[1] - 0.01)   # max_step from the measured pose
        self.assertEqual(gate.start_from['arm_a']['arm'], 'measured')
        self.assertEqual(gate.start_from['arm_a']['why'], 'arm_moved')
        self.assertEqual(gate.start_from['arm_a']['moved'], ['joint2'])

    def test_just_inside_and_outside_arm_rad(self):
        for delta, expect in ((0.079, 'last_output'), (0.081, 'measured')):
            gate = make()
            settle(gate, 'arm_a', HOLD)
            pose = list(HOLD)
            pose[4] -= delta
            run_trial(gate, 10.0, {'arm_a': pose}, [{'arm_a': HOLD}])
            self.assertEqual(gate.start_from['arm_a']['arm'], expect, delta)

    def test_no_last_output_starts_from_measured(self):
        gate = make()
        pose = sagged(HOLD)
        out = run_trial(gate, 0.0, {'arm_a': pose}, [{'arm_a': HOLD}])
        self.assertEqual(gate.start_from['arm_a']['why'], 'no_last_output')
        self.assertAlmostEqual(out[0]['arm_a'][1], pose[1] - 0.01)

    def test_gripper_blocked_by_cube_keeps_the_close_command(self):
        gate = make()
        settle(gate, 'arm_a', HOLD)
        out = run_trial(gate, 10.0, {'arm_a': sagged(HOLD, gripper=0.3)}, [{'arm_a': HOLD}] * 5)
        self.assertEqual(gate.start_from['arm_a']['why'], 'gripper_held')
        self.assertEqual(gate.start_from['arm_a']['gripper'], 'last_output')
        self.assertEqual({o['arm_a'][-1] for o in out}, {-0.10})

    def test_gripper_blocked_old_rule_loosens(self):
        gate = make(resume=None)
        settle(gate, 'arm_a', HOLD)
        out = run_trial(gate, 10.0, {'arm_a': sagged(HOLD, gripper=0.3)}, [{'arm_a': HOLD}])
        self.assertAlmostEqual(out[0]['arm_a'][-1], 0.28)    # the R2c finding: 0.28 down to -0.10

    def test_gripper_more_closed_than_command_is_not_held(self):
        gate = make()
        last = list(HOLD)
        last[-1] = 0.6                                       # last command: open
        settle(gate, 'arm_a', last)
        pose = list(last)
        pose[-1] = 0.2                                       # closed by hand / restarted: not a cube
        out = run_trial(gate, 10.0, {'arm_a': pose}, [{'arm_a': last}])
        self.assertEqual(gate.start_from['arm_a']['arm'], 'last_output')
        self.assertEqual(gate.start_from['arm_a']['gripper'], 'measured')
        self.assertEqual(gate.start_from['arm_a']['why'], 'gripper_moved')
        self.assertAlmostEqual(out[0]['arm_a'][-1], 0.22)
        self.assertEqual(out[0]['arm_a'][:-1], last[:-1])

    def test_gripper_open_past_held_rad_is_measured(self):
        gate = make()
        settle(gate, 'arm_a', HOLD)
        run_trial(gate, 10.0, {'arm_a': sagged(HOLD, gripper=0.45)}, [{'arm_a': HOLD}])
        self.assertEqual(gate.start_from['arm_a']['gripper'], 'last_output')   # 0.55 open of -0.10
        gate2 = make()
        settle(gate2, 'arm_a', HOLD)
        out = run_trial(gate2, 10.0, {'arm_a': sagged(HOLD, gripper=0.7)}, [{'arm_a': HOLD}])
        self.assertEqual(gate2.start_from['arm_a']['gripper'], 'measured')
        self.assertAlmostEqual(out[0]['arm_a'][-1], 0.68)

    def test_old_last_output_is_not_used(self):
        gate = make()
        settle(gate, 'arm_a', HOLD)
        run_trial(gate, 400.0, {'arm_a': sagged(HOLD)}, [{'arm_a': HOLD}])
        self.assertEqual(gate.start_from['arm_a']['why'], 'old')
        self.assertEqual(gate.start_from['arm_a']['arm'], 'measured')

    def test_stop_forgets_the_last_output(self):
        gate = make()
        settle(gate, 'arm_a', HOLD)
        gate.start_trial(10.0)
        feed(gate, 10.0, {'arm_a': HOLD})
        action = gate.on_motor_alarm('{"reason": "overload"}', 10.0)
        self.assertIsNotNone(action)
        gate.record_stop_service_result(True)
        gate.record_arm_stop_result('arm_a', True)
        run_trial(gate, 11.0, {'arm_a': sagged(HOLD)}, [{'arm_a': HOLD}])
        self.assertEqual(gate.start_from['arm_a']['why'], 'no_last_output')

    def test_alarm_between_trials_forgets_too(self):
        gate = make()
        settle(gate, 'arm_a', HOLD)
        gate.update_motor_status(5.0, ok=False, reason='boot')    # no trial active
        run_trial(gate, 10.0, {'arm_a': sagged(HOLD)}, [{'arm_a': HOLD}])
        self.assertEqual(gate.start_from['arm_a']['why'], 'no_last_output')

    def test_pose_forgets_the_last_output(self):
        gate = make()
        settle(gate, 'arm_a', HOLD)
        gate.forget_last_output()                                  # GateNode.on_pose_active
        run_trial(gate, 10.0, {'arm_a': sagged(HOLD)}, [{'arm_a': HOLD}])
        self.assertEqual(gate.start_from['arm_a']['why'], 'no_last_output')

    def test_last_output_out_of_range_is_not_used(self):
        gate = make()
        settle(gate, 'arm_a', HOLD)
        gate.joint_limits['arm_a'][2] = (-1.52, 0.55)              # joint3 0.60 now outside
        target = list(HOLD)
        target[2] = 0.55
        run_trial(gate, 10.0, {'arm_a': HOLD}, [{'arm_a': target}])
        self.assertEqual(gate.start_from['arm_a']['why'], 'last_output_out_of_range')

    def test_checks_stay_the_same_when_resuming(self):
        gate = make()
        settle(gate, 'arm_a', HOLD)
        gate.start_trial(10.0)
        feed(gate, 10.0, {'arm_a': sagged(HOLD)})
        bad = list(HOLD)
        bad[2] = 1.70                                              # over the joint3 limit
        decision = gate.submit({'arm_a': (JOINTS, bad)}, 10.01)
        self.assertFalse(decision.accepted)
        self.assertIn('허용 범위', decision.reason)
        far = list(HOLD)
        far[0] = 0.5
        far[-1] = 0.5
        decision = gate.submit({'arm_a': (JOINTS, far)}, 10.02)    # max_step from the last output
        self.assertTrue(decision.accepted)
        got = decision.targets['arm_a'][1]
        self.assertAlmostEqual(got[0], 0.01)
        self.assertAlmostEqual(got[-1], -0.08)
        self.assertEqual(got[1:5], HOLD[1:5])

    def test_clamp_mode_resumes_and_clamps(self):
        gate = make(out_of_range='clamp')
        settle(gate, 'arm_a', HOLD)
        bad = list(HOLD)
        bad[-1] = -0.5
        out = run_trial(gate, 10.0, {'arm_a': sagged(HOLD, gripper=0.3)}, [{'arm_a': bad}])
        self.assertAlmostEqual(out[0]['arm_a'][-1], -0.11)        # clamped to the limit, from -0.10

    def test_two_sets_each_their_own(self):
        a, b = make(arms=('arm_a',)), make(arms=('arm_b',))
        settle(a, 'arm_a', HOLD)
        settle(b, 'arm_b', HOLD)
        moved = list(HOLD)
        moved[0] += 0.3
        run_trial(a, 10.0, {'arm_a': sagged(HOLD, gripper=0.3)}, [{'arm_a': HOLD}])
        run_trial(b, 10.0, {'arm_b': moved}, [{'arm_b': HOLD}])
        self.assertEqual(a.start_from['arm_a']['why'], 'gripper_held')
        self.assertEqual(b.start_from['arm_b']['why'], 'arm_moved')
        self.assertEqual(set(a.last_output), {'arm_a'})

    def test_omx_dual_decides_per_arm(self):
        gate = make(arms=('left', 'right'), cameras=('top', 'side'))
        run_trial(gate, 0.0, {'left': HOLD, 'right': HOLD}, [{'left': HOLD, 'right': HOLD}] * 2)
        moved = list(HOLD)
        moved[1] += 0.2
        out = run_trial(gate, 10.0, {'left': sagged(HOLD, gripper=0.3), 'right': moved},
                        [{'left': HOLD, 'right': HOLD}])
        self.assertEqual(gate.start_from['left']['why'], 'gripper_held')
        self.assertEqual(gate.start_from['right']['why'], 'arm_moved')
        self.assertEqual(out[0]['left'], HOLD)
        self.assertAlmostEqual(out[0]['right'][1], moved[1] - 0.01)

    def test_held_cube_through_four_trials(self):
        """R2c order: close, then four moves each a new trial; the follower sags and the cube blocks at 0.3."""
        gate = make()
        q = [0.0, -0.5, 1.0, 0.6, 0.0, 0.6]                       # open, start
        outputs = []
        t = 0.0

        def follow(cmd):
            goal = sagged(cmd)
            goal[-1] = max(cmd[-1], 0.3)
            return goal

        def trial(path):
            nonlocal q, t
            gate.start_trial(t)
            feed(gate, t, {'arm_a': q})
            for target in path:
                t += 0.01
                feed(gate, t, {'arm_a': q})
                d = gate.submit({'arm_a': (JOINTS, target)}, t)
                assert d.accepted, d.reason
                outputs.append(d.targets['arm_a'][1])
                q = follow(d.targets['arm_a'][1])
            gate.end_trial()
            t += 3.0

        def line(a, b, n):
            return [[x + (y - x) * (i + 1) / n for x, y in zip(a, b)] for i in range(n)]

        start = list(q)
        close = list(start)
        close[-1] = -0.10
        trial(line(start, close, 60))
        n_close = len(outputs)
        pose = close
        for k in range(4):
            nxt = list(pose)
            nxt[0] += 0.2 * (1 if k % 2 == 0 else -1)
            nxt[1] -= 0.05
            trial(line(pose, nxt, 40))
            pose = nxt
            self.assertEqual(gate.start_from['arm_a']['why'], 'gripper_held', k)
        self.assertEqual({o[-1] for o in outputs[n_close:]}, {-0.10})


class ResumeConfigTest(unittest.TestCase):

    def test_normalize(self):
        self.assertIsNone(normalize_resume(None))
        self.assertEqual(normalize_resume(RESUME), RESUME)
        for bad in ({'arm_rad': 0.08}, {**RESUME, 'extra': 1}, {**RESUME, 'arm_rad': 0},
                    {**RESUME, 'gripper_held_rad': 0.05}, {**RESUME, 'max_age_s': float('nan')}):
            with self.assertRaises(ValueError):
                normalize_resume(bad)
        with self.assertRaises(ValueError):
            make(resume={'arm_rad': 0.08})

    def test_load_config_optional_section(self):
        example = os.path.join(os.path.dirname(SCRIPTS), 'configs', 'dual_arm.example.yaml')
        config = load_config(example, ('arm_a',))
        self.assertEqual(config['resume'], RESUME)
        with open(example, encoding='utf-8') as f:
            text = f.read()
        without = text.split('\nresume:')[0] + '\n'
        with tempfile.NamedTemporaryFile('w', suffix='.yaml', delete=False) as f:
            f.write(without)
        try:
            self.assertNotIn('resume', load_config(f.name, ('arm_a',)))
        finally:
            os.unlink(f.name)
        with tempfile.NamedTemporaryFile('w', suffix='.yaml', delete=False) as f:
            f.write(without + 'resume:\n  arm_rad: 0.08\n')
        try:
            with self.assertRaises(ValueError):
                load_config(f.name, ('arm_a',))
        finally:
            os.unlink(f.name)


if __name__ == '__main__':
    unittest.main()
