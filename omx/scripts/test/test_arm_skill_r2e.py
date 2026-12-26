"""R2e: starting where the arm was switched on (folded, gripper pressed shut, joint2 too far back)."""
import copy
import itertools
import os
import sys
import unittest

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
SCRIPTS = os.path.dirname(HERE)
sys.path.insert(0, SCRIPTS)
sys.path.insert(0, HERE)

import arm_skill as sk  # noqa: E402
import test_arm_skill_r2c as r2c  # noqa: E402
from test_arm_skill import GATE_EXAMPLE, SKILL_EXAMPLE, loose_joint4  # noqa: E402

CFG, CLOSE, HOME = r2c.CFG, r2c.CLOSE, r2c.HOME
_LIMITS, STEP, _ = sk.load_gate_values(r2c.SET, GATE_EXAMPLE)
LIMITS = dict(_LIMITS, joint3=(_LIMITS['joint3'][0], 1.65))       # configs/dual_arm.yaml of this PC
SWITCHED_ON = [-0.0491, -2.0371, 1.6812, 1.692, -0.092, -0.1534]    # 2026-12-26, first R3b try
FOLDED = [-0.0491, -1.80, 1.6812, 1.692, -0.092, -0.1534]
SLACK = CFG['start_overlap']['slack_mm']


def with_slack(mm):
    cfg = copy.deepcopy(CFG)
    cfg['start_overlap']['slack_mm'] = mm
    return cfg


def close(q, cfg=CFG):
    return sk.plan_gripper(q, CLOSE, LIMITS, STEP, cfg, cmd='close')


class Slack(unittest.TestCase):

    def test_the_pose_that_was_refused(self):
        with self.assertRaises(sk.SkillError) as cm:
            close(FOLDED, with_slack(0.0))
        self.assertEqual(cm.exception.code, 'self')
        plan = close(FOLDED)
        self.assertEqual(plan.target[5], CLOSE)
        self.assertTrue(plan.gripper_moves)
        to = sk.plan_move_to(plan.target, (200.0, 0.0, 25.0), LIMITS, STEP, CFG)
        self.assertEqual(to.target[5], CLOSE)

    def test_near_the_resting_pose(self):
        """joint2 -1.80, joint3 1.70 +-0.05 with the hand as the arm rests (joint4 1.59).

        One corner is refused: joint2 -1.85 comes forward to its limit -1.81 with the forearm already
        lifted (1.65), which takes the fingers 3.3 mm further into the body envelope."""
        for j2, j3, g in itertools.product((-1.85, -1.80, -1.75), (1.65, 1.70, 1.75), (-0.1534, -0.1)):
            with self.subTest(j2=j2, j3=j3, g=g):
                q = [-0.0491, j2, j3, 1.59, -0.092, g]
                if (j2, j3) == (-1.85, 1.65):
                    with self.assertRaises(sk.SkillError) as cm:
                        close(q, with_slack(sk.MAX_START_SLACK_MM))
                    self.assertEqual(cm.exception.code, 'self')
                    continue
                plan = close(q)
                sk.plan_move_to(plan.target, (200.0, 0.0, 25.0), LIMITS, STEP, CFG)

    def test_deeper_than_the_slack_is_refused(self):
        # joint3 1.75 comes back to its limit 1.65 and takes the fingers 5 mm further into the body.
        with self.assertRaises(sk.SkillError) as cm:
            close([-0.0491, -1.80, 1.75, 1.692, -0.092, -0.1534], with_slack(sk.MAX_START_SLACK_MM))
        self.assertEqual(cm.exception.code, 'self')

    def test_only_the_overlap_and_only_when_already_overlapping(self):
        self.assertTrue((sk.overlap_slack([0.1, 5.0, 5.0, 0.0], CFG) == sk._TOL).all())
        allowed = sk.overlap_slack([0.0, 0.0, 0.0, 40.0], CFG)
        self.assertTrue((allowed[:3] == sk._TOL).all())
        self.assertAlmostEqual(allowed[3], SLACK + sk._TOL)

    def test_measured_from_the_start_not_step_by_step(self):
        """Fake overlaps through both checks: +0.4 steps stay refused once they add up."""
        real = sk.violations
        try:
            for check, tail in ((sk.check_hold, []), (sk.check_path, [0.0])):
                for overlaps, ok in (([40.0, 40.4, 40.0], True), ([40.0, 40.4, 40.8], False), ([0.0, 0.3, 0.0], False)):
                    vals = overlaps + tail
                    sk.violations = lambda *a, vals=vals: sk.np.array([[0.0, 0.0, 0.0, v] for v in vals])
                    with self.subTest(check=check.__name__, overlaps=overlaps):
                        if ok:
                            check([HOME] * len(vals), LIMITS, CFG)
                        else:
                            with self.assertRaises(sk.SkillError):
                                check([HOME] * len(vals), LIMITS, CFG)
        finally:
            sk.violations = real

    def test_does_not_add_up_over_commands(self):
        def step(first, deepest, cmd='grip', target=FOLDED):
            return sk.Plan(cmd, FOLDED, target, 0.0, [], [], False,
                           {'start_overlap_mm': first, 'max_overlap_mm': deepest}, limits=LIMITS)
        ref = sk.limit_creep([step(50.0, 50.4)], CFG)
        self.assertEqual(ref, 50.0)
        self.assertEqual(sk.limit_creep([step(50.4, 50.45)], CFG, ref), 50.0)
        with self.assertRaises(sk.SkillError):
            sk.limit_creep([step(50.4, 50.8)], CFG, ref)
        self.assertIsNone(sk.limit_creep([step(50.4, 50.4, target=HOME)], CFG, ref))     # out of the overlap
        self.assertIsNone(sk.limit_creep([step(0.0, 48.6, 'park_fold')], CFG, ref))
        saved = {'overlap_ref_mm': 50.0}
        self.assertEqual(sk.saved_overlap_ref(saved, 'last_command', 'last_command'), 50.0)
        self.assertIsNone(sk.saved_overlap_ref(saved, 'measured', 'last_command'))
        self.assertIsNone(sk.saved_overlap_ref({}, 'last_command', 'last_command'))

    def test_config_bound(self):
        with open(SKILL_EXAMPLE, encoding='utf-8') as f:
            data = yaml.safe_load(f)
        for bad in (1.01, -0.1, None, True, float('nan')):
            with self.subTest(bad=bad), self.assertRaises(sk.SkillError):
                sk._start_overlap_config({'slack_mm': bad})
        self.assertLessEqual(data['start_overlap']['slack_mm'], 1.0)


class PressedShut(unittest.TestCase):

    def test_arm_moves_send_the_close_command(self):
        start = HOME[:5] + [-0.1534]
        for plan in (sk.plan_move_to(start, (200.0, 0.0, 40.0), LIMITS, STEP, CFG),
                     sk.plan_move_by(start, (0.0, 0.0, -20.0), LIMITS, STEP, CFG),
                     sk.plan_move_joints(start, HOME[:5], LIMITS, STEP, loose_joint4(CFG))):
            self.assertEqual(plan.target[5], CLOSE)
            self.assertFalse(plan.gripper_moves)
            low = LIMITS['gripper_joint_1'][0]
            self.assertTrue(all(p[5] >= low for p in [plan.start, *plan.points]))
        self.assertTrue(all(p.target[5] == CLOSE for p in sk.plan_park(start, LIMITS, STEP, loose_joint4(CFG))))

    def test_far_past_is_refused(self):
        with self.assertRaises(sk.SkillError) as cm:
            close(HOME[:5] + [-0.25])
        self.assertIn('손가락 벌리기', cm.exception.detail)


class TooFarBack(unittest.TestCase):

    def test_says_which_joint_which_way(self):
        for plan in (lambda: close(SWITCHED_ON), lambda: sk.plan_park(SWITCHED_ON, LIMITS, STEP, CFG),
                     lambda: sk.plan_move_to(SWITCHED_ON, (200.0, 0.0, 25.0), LIMITS, STEP, CFG)):
            with self.assertRaises(sk.SkillError) as cm:
                plan()
            self.assertEqual(cm.exception.code, 'joint_limit')
            for word in ('joint2', '앞으로 세우기', '+13°', '적어도 7°'):
                self.assertIn(word, cm.exception.detail)

    def test_direction_words(self):
        """The words match the kinematics: joint2 up raises the elbow, joint3 down raises the wrist."""
        def z(q, frame):
            return sk.arm_ik._ARM.segments(sk.np.array([q]))[0][0][frame][2]
        names = list(sk.arm_ik._ARM.names)
        more2, less3 = list(FOLDED), list(FOLDED)
        more2[1] += 0.1
        less3[2] -= 0.1
        self.assertGreater(z(more2, names.index('forearm')), z(FOLDED, names.index('forearm')))
        self.assertGreater(z(less3, names.index('wrist')), z(FOLDED, names.index('wrist')))


class CommandsFromFolded(r2c.Sequence):
    """run() from the switched-on pose with joint2 set right: close -> move_to -> park."""

    def test_sequence(self):
        link = self.link(FOLDED, gripper_stop=None)
        code, out, sent = self.run_cmd(link, 'close')
        self.assertEqual(code, 0, out)
        self.assertGreater(sk.read_saved(self.state, r2c.SET)['overlap_ref_mm'], 40.0)
        code, out, sent = self.run_cmd(link, 'move_to', '200', '0', '25', '--speed', '0.15')
        self.assertEqual(code, 0, out)
        self.assertEqual({q[5] for q in sent}, {CLOSE})
        self.assertIsNone(sk.read_saved(self.state, r2c.SET)['overlap_ref_mm'])
        code, out, sent = self.run_cmd(link, 'park', '--speed', '0.15')
        self.assertEqual(code, 0, out)
        self.assertTrue(out['at_park'])

    def test_first_move_without_close(self):
        link = self.link(FOLDED, gripper_stop=None)
        code, out, sent = self.run_cmd(link, 'move_to', '200', '0', '25')
        self.assertEqual(code, 0, out)
        self.assertTrue(all(q[5] >= -0.11 for q in sent))


for _name in [n for n in dir(r2c.Sequence) if n.startswith('test_')]:      # only the helpers are reused
    setattr(CommandsFromFolded, _name, None)


if __name__ == '__main__':
    unittest.main()
