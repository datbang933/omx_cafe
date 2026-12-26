"""R2c: the gripper keeps its last command through arm moves, the arm start rule under sag,
heights for the planner (state), and the R3b order close -> move_to x3 -> park on a sagging fake arm."""
import os
import sys
import tempfile
import unittest

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
SCRIPTS = os.path.dirname(HERE)
REPO = os.path.dirname(SCRIPTS)
sys.path.insert(0, SCRIPTS)
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(REPO, 'omx_collision_guard'))

import arm_ik  # noqa: E402
import arm_skill as sk  # noqa: E402
from test_arm_skill import GATE_EXAMPLE, SKILL_EXAMPLE, FakeLink  # noqa: E402
from test_arm_skill_park import REST, sag_link  # noqa: E402

SET = 'arm_c'           # any name: nothing is tied to left
CFG = sk.load_config(SET, SKILL_EXAMPLE)
CLOSE = CFG['gripper']['close']
TOL = CFG['arrive']['tolerance_rad']
GTOL = CFG['arrive']['gripper_tolerance_rad']
HOME = CFG['home'] + [0.5]
REST_SHUT = REST[:5] + [-0.1534]      # resting with the gripper pressed shut, as R2e switched it on


def r3_sag(cmd):
    """Steady state = command + sag: joint2 and joint3 stop 0.04 / 0.03 rad short (R3: 0.03 to 0.05)."""
    return [0.0, 0.04, 0.03, 0.0, 0.0, 0.0]


class StartRule(unittest.TestCase):

    def test_sagged_arm_starts_from_its_last_command(self):
        command = HOME[:5] + [CLOSE]
        after = [c + s for c, s in zip(command, r3_sag(command))]
        after[5] = 0.3                                              # closed on a cube
        saved = {'command': command, 'measured': after}
        # Old rule (0.025 both ways): the 0.04 rad sag sends it to measured.
        self.assertEqual(sk.choose_start(after, saved, TOL / 2)[1], 'measured')
        start, src = sk.choose_start(after, saved, TOL / 2, TOL)
        self.assertEqual((start[:5], src), (command[:5], 'last_command'))
        self.assertEqual(start[5], 0.3)                             # the gripper is not decided here

    def test_measured_when_the_command_was_not_reached_or_the_arm_moved(self):
        command = HOME[:5] + [CLOSE]
        far = list(command); far[1] += TOL + 0.01                   # a failed move: short by more than arrival
        self.assertEqual(sk.choose_start(far, {'command': command, 'measured': far}, TOL / 2, TOL),
                         (far, 'measured'))
        after = list(command); after[1] += 0.04
        moved = list(after); moved[2] += 0.03                       # moved since (> TOL / 2)
        self.assertEqual(sk.choose_start(moved, {'command': command, 'measured': after}, TOL / 2, TOL),
                         (moved, 'measured'))


class KeepGripper(unittest.TestCase):

    def test_keeps_the_last_command(self):
        command = HOME[:5] + [CLOSE]
        after = HOME[:5] + [0.3]
        measured = [v + 0.06 for v in HOME[:5]] + [0.31]            # arm far off: arm from measured
        start, arm_from = sk.choose_start(measured, {'command': command, 'measured': after}, TOL / 2, TOL)
        self.assertEqual(arm_from, 'measured')
        start, src = sk.keep_gripper(start, measured, {'command': command, 'measured': after}, GTOL)
        self.assertEqual((start[5], src), (CLOSE, 'last_command'))
        self.assertEqual(start[:5], measured[:5])

    def test_measured_without_a_command_or_when_moved(self):
        m = HOME[:5] + [0.3]
        self.assertEqual(sk.keep_gripper(m, m, None, GTOL), (m, 'measured'))
        self.assertEqual(sk.keep_gripper(m, m, {'command': [1, 2]}, GTOL), (m, 'measured'))
        self.assertEqual(sk.keep_gripper(m, m, {'command': HOME[:5] + [float('nan')], 'measured': m}, GTOL),
                         (m, 'measured'))
        opened = HOME[:5] + [0.7]                                   # someone opened it since
        start, src = sk.keep_gripper(opened, opened, {'command': HOME[:5] + [CLOSE], 'measured': m}, GTOL)
        self.assertEqual((start[5], src), (0.7, 'measured'))

    def test_plans_keep_the_start_gripper(self):
        limits, max_step, _ = sk.load_gate_values(SET, GATE_EXAMPLE)
        start = HOME[:5] + [CLOSE]
        for plan in (sk.plan_move_to(start, (200.0, 0.0, 40.0), limits, max_step, CFG),
                     sk.plan_move_by(start, (0.0, 0.0, -20.0), limits, max_step, CFG),
                     sk.plan_corrected(start, (200.0, 0.0, 50.0), 90.0, 0.0, limits, max_step, CFG)):
            self.assertTrue(all(p[-1] == CLOSE for p in plan.points), plan.cmd)
            self.assertFalse(plan.gripper_moves)


class GripperAtRest(unittest.TestCase):
    """R3b starts with close in the resting pose: joint3 past the gate limit, the model hand inside the body."""

    limits, max_step, _ = sk.load_gate_values(SET, GATE_EXAMPLE)
    limits = dict(limits, joint3=(limits['joint3'][0], 1.65))      # configs/dual_arm.yaml after R3

    def test_close_and_open_at_rest(self):
        for value in (CLOSE, CFG['gripper']['open']):
            plan = sk.plan_gripper(REST_SHUT, value, self.limits, self.max_step, CFG, cmd='close')
            self.assertEqual(plan.info['arm_clipped'], {'joint3': [1.7288, 1.65]})
            self.assertEqual(plan.target[:5], [REST[0], REST[1], 1.65, REST[3], REST[4]])
            self.assertEqual(plan.target[5], value)
            self.assertIsNotNone(plan.path['start_violation'])

    def test_closing_from_wide_open_at_rest_is_refused(self):
        """R3e: with the carpet at z 0 and 70 mm fingers the closing tips dip under the 3 mm clearance
        (by 0.012 mm). The start pose of omx/README.md has the gripper closed."""
        with self.assertRaises(sk.SkillError) as cm:
            sk.plan_gripper(REST, CLOSE, self.limits, self.max_step, CFG, cmd='close')
        self.assertEqual(cm.exception.code, 'surface')
        self.assertIn('손가락', cm.exception.detail)

    def test_too_far_outside_is_refused(self):
        example, _, _ = sk.load_gate_values(SET, GATE_EXAMPLE)     # joint3 1.62: 0.109 rad outside
        with self.assertRaises(sk.SkillError) as cm:
            sk.plan_gripper(REST, CLOSE, example, self.max_step, CFG)
        self.assertIn(cm.exception.code, ('joint_limit', 'self'))

    def test_hold_check(self):
        # From a clean pose an end that fails is refused, as check_path does.
        clean = HOME[:5] + [CLOSE]
        self.assertIsNone(sk.check_hold([clean, clean], self.limits, CFG)['start_violation'])
        with self.assertRaises(sk.SkillError) as cm:
            sk.check_hold([clean, REST], self.limits, CFG)
        self.assertIn('목표 자세', cm.exception.detail)
        # Getting worse than the start anywhere is refused.
        deeper = list(REST); deeper[2] += 0.02                     # joint3 further past its limit
        with self.assertRaises(sk.SkillError) as cm:
            sk.check_hold([REST, deeper], self.limits, CFG)
        self.assertEqual(cm.exception.code, 'joint_limit')
        self.assertIsNotNone(sk.check_hold([REST, REST], self.limits, CFG)['start_violation'])

    def test_arm_moves_from_rest_are_unchanged(self):
        with self.assertRaises(sk.SkillError):                     # check_path: the target must pass
            sk.plan_move_joints(REST, REST[:5], self.limits, self.max_step, CFG)


class Sequence(unittest.TestCase):
    """Whole commands through run() on one sagging fake arm that holds a cube (the gripper stops at 0.3)."""

    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        d = self.tmp.name
        self.sets = os.path.join(d, 'sets.yaml')
        with open(self.sets, 'w', encoding='utf-8') as f:
            f.write(f'sets:\n  {SET}:\n    follower_port: x\ncameras:\n  top: {{}}\n  wrist: {{}}\n')
        with open(SKILL_EXAMPLE, encoding='utf-8') as f:
            data = yaml.safe_load(f)
        self.cfg_path = os.path.join(d, 'skill.yaml')
        with open(self.cfg_path, 'w', encoding='utf-8') as f:
            yaml.safe_dump(data, f)
        self.state = os.path.join(d, 'state')
        # configs/dual_arm.yaml of this PC after R3: joint3 up to 1.65 (the example's 1.62 is 0.109 rad
        # from the resting joint3 1.729, more than a start may be outside).
        with open(GATE_EXAMPLE, encoding='utf-8') as f:
            gate = f.read()
        self.assertIn('joint3: [-1.52, 1.62]', gate)
        self.gate_path = os.path.join(d, 'dual_arm.yaml')
        with open(self.gate_path, 'w', encoding='utf-8') as f:
            f.write(gate.replace('joint3: [-1.52, 1.62]', 'joint3: [-1.52, 1.65]'))

    def tearDown(self):
        self.tmp.cleanup()

    def link(self, start, gripper_stop=0.3):
        link = sag_link(start, r3_sag)
        link.gripper_stop = gripper_stop
        link.close = lambda: None
        return link

    def run_cmd(self, link, *args):
        n = len(link.published)
        code, out = sk.run([*args, '--set', SET, '--sets-file', self.sets, '--config', self.cfg_path,
                            '--gate-config', self.gate_path, '--state-dir', self.state],
                           link_factory=lambda *a, **k: link)
        return code, out, link.published[n:]

    def test_close_then_moves_and_corrections_keep_the_close_value(self):
        link = self.link(HOME)
        code, out, sent = self.run_cmd(link, 'close')
        self.assertEqual(code, 0, out)
        self.assertTrue(out.get('gripper_blocked'))                 # stopped on the cube
        self.assertGreater(link.q[5], 0.29)
        for args in (('move_to', '200', '0', '25', '--speed', '0.15'),
                     ('move_by', '0', '0', '15'),
                     ('move_to', '230', '60', '25')):
            with self.subTest(args=args):
                code, out, sent = self.run_cmd(link, *args)
                self.assertEqual(code, 0, out)
                self.assertEqual(out['gripper_from'], 'last_command')
                self.assertEqual(out['start_from'], 'last_command')  # the sag no longer sends it to measured
                self.assertGreaterEqual(out['correction']['rounds'], 1)
                self.assertEqual({q[5] for q in sent}, {CLOSE})     # every message, corrections included
                self.assertGreater(link.q[5], 0.29)                 # still held (measured)
        self.assertEqual(sk.read_saved(self.state, SET)['command'][5], CLOSE)

    def test_without_a_last_command_the_measured_gripper(self):
        link = self.link(HOME[:5] + [0.42])
        code, out, sent = self.run_cmd(link, 'move_to', '200', '0', '40')
        self.assertEqual(code, 0, out)
        self.assertEqual((out['start_from'], out['gripper_from']), ('measured', 'measured'))
        self.assertTrue(all(abs(q[5] - 0.42) < 1e-9 for q in sent))

    def test_gripper_moved_by_hand_since(self):
        link = self.link(HOME)
        self.assertEqual(self.run_cmd(link, 'close')[0], 0)
        link.gripper_stop = None
        link.cmd = None                                             # nothing holds it: a hand opens it
        link.q[5] = 0.6
        code, out, sent = self.run_cmd(link, 'move_by', '0', '0', '-30')     # down from home: joint4 1.92 -> below the limit
        self.assertEqual(code, 0, out)
        self.assertEqual(out['gripper_from'], 'measured')
        self.assertTrue(all(abs(q[5] - 0.6) < 1e-9 for q in sent))

    def test_r3b_order(self):
        """close -> move_to P1, P3, P5 at z 25 (speed 0.15, correction on) -> park --speed 0.15."""
        link = self.link(REST[:5] + [0.3])                         # at the stop of the fake gripper, not wide open
        code, out, sent = self.run_cmd(link, 'close')
        self.assertEqual(code, 0, out)
        for xy in ((200, 0), (230, 60), (150, -110)):
            with self.subTest(xy=xy):
                code, out, sent = self.run_cmd(link, 'move_to', str(xy[0]), str(xy[1]), '25', '--speed', '0.15')
                self.assertEqual(code, 0, out)
                self.assertEqual({q[5] for q in sent}, {CLOSE})
                self.assertLessEqual(out['correction']['error_after_mm'], 3.0)
                err, _ = sk.tcp_error(link.q, (xy[0], xy[1], 25.0))
                self.assertLessEqual(err, 3.0)
                self.assertGreater(out['final_finger_above_table_mm'], 3.0)
                self.assertEqual(out['table_z_mm'], 0.0)
        code, out, sent = self.run_cmd(link, 'park', '--speed', '0.15')
        self.assertEqual(code, 0, out)
        self.assertTrue(out['at_park'])
        self.assertEqual([s['step'] for s in out['steps']], ['park_lift', 'park_fold'])   # already closed
        self.assertEqual({q[5] for q in sent}, {CLOSE})

    def test_state_heights(self):
        link = self.link(HOME)
        self.run_cmd(link, 'close')
        code, out, _ = self.run_cmd(link, 'state')
        self.assertEqual(code, 0, out)
        self.assertEqual(out['table_z_mm'], 0.0)
        self.assertEqual(out['box_z_mm'], [10.0, 200.0])
        self.assertEqual(out['gripper_command'], CLOSE)
        low = float(sk.pose_metrics([link.q])['finger_low_mm'][0])
        self.assertAlmostEqual(out['finger_low_mm'], low, delta=0.06)
        self.assertAlmostEqual(out['finger_above_table_mm'], low, delta=0.06)
        self.assertLess(out['finger_low_mm'], out['tcp_mm'][2])


class StartClearsTheLastCommand(unittest.TestCase):

    def test_omx_start_removes_skill_state(self):
        with open(os.path.join(REPO, 'omx'), encoding='utf-8') as f:
            text = f.read()
        start = text.index('cmd_start()') if 'cmd_start()' in text else 0
        self.assertIn('rm -f $RUN/skill_*.json', text[start:])
        self.assertEqual(os.path.basename(sk.state_path('/x', SET)), f'skill_{SET}.json')


if __name__ == '__main__':
    unittest.main()
