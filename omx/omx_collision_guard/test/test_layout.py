"""The example layout and the guard.yaml reader."""
import math
import os
import tempfile
import unittest

import numpy as np

from omx_collision_guard import layout
from omx_collision_guard.arbiter import Arbiter
from omx_collision_guard.distance import clearance
from omx_collision_guard.model import Arm, JOINTS, WRIST

EXAMPLE = os.path.join(
    os.path.dirname(__file__), '..', '..', 'configs', 'guard.example.yaml')
JOINT2 = np.array([0.0, 0.0975])
UPPER = np.array([0.0415, 0.11315])
FORE = 0.162


def reach(arm, target, tool, joint5=0.0):
    """Joint positions that put a point tool metres along the gripper axis on target, gripper level."""
    target = np.asarray(target, float)
    rel = target - arm.base
    j1 = math.remainder(math.atan2(rel[1], rel[0]) - math.radians(arm.yaw_deg), 2 * math.pi)
    wrist = np.array([math.hypot(rel[0], rel[1]) - tool, rel[2]]) - JOINT2
    upper = math.hypot(*UPPER)
    upper_angle = math.atan2(UPPER[1], UPPER[0])
    elbow = -math.acos((wrist @ wrist - upper ** 2 - FORE ** 2) / (2 * upper * FORE))
    shoulder = math.atan2(wrist[1], wrist[0]) - math.atan2(
        FORE * math.sin(elbow), upper + FORE * math.cos(elbow))
    q2 = upper_angle - shoulder
    q3 = -elbow - upper_angle
    q = np.array([j1, q2, q3, -q2 - q3, joint5, 0.0])
    np.testing.assert_allclose(arm.point(q, WRIST, (tool, 0, 0)), target, atol=1e-9)
    return q


class ExampleLayoutTest(unittest.TestCase):
    """configs/guard.example.yaml: two arms side by side, 300 mm apart, both working towards +y."""

    @classmethod
    def setUpClass(cls):
        cls.layout = layout.load(EXAMPLE)
        left, right = cls.layout.arms['left'], cls.layout.arms['right']
        cls.left_front = reach(left, (-0.15, 0.2, 0.05), 0.1)
        cls.right_front = reach(right, (0.15, 0.2, 0.05), 0.1)
        cls.left_middle = reach(left, (0.0, 0.2, 0.05), 0.1)
        cls.right_middle = reach(right, (0.0, 0.2, 0.05), 0.1)
        cls.left_across = reach(left, (0.07, 0.2, 0.05), 0.1)

    def test_tc_sys_001_01_both_arms_face_plus_y_at_joint1_zero(self):
        """TC-SYS-001-01: the example bases are at x -150 and 150 mm and reach towards +y."""
        for name, x in (('left', -150.0), ('right', 150.0)):
            arm = self.layout.arms[name]
            np.testing.assert_allclose(arm.base / 0.001, (x, 0.0, 0.0), atol=1e-9)
            tip = arm.point(np.zeros(6), WRIST)
            direction = (tip - arm.base)[:2]
            self.assertAlmostEqual(direction[0], 0.0, places=9)
            self.assertGreater(direction[1], 0.1)

    def arbiter(self, left, right, guard=None):
        arbiter = Arbiter(guard or self.layout, rejoin_max_diff=3.0)
        arbiter.joint_states('left', JOINTS, list(left), 0.0)
        arbiter.joint_states('right', JOINTS, list(right), 0.0)
        return arbiter

    @staticmethod
    def trajectory(poses, period=0.5):
        return [(list(p), period * (k + 1)) for k, p in enumerate(poses)]

    def test_each_arm_in_front_of_its_own_base_passes(self):
        arbiter = self.arbiter(self.left_front, self.right_front)
        self.assertTrue(arbiter.command('left', JOINTS, self.trajectory([self.left_middle]), 0.0).forward)
        self.assertTrue(arbiter.command('right', JOINTS, self.trajectory([self.right_front]), 0.0).forward)

    def test_both_reaching_for_the_middle_is_blocked(self):
        arbiter = self.arbiter(self.left_front, self.right_front)
        self.assertTrue(arbiter.command('left', JOINTS, self.trajectory([self.left_middle]), 0.0).forward)
        verdict = arbiter.command('right', JOINTS, self.trajectory([self.right_middle]), 0.01)
        self.assertFalse(verdict.forward)
        self.assertRegex(verdict.reason, r'^right \w+ would hit left \w+$')

    def test_reaching_across_within_clearance_is_blocked(self):
        arbiter = self.arbiter(self.left_front, self.right_front)
        verdict = arbiter.command('left', JOINTS, self.trajectory([self.left_across]), 0.0)
        self.assertFalse(verdict.forward)
        self.assertRegex(verdict.reason, r'^left \w+ would come within 1\d mm of right \w+$')

    def test_a_held_object_is_checked(self):
        with open(EXAMPLE, encoding='utf-8') as f:
            text = f.read()
        tray = '[{name: tray, capsule: {from: [120, -100, 0], to: [120, 100, 0], radius: 15}}]'
        holding = text.replace('    holds: []\n    # 그리퍼에', f'    holds: {tray}\n    # 그리퍼에', 1)
        self.assertNotEqual(holding, text)
        handle = tempfile.NamedTemporaryFile('w', suffix='.yaml', delete=False, encoding='utf-8')
        handle.write(holding)
        handle.close()
        self.addCleanup(os.unlink, handle.name)
        guard = layout.load(handle.name)
        for g, passes in ((self.layout, True), (guard, False)):
            arbiter = self.arbiter(self.left_front, self.right_front, g)
            verdict = arbiter.command('left', JOINTS, self.trajectory([self.left_middle]), 0.0)
            self.assertEqual(verdict.forward, passes)
        self.assertIn('right tray', verdict.reason)

    def test_upstream_start_pose_collides_unless_one_arm_waits(self):
        a, b = Arm('a', (0, 0, 0), 0.0), Arm('b', (0.55, 0, 0), 180.0)
        reaching = np.zeros(6)
        folded = np.array([0, -1.57, 1.57, 1.57, 0, 0])
        self.assertLess(clearance(a, reaching[None], b, reaching[None])[0], 0.0)
        self.assertGreater(clearance(a, reaching[None], b, folded[None])[0], 0.1)


class ReaderTest(unittest.TestCase):

    def write(self, text):
        handle = tempfile.NamedTemporaryFile('w', suffix='.yaml', delete=False)
        handle.write(text)
        handle.close()
        self.addCleanup(os.unlink, handle.name)
        return handle.name

    def test_example_values(self):
        result = layout.load(EXAMPLE)
        self.assertEqual(set(result.arms), {'left', 'right'})
        self.assertAlmostEqual(result.clearance, 0.020)
        self.assertAlmostEqual(result.stop_clearance, 0.010)
        self.assertAlmostEqual(result.lookahead, 0.15)
        self.assertAlmostEqual(result.velocity_deadband, math.radians(0.3))
        self.assertAlmostEqual(result.drift, 0.003)
        np.testing.assert_allclose(result.arms['left'].base, (-0.15, 0, 0))
        np.testing.assert_allclose(result.arms['right'].base, (0.15, 0, 0))
        self.assertEqual(result.arms['left'].yaw_deg, 90.0)
        self.assertEqual(result.arms['right'].yaw_deg, 90.0)
        self.assertEqual(result.arms['left'].names, result.arms['right'].names)    # nothing held

    def test_selects_sets(self):
        self.assertEqual(set(layout.load(EXAMPLE, ['right']).arms), {'right'})
        with self.assertRaisesRegex(ValueError, 'no entry for set middle'):
            layout.load(EXAMPLE, ['left', 'middle'])

    def test_rejects_metres(self):
        path = self.write('sets:\n  a: {base: [0, 0, 0], yaw: 0}\n  b: {base: [0.3, 0, 0], yaw: 180}\n')
        with self.assertRaisesRegex(ValueError, 'less than 100 mm apart'):
            layout.load(path)
        path = self.write(
            'sets:\n  a:\n    base: [0, 0, 0]\n    yaw: 0\n'
            '    holds: [{name: cup, sphere: {center: [120, 0, 0], radius: 0.025}}]\n')
        with self.assertRaisesRegex(ValueError, 'millimetres'):
            layout.load(path)

    def test_rejects_unknown_keys(self):
        with self.assertRaisesRegex(ValueError, 'unknown keys'):
            layout.load(self.write('clearence: 20\nsets:\n  a: {base: [0, 0, 0], yaw: 0}\n'))
        with self.assertRaisesRegex(ValueError, 'unknown keys'):
            layout.load(self.write('sets:\n  a: {base: [0, 0, 0], yaw: 0, hold: []}\n'))

    def test_reads_the_tuning_values(self):
        sets = 'sets:\n  a: {base: [0, 0, 0], yaw: 0}\n'
        result = layout.load(self.write('velocity_deadband: 0.5\ndrift: 4\n' + sets))
        self.assertAlmostEqual(result.velocity_deadband, math.radians(0.5))
        self.assertAlmostEqual(result.drift, 0.004)
        result = layout.load(self.write(sets))
        self.assertAlmostEqual(result.velocity_deadband, math.radians(0.3))
        self.assertAlmostEqual(result.drift, 0.003)
        with self.assertRaisesRegex(ValueError, 'millimetres'):
            layout.load(self.write('drift: 0.003\n' + sets))
        with self.assertRaisesRegex(ValueError, 'drift must be smaller than stop_clearance'):
            layout.load(self.write('drift: 10\n' + sets))
        with self.assertRaisesRegex(ValueError, 'between 0 and 5 degrees'):
            layout.load(self.write('velocity_deadband: 10\n' + sets))

    def test_rejects_values_that_are_not_finite(self):
        """REQ-STA-006: positions, directions and limits must be finite numbers."""
        sets = 'sets:\n  a: {base: [0, 0, 0], yaw: 0}\n  b: {base: [300, 0, 0], yaw: 90}\n'
        for text in ('clearance: .nan\n' + sets,
                     'stop_clearance: .inf\n' + sets,
                     'drift: .nan\n' + sets,
                     'lookahead: .nan\n' + sets,
                     'sets:\n  a: {base: [.nan, 0, 0], yaw: 0}\n',
                     'sets:\n  a: {base: [0, 0, 0], yaw: .inf}\n',
                     'sets:\n  a:\n    base: [0, 0, 0]\n    yaw: 0\n'
                     '    holds: [{name: cup, sphere: {center: [120, 0, 0], radius: .nan}}]\n'):
            with self.subTest(text=text), self.assertRaisesRegex(ValueError, 'finite|must be'):
                layout.load(self.write(text))

    def test_tc_sta_006_02_stop_clearance_equal_to_clearance_is_taken(self):
        """TC-STA-006-02 (the file part): equal clearances load, a wider stop is refused."""
        sets = 'sets:\n  a: {base: [0, 0, 0], yaw: 0}\n'
        result = layout.load(self.write('clearance: 15\nstop_clearance: 15\n' + sets))
        self.assertAlmostEqual(result.stop_clearance, result.clearance)
        with self.assertRaisesRegex(ValueError, 'no entry for set right'):
            layout.load(self.write(sets), ['a', 'right'])

    def test_rejects_stop_wider_than_clearance(self):
        with self.assertRaisesRegex(ValueError, 'stop_clearance'):
            layout.load(self.write(
                'clearance: 10\nstop_clearance: 20\nsets:\n  a: {base: [0, 0, 0], yaw: 0}\n'))


if __name__ == '__main__':
    unittest.main()
