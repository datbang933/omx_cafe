"""One arm inverse kinematics (scripts/arm_ik.py) against model.py forward kinematics."""
import json
import math
import os
import subprocess
import sys
import unittest

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
SCRIPTS = os.path.dirname(HERE)
REPO = os.path.dirname(SCRIPTS)
sys.path.insert(0, SCRIPTS)
sys.path.insert(0, os.path.join(REPO, 'omx_collision_guard'))

import arm_ik  # noqa: E402
from omx_collision_guard import model  # noqa: E402

EXAMPLE = os.path.join(REPO, 'configs', 'dual_arm.example.yaml')
LIMITS = arm_ik.load_limits('left', EXAMPLE)


def reachable_targets(n, seed, vertical_share=0.5):
    """(x, y, z mm, pitch deg, roll rad) made by forward kinematics of joint values inside the limits.

    Reachable means what solve() covers: joint values inside the limits, hand clear of the
    body, and the grip point in front of joint 1 (the arm does not reach back over its base).
    """
    rng = np.random.default_rng(seed)
    out = []
    while len(out) < n:
        vertical = len(out) < n * vertical_share
        pitch = 90.0 if vertical else float(rng.uniform(-30.0, 90.0))
        q = [rng.uniform(*LIMITS[j]) for j in model.ARM_JOINTS[:3]]
        q4 = math.radians(pitch) - q[1] - q[2]
        lo, hi = LIMITS['joint4']
        if not lo <= q4 <= hi:
            continue
        q5 = float(rng.uniform(-math.pi / 2, math.pi / 2))
        q = q + [q4, q5]
        if arm_ik.self_contact_mm(q)[0] < 0:
            continue
        tcp = arm_ik.fk(q)['tcp_mm']
        if tcp[0] * math.cos(q[0]) + tcp[1] * math.sin(q[0]) <= 0.0:
            continue
        out.append((*tcp, pitch, q5))
    return out


def approach_of(pitch_deg, q1):
    """Approach direction asked for: pitch below the horizontal, heading of the arm plane."""
    p = math.radians(pitch_deg)
    return np.array([math.cos(p) * math.cos(q1), math.cos(p) * math.sin(q1), -math.sin(p)])


class Limits(unittest.TestCase):

    def test_limits_are_the_gate_example_values(self):
        self.assertEqual(LIMITS['joint1'], (-1.5708, 1.5708))
        self.assertEqual(LIMITS['joint2'], (-1.81, 1.60))
        self.assertEqual(LIMITS['joint3'], (-1.52, 1.62))
        self.assertEqual(LIMITS['joint4'], (-3.0, 3.0))
        self.assertEqual(LIMITS['joint5'], (-3.0, 3.0))

    def test_tcp_is_upstream_end_effector_link(self):
        self.assertEqual(arm_ik.TCP_IN_LINK5, (0.09193, -0.0016, 0.0))
        # Zero pose: the arm points along x, joint 1 axis at the origin.
        tcp = arm_ik.fk([0, 0, 0, 0, 0])['tcp_mm']
        np.testing.assert_allclose(tcp, [(0.0415 + 0.162 + 0.0287 + 0.09193) * 1000, -1.6,
                                         (0.034 + 0.0635 + 0.11315) * 1000], atol=1e-9, rtol=0)
        q = [0.3, -0.4, 0.5, 0.6, 0.7, 0.0]
        expected = model.Arm('a', (0, 0, 0), 0).point(q, 5, arm_ik.TCP_IN_LINK5) * 1000
        np.testing.assert_allclose(arm_ik.fk(q[:5])['tcp_mm'], expected, atol=1e-9, rtol=0)


class RoundTrip(unittest.TestCase):

    def test_1000_reachable_targets_within_1_mm(self):
        targets = reachable_targets(1000, seed=1)
        worst_mm, worst_deg, solved = 0.0, 0.0, 0
        for x, y, z, pitch, roll in targets:
            sol = arm_ik.solve(x, y, z, pitch_deg=pitch, roll=roll, limits=LIMITS)
            got = arm_ik.fk(sol.q)
            worst_mm = max(worst_mm, float(np.linalg.norm(np.subtract(got['tcp_mm'], (x, y, z)))))
            cos = float(np.dot(got['approach'], approach_of(pitch, sol.q[0])))
            worst_deg = max(worst_deg, math.degrees(math.acos(max(-1.0, min(1.0, cos)))))
            self.assertAlmostEqual(sol.q[4], roll, places=9)
            solved += 1
        self.assertEqual(solved, 1000)
        self.assertLessEqual(worst_mm, 1.0)
        self.assertLess(worst_deg, 0.01)

    def test_straight_down_yaw_sets_the_finger_axis(self):
        for yaw in (-80.0, -30.0, 0.0, 45.0, 90.0, 135.0):
            sol = arm_ik.solve(180.0, 60.0, 20.0, yaw_deg=yaw, limits=LIMITS)
            got = arm_ik.fk(sol.q)
            np.testing.assert_allclose(got['tcp_mm'], [180.0, 60.0, 20.0], atol=1e-6, rtol=0)
            np.testing.assert_allclose(got['approach'], [0, 0, -1], atol=1e-9, rtol=0)
            axis = got['finger_axis']
            heading = math.degrees(math.atan2(axis[1], axis[0])) % 180.0
            diff = (heading - yaw % 180.0 + 90.0) % 180.0 - 90.0
            self.assertAlmostEqual(diff, 0.0, places=6)


class Refused(unittest.TestCase):

    def refused_targets(self):
        rng = np.random.default_rng(2)
        cases = []
        for _ in range(25):   # beyond reach
            a = rng.uniform(-1.4, 1.4)
            r = rng.uniform(450, 700)
            cases.append(((r * math.cos(a), r * math.sin(a), rng.uniform(0, 100)), {}, {'unreachable'}))
        for _ in range(25):   # behind the arm: joint 1 past +-90 degrees
            a = rng.uniform(math.radians(100), math.radians(260))
            r = rng.uniform(150, 250)
            cases.append(((r * math.cos(a), r * math.sin(a), 20.0), {}, {'joint_limit'}))
        for _ in range(15):   # grip point under the work surface
            cases.append(((rng.uniform(120, 220), rng.uniform(-80, 80), rng.uniform(-60, -1)),
                          {'surface_z_mm': 0.0}, {'surface'}))
        for _ in range(15):   # next to the base: hand meets the base, or joint 3 at its limit
            cases.append(((rng.uniform(20, 95), rng.uniform(-20, 20), 20.0), {}, {'self', 'joint_limit'}))
        for _ in range(10):   # far and low with a level gripper: forearm under the surface
            cases.append(((rng.uniform(150, 200), 0.0, 5.0), {'pitch_deg': -20.0, 'surface_z_mm': 0.0},
                          {'surface', 'unreachable', 'joint_limit'}))
        bad = [((math.nan, 100, 20), {}), ((100, math.inf, 20), {}), ((150, 0, 20), {'pitch_deg': 120.0}),
               ((150, 0, 20), {'pitch_deg': 45.0, 'yaw_deg': 10.0}), (('a', 0, 20), {}),
               ((150, 0, 20), {'surface_z_mm': math.nan}), ((150, 0, 20), {'roll': math.nan}),
               ((150, 0, 20), {'yaw_deg': math.inf}), ((None, 0, 0), {}), ((150, 0, 20), {'pitch_deg': -91.0})]
        cases += [(t, kw, {'invalid'}) for t, kw in bad]
        return cases

    def test_100_targets_refused_with_reason(self):
        cases = self.refused_targets()
        self.assertEqual(len(cases), 100)
        refused = 0
        for target, kwargs, codes in cases:
            with self.assertRaises(arm_ik.IKError, msg=f'{target} {kwargs}') as ctx:
                arm_ik.solve(*target, limits=LIMITS, **kwargs)
            self.assertIn(ctx.exception.code, codes, f'{target} {kwargs}: {ctx.exception}')
            self.assertTrue(ctx.exception.detail)
            refused += 1
        self.assertEqual(refused, 100)

    def test_surface_check_rejects_a_low_forearm(self):
        # Level gripper far out: the wrist hangs lower than the grip point.
        sol = arm_ik.solve(250.0, 0.0, 60.0, pitch_deg=0.0, limits=LIMITS)
        low = arm_ik.lowest_surface_point_mm(sol.q)
        self.assertLess(low + 1.0, 60.0)
        with self.assertRaises(arm_ik.IKError) as ctx:
            arm_ik.solve(250.0, 0.0, 60.0, pitch_deg=0.0, limits=LIMITS, surface_z_mm=low + 1.0)
        self.assertEqual(ctx.exception.code, 'surface')


class CommandLine(unittest.TestCase):

    def run_tool(self, *args):
        return subprocess.run([sys.executable, os.path.join(SCRIPTS, 'arm_ik.py'), *args],
                              capture_output=True, text=True)

    def test_solve_prints_one_json_line(self):
        done = self.run_tool('solve', '200', '0', '20', '--config', EXAMPLE, '--set', 'left')
        self.assertEqual(done.returncode, 0, done.stderr)
        out = json.loads(done.stdout)
        self.assertTrue(out['ok'])
        self.assertEqual(len(out['q']), 5)

    def test_refusal_exits_1_with_reason(self):
        done = self.run_tool('solve', '600', '0', '20', '--config', EXAMPLE)
        self.assertEqual(done.returncode, 1)
        out = json.loads(done.stdout)
        self.assertEqual((out['ok'], out['reason']), (False, 'unreachable'))


if __name__ == '__main__':
    unittest.main()
