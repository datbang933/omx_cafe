import math
import unittest

import numpy as np

from omx_collision_guard.distance import clearance, segment_distance
from omx_collision_guard.model import Arm, WRIST, bowl_spheres

JOINT2_HEIGHT = 0.034 + 0.0635
UPPER = np.array([0.0415, 0.11315])
FORE = np.array([0.162, 0.0])


def plane_wrist(q2, q3, q4, distance):
    """Vertical-plane model from the URDF joint offsets: (forward, up) of a point on the gripper axis."""
    def rotate(angle, v):
        c, s = math.cos(angle), math.sin(angle)
        return np.array([c * v[0] + s * v[1], -s * v[0] + c * v[1]])
    p3 = np.array([0.0, JOINT2_HEIGHT]) + rotate(q2, UPPER)
    p4 = p3 + rotate(q2 + q3, FORE)
    return p4 + rotate(q2 + q3 + q4, np.array([distance, 0.0]))


class KinematicsTest(unittest.TestCase):

    def test_known_pose(self):
        arm = Arm('a', (0.0, 0.0, 0.0), 180.0)
        q = [-math.pi, math.radians(-20), math.radians(45), math.radians(-25), 0.0, 0.0]
        np.testing.assert_allclose(arm.point(q, WRIST, (0.135, 0, 0)), (0.282, 0.0, 0.150), atol=1e-3)
        self.assertAlmostEqual(arm.heading_deg(q), 0.0, places=6)

    def test_matches_the_plane_model_in_any_heading(self):
        rng = np.random.default_rng(1)
        for _ in range(50):
            base = rng.uniform(-0.5, 0.5, 3)
            yaw = rng.uniform(-180, 180)
            q = np.concatenate([rng.uniform(-4, 4, 1), rng.uniform(-1.5, 1.5, 3), rng.uniform(-3, 3, 2)])
            arm = Arm('a', base, yaw)
            forward, up = plane_wrist(q[1], q[2], q[3], 0.15)
            heading = math.radians(yaw) + q[0]
            expected = base + np.array([forward * math.cos(heading), forward * math.sin(heading), up])
            np.testing.assert_allclose(arm.point(q, WRIST, (0.15, 0, 0)), expected, atol=1e-9)
            self.assertAlmostEqual(
                math.remainder(arm.heading_deg(q) - math.degrees(heading), 360), 0.0, places=6)

    def test_joint5_turns_about_the_gripper_axis(self):
        arm = Arm('a', (0, 0, 0), 0.0)
        q = np.zeros(6)
        q[4] = math.pi / 2
        on_axis = arm.point(q, WRIST, (0.1, 0, 0))
        np.testing.assert_allclose(on_axis, arm.point(np.zeros(6), WRIST, (0.1, 0, 0)), atol=1e-12)
        off_axis = arm.point(q, WRIST, (0.1, 0, 0.02))
        np.testing.assert_allclose(off_axis - on_axis, (0, -0.02, 0), atol=1e-12)


class BowlTest(unittest.TestCase):

    def test_spheres_cover_the_shell(self):
        center, rim, depth, r = np.array([0.165, 0, 0]), 0.045, 0.030, 0.010
        shapes = bowl_spheres('bowl', center, rim, depth, r)
        centers = np.array([s.a for s in shapes])
        shell = (rim ** 2 + depth ** 2) / (2 * depth)
        top = center + [0, 0, shell - depth]
        rng = np.random.default_rng(0)
        polar = np.arccos(rng.uniform(math.cos(math.asin(rim / shell)), 1.0, 4000))
        azimuth = rng.uniform(0, 2 * math.pi, 4000)
        points = top + shell * np.stack(
            [np.sin(polar) * np.cos(azimuth), np.sin(polar) * np.sin(azimuth), -np.cos(polar)], axis=1)
        nearest = np.linalg.norm(points[:, None] - centers[None], axis=2).min(axis=1)
        self.assertLessEqual(nearest.max(), r)
        self.assertLessEqual(centers[:, 2].max() + r, center[2] + r + 1e-12)
        self.assertGreaterEqual(centers[:, 2].min(), center[2] - depth - 1e-12)


class DistanceTest(unittest.TestCase):

    def test_segment_distance_matches_sampling(self):
        rng = np.random.default_rng(2)
        t = np.linspace(0, 1, 801)
        for case in range(300):
            p1, q1, p2, q2 = rng.uniform(-1, 1, (4, 3))
            if case % 5 == 0:
                q1 = p1.copy()                       # point
            if case % 7 == 0:
                q2 = p2 + (q1 - p1) * 0.7            # parallel
            a = p1 + np.outer(t, q1 - p1)
            b = p2 + np.outer(t, q2 - p2)
            sampled = np.linalg.norm(a[:, None] - b[None], axis=2).min()
            exact = float(segment_distance(p1, q1, p2, q2))
            self.assertLessEqual(exact, sampled + 1e-12)
            self.assertAlmostEqual(exact, sampled, delta=0.004)

    def test_bases_are_not_compared(self):
        a = Arm('a', (0, 0, 0), 0.0)
        b = Arm('b', (0.11, 0, 0), 180.0)        # bases overlap, arms point away
        q = np.array([[0, -1.57, 1.57, 1.57, 0, 0]])
        gap, _, mine, theirs = clearance(a, q, b, q)
        self.assertTrue(np.isfinite(gap))
        self.assertFalse(mine == 'base' and theirs == 'base')

    def test_arms_reaching_into_each_other_overlap(self):
        a = Arm('a', (0, 0, 0), 0.0)
        b = Arm('b', (0.5, 0, 0), 180.0)
        reach = np.zeros((1, 6))
        self.assertLess(clearance(a, reach, b, reach)[0], 0.0)
        folded = np.array([[0, -1.57, 1.57, 1.57, 0, 0]])
        self.assertGreater(clearance(a, folded, b, folded)[0], 0.2)


if __name__ == '__main__':
    unittest.main()
