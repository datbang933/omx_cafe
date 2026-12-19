import unittest

import numpy as np

from omx_collision_guard.arbiter import Arbiter, FOLLOW, HELD, path
from omx_collision_guard.distance import clearance
from omx_collision_guard.layout import Layout
from omx_collision_guard.model import Arm, JOINTS

FOLDED = np.array([0, -1.57, 1.57, 1.57, 0, 0.0])
REACH = np.zeros(6)


def blend(s):
    """Arm a, from folded (0) towards reaching at arm b (1)."""
    return FOLDED + s * (REACH - FOLDED)


def make(rejoin=0.5):
    arms = {'a': Arm('a', (0, 0, 0), 0.0), 'b': Arm('b', (0.5, 0, 0), 180.0)}
    return Arbiter(Layout(arms, clearance=0.02, stop_clearance=0.01, lookahead=0.15), rejoin)


def s_for(gap):
    """blend() value at which arm a comes within gap of arm b reaching."""
    arms = make().arms
    ss = np.linspace(0.25, 0.4, 301)
    gaps = [clearance(arms['a'], blend(s)[None], arms['b'], REACH[None])[0] for s in ss]
    return ss[int(np.argmin(np.abs(np.array(gaps) - gap)))]


TICK = 2 * np.pi / 4096


def states(arbiter, now, a, b):
    arbiter.joint_states('a', JOINTS, list(a), now)
    arbiter.joint_states('b', JOINTS, list(b), now)


def send(arbiter, name, pose, now, seconds=0.0):
    return arbiter.command(name, JOINTS, [(list(pose), seconds)], now)


class PathTest(unittest.TestCase):

    def test_includes_the_equal_speed_corner(self):
        poses = path([np.zeros(6), np.array([1.0, 0.2, 0, 0, 0, 0])])
        self.assertTrue(np.any(np.all(np.isclose(poses, [0.2, 0.2, 0, 0, 0, 0]), axis=1)))
        self.assertTrue(np.any(np.all(np.isclose(poses, [0.5, 0.1, 0, 0, 0, 0]), axis=1)))
        steps = np.abs(np.diff(poses[:21], axis=0)).max()
        self.assertLessEqual(steps, 0.05 + 1e-12)


class CommandTest(unittest.TestCase):

    def setUp(self):
        a, b = self.make_arms()
        self.gap = lambda qa, qb: clearance(a, np.atleast_2d(qa), b, np.atleast_2d(qb))[0]

    @staticmethod
    def make_arms():
        arbiter = make()
        return arbiter.arms['a'], arbiter.arms['b']

    def test_preconditions(self):
        self.assertGreater(self.gap(blend(0.3), REACH), 0.02)
        self.assertLess(self.gap(blend(0.38), REACH), 0.01)
        self.assertLess(self.gap(REACH, REACH), 0.0)

    def test_first_command_near_the_pose_is_followed(self):
        arbiter = make()
        states(arbiter, 0.0, FOLDED, FOLDED)
        verdict = send(arbiter, 'a', FOLDED + 0.1, 0.0)
        self.assertTrue(verdict.forward)
        self.assertEqual(arbiter.followers['a'].mode, FOLLOW)

    def test_first_command_far_from_the_pose_is_held(self):
        arbiter = make()
        states(arbiter, 0.0, FOLDED, FOLDED)
        verdict = send(arbiter, 'a', FOLDED + np.array([0.8, 0, 0, 0, 0, 0]), 0.0)
        self.assertFalse(verdict.forward)
        self.assertIsNone(verdict.hold)
        self.assertIn('joint1 +0.80 rad', verdict.message)

    def test_blocks_and_holds_a_command_into_the_other_arm(self):
        arbiter = make(rejoin=3.0)
        states(arbiter, 0.0, blend(0.2), REACH)
        self.assertEqual(send(arbiter, 'a', blend(0.2), 0.0).message, 'a follows commands')
        verdict = send(arbiter, 'a', blend(0.5), 0.01)
        self.assertFalse(verdict.forward)
        np.testing.assert_allclose(verdict.hold, blend(0.2)[:5])
        self.assertIsNone(verdict.message)        # one message a second per set
        self.assertEqual(arbiter.followers['a'].mode, HELD)
        again = send(arbiter, 'a', blend(0.5), 0.02)
        self.assertFalse(again.forward)
        self.assertIsNone(again.hold)
        self.assertEqual(arbiter.messages(0.5), [])
        [(warning, text)] = arbiter.messages(1.0)
        self.assertTrue(warning)
        self.assertRegex(text, r'^a held: a \w+ would hit b \w+$')
        self.assertEqual(arbiter.messages(2.5), [])

    def test_resumes_only_near_the_held_pose(self):
        arbiter = make(rejoin=0.5)
        states(arbiter, 0.0, blend(0.2), REACH)
        send(arbiter, 'a', blend(0.2), 0.0)
        send(arbiter, 'a', blend(0.5), 0.01)                       # blocked, held
        far_but_clear = blend(0.2) + np.array([-1.0, 0, 0, 0, 0, 0])
        self.assertFalse(send(arbiter, 'a', far_but_clear, 0.02).forward)
        self.assertTrue(send(arbiter, 'a', blend(0.15), 0.03).forward)
        self.assertEqual(arbiter.messages(1.0), [(False, 'a follows commands again')])

    def test_checks_every_point_of_a_trajectory(self):
        arbiter = make(rejoin=3.0)
        states(arbiter, 0.0, blend(0.0), REACH)
        send(arbiter, 'a', blend(0.0), 0.0)
        through = [(list(blend(0.6)), 1.0), (list(blend(0.0)), 2.0)]
        self.assertFalse(arbiter.command('a', JOINTS, through, 0.01).forward)

    def test_checks_against_where_the_other_arm_is_going(self):
        for b_reaches in (False, True):
            arbiter = make(rejoin=3.0)
            states(arbiter, 0.0, blend(0.25), FOLDED)
            if b_reaches:
                self.assertTrue(send(arbiter, 'b', REACH, 0.0, seconds=2.0).forward)
            self.assertEqual(send(arbiter, 'a', blend(0.35), 0.01).forward, not b_reaches)

    def test_arms_too_close_may_only_hold_still_or_move_apart(self):
        arbiter = make(rejoin=3.0)
        states(arbiter, 0.0, blend(0.38), REACH)
        self.assertFalse(send(arbiter, 'a', blend(0.42), 0.0).forward)
        self.assertFalse(send(arbiter, 'a', blend(0.381), 0.0).forward)
        self.assertTrue(send(arbiter, 'a', blend(0.38), 0.0).forward)
        self.assertTrue(send(arbiter, 'b', REACH, 0.0).forward)
        self.assertTrue(send(arbiter, 'a', blend(0.3), 0.01).forward)

    def test_partial_command_keeps_the_other_joints(self):
        arbiter = make(rejoin=3.0)
        states(arbiter, 0.0, blend(0.3), REACH)
        send(arbiter, 'a', blend(0.3), 0.0)
        verdict = arbiter.command('a', ['joint2'], [([blend(0.6)[1]], 0.0)], 0.01)
        self.assertTrue(verdict.forward)             # joint2 alone lifts the arm away
        target = arbiter.followers['a'].pending[-1]
        np.testing.assert_allclose(target[[0, 2, 3, 4, 5]], blend(0.3)[[0, 2, 3, 4, 5]])

    def test_stale_states_block(self):
        arbiter = make()
        states(arbiter, 0.0, FOLDED, FOLDED)
        arbiter.joint_states('a', JOINTS, list(FOLDED), 1.0)
        verdict = send(arbiter, 'a', FOLDED, 1.0)
        self.assertFalse(verdict.forward)
        self.assertIn('no joint states from b', verdict.message)

    def test_ignores_joint_states_that_are_not_numbers(self):
        arbiter = make()
        states(arbiter, 0.0, FOLDED, FOLDED)
        broken = FOLDED.copy()
        broken[1] = np.nan
        arbiter.joint_states('a', JOINTS, list(broken), 0.3)
        np.testing.assert_allclose(arbiter.followers['a'].q, FOLDED)
        self.assertIn('no joint states from a', send(arbiter, 'a', FOLDED, 0.6).message)
        open_gripper = FOLDED.copy()
        open_gripper[5] = np.nan
        states(arbiter, 0.7, open_gripper, FOLDED)
        np.testing.assert_allclose(arbiter.followers['a'].q, FOLDED)
        self.assertIsNone(arbiter.monitor(0.7))
        self.assertTrue(np.isfinite(arbiter.gap))

    def test_rejects_positions_that_are_not_numbers(self):
        arbiter = make()
        states(arbiter, 0.0, FOLDED, FOLDED)
        broken = FOLDED.copy()
        broken[2] = np.inf
        self.assertFalse(send(arbiter, 'a', broken, 0.0).forward)

    def test_rejects_unknown_joints(self):
        arbiter = make()
        states(arbiter, 0.0, FOLDED, FOLDED)
        self.assertFalse(arbiter.command('a', ['elbow'], [([0.0], 0.0)], 0.0).forward)


class NoiseTest(unittest.TestCase):
    """Followers standing near each other, with encoder noise of one step."""

    def test_noise_near_stop_clearance_does_not_stop_still_arms(self):
        rng = np.random.default_rng(0)
        arbiter = make()
        pose = blend(s_for(0.011))
        for k in range(300):
            now = k * 0.01
            states(arbiter, now, pose + rng.integers(-1, 2, 6) * TICK, REACH + rng.integers(-1, 2, 6) * TICK)
            self.assertIsNone(arbiter.monitor(now))

    def test_arms_too_close_may_move_apart_with_noise(self):
        rng = np.random.default_rng(0)
        arbiter = make(rejoin=0.5)
        s = s_for(0.011)
        start = s
        for k in range(200):
            now = k * 0.01
            states(arbiter, now, blend(s) + rng.integers(-1, 2, 6) * TICK, REACH + rng.integers(-1, 2, 6) * TICK)
            self.assertIsNone(arbiter.monitor(now))
            if send(arbiter, 'a', blend(start - 0.0005 * (k + 1)) + rng.integers(-1, 2, 6) * TICK, now).forward:
                s = start - 0.0005 * (k + 1)
        self.assertLess(s, start - 0.09)


class LogTest(unittest.TestCase):

    def test_one_message_a_second_and_the_latest_one_last(self):
        arbiter = make(rejoin=0.5)
        states(arbiter, 0.0, FOLDED, FOLDED)
        said = []
        for k in range(50):
            now = k * 0.01
            states(arbiter, now, FOLDED, FOLDED)
            jump = FOLDED + np.array([0.6 + 0.01 * k, 0, 0, 0, 0, 0])
            verdict = send(arbiter, 'a', jump, now)
            said += [verdict.message] if verdict.message else []
            said += [text for _, text in arbiter.messages(now)]
        self.assertEqual(len(said), 1)
        self.assertIn('joint1 +0.60 rad', said[0])
        [(_, text)] = arbiter.messages(1.0)
        self.assertIn('joint1 +1.09 rad', text)


class MonitorTest(unittest.TestCase):

    def test_stops_motion_that_closes_in(self):
        arbiter = make()
        stops = []
        for k in range(200):
            now = k * 0.01
            s = min(0.45, 0.25 + 0.002 * k)          # a drifts towards b at about 0.1 rad/s per joint
            states(arbiter, now, blend(s), REACH)
            result = arbiter.monitor(now)
            if result:
                stops.append((now, s, result))
                break
        self.assertTrue(stops)
        now, s, stop = stops[0]
        self.assertGreater(clearance(arbiter.arms['a'], blend(s)[None], arbiter.arms['b'], REACH[None])[0], 0.0)
        self.assertEqual(set(stop.holds), {'a', 'b'})
        self.assertTrue(all(f.mode == HELD for f in arbiter.followers.values()))

    def test_fast_motion_held_by_the_command_check_is_not_stopped(self):
        """The monitor trusts where the guard let a follower go, not its speed."""
        for commanded in (True, False):
            arbiter = make(rejoin=3.0)
            measured, target, stops, blocked = 0.1, 0.1, [], 0
            for k in range(150):
                now = k * 0.01
                states(arbiter, now, blend(measured), REACH)
                if commanded:
                    verdict = send(arbiter, 'a', blend(min(0.6, 0.1 + 0.01 * k)), now)
                    if verdict.forward:
                        target = min(0.6, 0.1 + 0.01 * k)
                    else:
                        blocked += 1
                else:
                    target = min(0.6, 0.1 + 0.01 * k)
                stops += [now] if arbiter.monitor(now) else []
                if stops:
                    break
                measured = min(target, measured + 0.01)     # about 1.6 rad/s on joint2 to joint4
            if commanded:
                self.assertGreater(blocked, 0)
                self.assertEqual(stops, [])
                self.assertGreaterEqual(arbiter.gap, 0.019)
            else:
                self.assertTrue(stops)

    def test_slow_drift_is_stopped_before_contact(self):
        """About 0.04 rad/s per joint: too slow for the speed estimate."""
        arbiter = make()
        s, stops = s_for(0.015), []
        for k in range(3000):
            now = k * 0.01
            states(arbiter, now, blend(s), REACH)
            if arbiter.monitor(now):
                stops.append(clearance(arbiter.arms['a'], blend(s)[None], arbiter.arms['b'], REACH[None])[0])
                break
            s += 0.00025
        self.assertTrue(stops)
        self.assertGreater(stops[0], 0.005)
        self.assertLess(stops[0], 0.0075)

    def test_drift_back_after_moving_apart_is_stopped(self):
        """Arms first seen 3 mm apart, moved to 9 mm, then drifting back slowly."""
        arbiter = make()
        s, apart, stops = s_for(0.003), s_for(0.009), []
        for k in range(4000):
            now = k * 0.01
            states(arbiter, now, blend(s), REACH)
            if arbiter.monitor(now):
                stops.append(clearance(arbiter.arms['a'], blend(s)[None], arbiter.arms['b'], REACH[None])[0])
                break
            if k < 200:
                s = max(apart, s - 0.00025)
            elif k >= 300:
                s += 0.00025
        self.assertTrue(stops)
        self.assertGreater(stops[0], 0.004)

    def test_still_arms_close_together_are_not_stopped(self):
        arbiter = make()
        for k in range(50):
            states(arbiter, k * 0.01, blend(0.38), REACH)
            self.assertIsNone(arbiter.monitor(k * 0.01))
        self.assertLess(arbiter.gap, 0.01)

    def test_moving_apart_is_not_stopped(self):
        arbiter = make()
        for k in range(50):
            states(arbiter, k * 0.01, blend(0.38 - 0.002 * k), REACH)
            self.assertIsNone(arbiter.monitor(k * 0.01))


if __name__ == '__main__':
    unittest.main()
