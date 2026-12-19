"""joint1 check before a follower moves by itself or a leader is connected (SPEC-100 4.1, 4.3)."""
import json
import math
import unittest

import numpy as np

from omx_collision_guard import joint1
from omx_collision_guard.arbiter import Arbiter
from omx_collision_guard.halt import STILL, Watch
from omx_collision_guard.layout import Layout
from omx_collision_guard.model import Arm, JOINTS
from omx_collision_guard.startup_check import Collector

FOLDED = [0, -1.57, 1.57, 1.57, 0, 0.0]


class RangeTest(unittest.TestCase):

    def test_tc_sta_001_01_limits(self):
        """TC-STA-001-01: within +-90 deg passes, values are not folded into one turn."""
        cases = {0: None, 89.9: None, 90: None, -90: None,
                 90.1: joint1.OUT_OF_RANGE, -90.1: joint1.OUT_OF_RANGE,
                 350: joint1.OUT_OF_RANGE, -270: joint1.OUT_OF_RANGE}
        for degrees, expected in cases.items():
            with self.subTest(degrees=degrees):
                self.assertEqual(joint1.check(math.radians(degrees)), expected)

    def test_tc_sta_002_01_values_that_are_not_numbers(self):
        """TC-STA-002-01: NaN and +-inf are not finite, no value or no joint1 is not received."""
        for value in (math.nan, math.inf, -math.inf, 'x'):
            with self.subTest(value=value):
                self.assertEqual(joint1.check(value), joint1.NOT_FINITE)
        self.assertEqual(joint1.check(None), joint1.MISSING)
        self.assertIsNone(joint1.joint1_of(['joint2', 'joint3'], [0.1, 0.2]))
        self.assertEqual(joint1.joint1_of(['joint2', 'joint1'], [0.1, 0.2]), 0.2)

    def test_tc_sta_002_01_only_values_received_after_the_start_count(self):
        """TC-STA-002-01: a value received before the check started, or without joint1, is not received."""
        arms = [('left', 'follower'), ('right', 'follower')]
        collector = Collector(arms, [], started=10.0)
        collector.joint_state(arms[0], ['joint1'], [0.0], 9.9)
        collector.joint_state(arms[1], ['joint2'], [0.0], 10.5)
        self.assertFalse(collector.decided())
        reasons = {(f.set_name, f.role): f.reason for f in collector.failures()}
        self.assertEqual(reasons, {arms[0]: joint1.MISSING, arms[1]: joint1.MISSING})
        collector.joint_state(arms[0], ['joint1'], [math.nan], 10.6)
        collector.joint_state(arms[1], ['joint1'], [0.1], 10.6)
        self.assertTrue(collector.decided())
        self.assertEqual([(f.set_name, f.reason) for f in collector.failures()],
                         [('left', joint1.NOT_FINITE)])

    def test_collector_waits_for_the_guard(self):
        """REQ-STA-007: with the guard, the check passes only once it reports every follower."""
        arm = ('left', 'follower')
        collector = Collector([arm], ['left', 'right'], started=0.0)
        collector.joint_state(arm, ['joint1'], [0.0], 1.0)
        self.assertFalse(collector.decided())
        self.assertEqual([f.reason for f in collector.failures()],
                         [joint1.GUARD_NOT_READY, joint1.GUARD_NOT_READY])
        half = {'gap_m': None, 'followers': {'left': {'has_state': True}, 'right': {'has_state': False}}}
        collector.guard_state(json.dumps(half), 1.5)
        self.assertFalse(collector.decided())
        self.assertEqual([f.set_name for f in collector.failures()], ['right'])
        collector.guard_state(json.dumps({'followers': {
            'left': {'has_state': True}, 'right': {'has_state': True}}}), 2.0)
        self.assertTrue(collector.decided())
        self.assertEqual(collector.failures(), [])

    def test_collector_fails_early_on_a_bad_value(self):
        arm = ('left', 'follower')
        collector = Collector([arm], ['left'], started=0.0)
        collector.joint_state(arm, ['joint1'], [math.radians(100)], 1.0)
        self.assertTrue(collector.decided())

    def test_guard_problems(self):
        self.assertEqual(joint1.guard_problems('gap 162 mm; left follow', ['left']),
                         {'left': 'state message is not the expected JSON'})
        self.assertEqual(joint1.guard_problems('{"followers": {}}', ['left']), {'left': 'not watched'})


class ReportTest(unittest.TestCase):

    def test_tc_sta_004_01_response_by_point(self):
        """TC-STA-004-01: points 1 and 3 turn every arm off, point 2 keeps the follower powered."""
        values = {joint1.OUT_OF_RANGE: math.radians(100), joint1.NOT_FINITE: math.nan,
                  joint1.MISSING: None}
        for point in (joint1.BEFORE_START_POSE, joint1.BEFORE_LEADER, joint1.BEFORE_READY):
            for reason in (joint1.OUT_OF_RANGE, joint1.NOT_FINITE, joint1.MISSING, joint1.GUARD_NOT_READY):
                with self.subTest(point=point, reason=reason):
                    role = 'guard' if reason == joint1.GUARD_NOT_READY else 'leader'
                    failure = joint1.Failure('right', role, reason, values.get(reason))
                    report = joint1.Report(point, [failure])
                    lines = report.lines('right')
                    self.assertEqual(report.exit_code, 1)
                    self.assertEqual(report.power_off_all, point != joint1.BEFORE_LEADER)
                    self.assertIn('[right]', lines[0])
                    self.assertIn(role if role != 'guard' else 'collision guard', lines[0])
                    self.assertIn(joint1.REASONS[reason], lines[0])
                    if reason == joint1.OUT_OF_RANGE:
                        self.assertIn('100.0 deg', lines[0])
                    if point == joint1.BEFORE_LEADER:
                        self.assertIn('Support the follower by hand and run ./omx stop', lines[-1])
                    else:
                        self.assertIn('Every arm is turned off', lines[-1])

    def test_passing_report(self):
        report = joint1.Report(joint1.BEFORE_START_POSE, [])
        self.assertEqual(report.exit_code, 0)
        self.assertEqual(report.lines('all'), ['[all] joint1 check passed before the start pose.'])


def side_by_side():
    arms = {'left': Arm('left', (-0.15, 0, 0), 90.0), 'right': Arm('right', (0.15, 0, 0), 90.0)}
    return Arbiter(Layout(arms, clearance=0.02, stop_clearance=0.01, lookahead=0.15), 0.5)


class GuardTest(unittest.TestCase):
    """REQ-STA-008: the guard passes commands only for followers whose joint1 passes."""

    def test_out_of_range_follower_takes_no_command(self):
        arbiter = side_by_side()
        bad = list(FOLDED)
        bad[0] = math.radians(100)
        arbiter.joint_states('left', JOINTS, bad, 0.0)
        arbiter.joint_states('right', JOINTS, FOLDED, 0.0)
        verdict = arbiter.command('left', JOINTS, [(bad, 0.5)], 0.1)
        self.assertFalse(verdict.forward)
        self.assertIn('left joint1 100.0 deg', verdict.reason)
        self.assertTrue(arbiter.command('right', JOINTS, [(FOLDED, 0.5)], 0.1).forward)
        status = arbiter.status(0.1)['followers']
        self.assertEqual((status['left']['has_state'], status['left']['joint1_ok']), (True, False))
        self.assertEqual((status['right']['has_state'], status['right']['joint1_ok']), (True, True))

    def test_follower_with_a_state_that_is_not_a_number_takes_no_command(self):
        arbiter = side_by_side()
        arbiter.joint_states('left', JOINTS, FOLDED, 0.0)
        arbiter.joint_states('right', JOINTS, FOLDED, 0.0)
        broken = list(FOLDED)
        broken[0] = math.nan
        arbiter.joint_states('left', JOINTS, broken, 0.1)
        verdict = arbiter.command('left', JOINTS, [(FOLDED, 0.5)], 0.2)
        self.assertFalse(verdict.forward)
        self.assertIn('joint1 is not a finite number', verdict.reason)
        self.assertFalse(arbiter.status(0.2)['followers']['left']['has_state'])
        arbiter.joint_states('left', JOINTS, FOLDED, 0.3)
        self.assertTrue(arbiter.command('left', JOINTS, [(FOLDED, 0.5)], 0.3).forward)

    def test_status_before_and_after_states(self):
        arbiter = side_by_side()
        status = arbiter.status(0.0)
        self.assertIsNone(status['gap_m'])
        self.assertEqual(status['followers']['left'],
                         {'mode': 'held', 'has_state': False, 'joint1_ok': None})
        arbiter.joint_states('left', JOINTS, FOLDED, 0.0)
        arbiter.joint_states('right', JOINTS, FOLDED, 0.0)
        arbiter.monitor(0.0)
        status = arbiter.status(0.3)
        self.assertGreater(status['gap_m'], 0.1)
        self.assertTrue(status['followers']['right']['has_state'])
        self.assertFalse(arbiter.status(0.6)['followers']['right']['has_state'])
        json.dumps(status)


class HaltWatchTest(unittest.TestCase):
    """REQ-STA-011: stop confirmed only for followers whose joint states stay still."""

    def test_verdicts(self):
        watch = Watch(['left', 'right', 'gone'])
        watch.joint_state('left', JOINTS, FOLDED)
        watch.start()
        for k in range(5):
            watch.joint_state('left', JOINTS, np.array(FOLDED) + STILL / 10 * k)
            moving = np.array(FOLDED)
            moving[0] = 0.01 * k
            watch.joint_state('right', JOINTS, moving)
        verdicts = watch.verdicts()
        self.assertIsNone(verdicts['left'])
        self.assertIn('moved 0.040 rad', verdicts['right'])
        self.assertEqual(verdicts['gone'], 'no joint states')


if __name__ == '__main__':
    unittest.main()
