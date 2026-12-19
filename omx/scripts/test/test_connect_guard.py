"""Leader connect check: only fresh, finite pairs of states count (SPEC-100 REQ-STA-005)."""
import math
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from connect_guard import MATCHES, Matcher, compare  # noqa: E402

JOINTS = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5']


def pose(**values):
    q = dict.fromkeys(JOINTS, 0.0)
    q.update(values)
    return list(q), list(q.values())


class CompareTest(unittest.TestCase):

    def test_tc_sta_005_01_pairs(self):
        """TC-STA-005-01: NaN and inf never match and do not raise; 0.5 rad is the limit."""
        cases = [((math.nan, 0.0), False), ((0.0, math.nan), False), ((math.inf, 0.0), False),
                 ((0.4, 0.0), True), ((0.6, 0.0), False),
                 ((2 * math.pi, 2 * math.pi + 0.1), True)]
        for (leader, follower), matches in cases:
            with self.subTest(leader=leader, follower=follower):
                problems = compare(['joint1'], {'joint1': leader}, {'joint1': follower}, 0.5)
                self.assertEqual(problems == {}, matches)
        self.assertEqual(compare(['joint1'], {'joint1': math.nan}, {'joint1': 0.0}, 0.5),
                         {'joint1': 'not a finite number'})
        self.assertEqual(compare(['joint1'], {}, {'joint1': 0.0}, 0.5), {'joint1': 'no value'})
        self.assertIn('about a full turn', compare(['joint1'], {'joint1': 2 * math.pi}, {'joint1': 0.0}, 0.5)['joint1'])


class MatcherTest(unittest.TestCase):

    def feed(self, matcher, leader=None, follower=None):
        if leader is not None:
            matcher.state('leader', *leader)
        if follower is not None:
            matcher.state('follower', *follower)
        return matcher.tick()

    def test_three_fresh_pairs_in_a_row(self):
        matcher = Matcher(JOINTS, 0.5)
        results = [self.feed(matcher, pose(), pose()) for _ in range(MATCHES)]
        self.assertEqual(results, [False] * (MATCHES - 1) + [True])

    def test_tc_sta_005_02_the_same_pair_does_not_count_again(self):
        """TC-STA-005-02: a pair that is not new does not count, and a gap in the states resets the count."""
        matcher = Matcher(JOINTS, 0.5)
        self.assertFalse(self.feed(matcher, pose(), pose()))
        for _ in range(5):
            self.assertFalse(self.feed(matcher))
            self.assertEqual(matcher.matches, 0)
        self.assertFalse(self.feed(matcher, pose(), pose()))
        self.assertFalse(self.feed(matcher, pose(), pose()))
        self.assertEqual(matcher.matches, 2)
        self.assertFalse(self.feed(matcher, leader=pose()))
        self.assertEqual(matcher.matches, 0)
        self.assertIn('follower', matcher.problems['state'])

    def test_value_that_is_not_a_number_resets(self):
        matcher = Matcher(JOINTS, 0.5)
        self.feed(matcher, pose(), pose())
        self.feed(matcher, pose(), pose())
        self.assertFalse(self.feed(matcher, pose(joint3=math.nan), pose()))
        self.assertEqual(matcher.matches, 0)
        self.assertEqual(matcher.problems, {'joint3': 'not a finite number'})

    def test_missing_joint_resets(self):
        matcher = Matcher(JOINTS, 0.5)
        names, values = pose()
        self.feed(matcher, pose(), pose())
        self.assertFalse(self.feed(matcher, (names[:4], values[:4]), pose()))
        self.assertEqual(matcher.problems, {'joint5': 'no value'})


if __name__ == '__main__':
    unittest.main()
