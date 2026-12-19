"""scripts/gripper_map.py: leader gripper -> follower gripper linear map."""
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from gripper_map import follower_command, scale_offset  # noqa: E402

# Measured on the left set (2026-12-05): leader raw closed 0.193, open -2.313; upstream reverses it.
MEASURED = {'leader_gripper_map': {'leader': [0.193, -2.313], 'follower': [-0.10, 1.0]}}


class GripperMap(unittest.TestCase):

    def test_ends_land_on_follower_targets(self):
        scale, offset = scale_offset(MEASURED, reversed_=True)
        self.assertAlmostEqual(follower_command(0.193, scale, offset, True), -0.10, places=9)
        self.assertAlmostEqual(follower_command(-2.313, scale, offset, True), 1.0, places=9)
        # halfway on the leader is halfway on the follower
        self.assertAlmostEqual(follower_command((0.193 - 2.313) / 2, scale, offset, True), 0.45, places=9)

    def test_no_map_keeps_upstream(self):
        self.assertIsNone(scale_offset({'leader_port': '/dev/x'}, True))
        self.assertIsNone(scale_offset(None, True))

    def test_not_reversed(self):
        scale, offset = scale_offset({'leader_gripper_map': {'leader': [-0.2, 2.3], 'follower': [0.0, 1.0]}}, False)
        self.assertAlmostEqual(follower_command(-0.2, scale, offset, False), 0.0)
        self.assertAlmostEqual(follower_command(2.3, scale, offset, False), 1.0)

    def test_bad_maps_rejected(self):
        bad = [
            {'leader': [0.193, -2.313], 'follower': [1.0, -0.1]},     # follower closed/open swapped
            {'leader': [-2.313, 0.193], 'follower': [-0.1, 1.0]},     # leader ends swapped -> closing opens
            {'leader': [0.1, 0.05], 'follower': [-0.1, 1.0]},         # leader not measured end to end
            {'leader': [0.193, -2.313], 'follower': [-0.1, 2.5]},     # follower beyond a sane range
            {'leader': [0.193], 'follower': [-0.1, 1.0]},
            {'leader': [0.193, float('nan')], 'follower': [-0.1, 1.0]},
            {'leader': [True, -2.0], 'follower': [-0.1, 1.0]},
            {'follower': [-0.1, 1.0]},
            'not a mapping',
        ]
        for m in bad:
            with self.subTest(m=m), self.assertRaises(ValueError):
                scale_offset({'leader_gripper_map': m}, True)


if __name__ == '__main__':
    unittest.main()
