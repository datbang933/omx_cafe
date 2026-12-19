import math
import os
import sys
import tempfile
import unittest

import yaml

SCRIPTS = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, SCRIPTS)

from config_tool import cyclo_config  # noqa: E402
from dual_arm import (  # noqa: E402
    CAMERAS,
    DUAL_JOINTS,
    EVENTS_TOPIC,
    JOINTS,
    cyclo_dual_config,
    get_pose,
    load_poses,
    order_arm_values,
    pack_dual_arms,
    pack_dual_values,
    parse_poses,
    prefix_joint,
    prefixed_joints,
    rename_arm_joints,
    strip_joint,
    unpack_dual_values,
    validate_dual_sets,
)


class DualConfigTest(unittest.TestCase):

    def test_tc_sys_003_01_dual_set_names_and_order(self):
        """TC-SYS-003-01: reject non-left/right sets with names; order left before right."""
        with self.assertRaises(ValueError) as ctx:
            cyclo_dual_config(['a', 'b'])
        message = str(ctx.exception)
        self.assertIn('a', message)
        self.assertIn('b', message)

        for bad in (['left'], ['left', 'left'], ['left', 'right', 'extra'], 'left'):
            with self.subTest(bad=bad):
                with self.assertRaises(ValueError):
                    validate_dual_sets(bad)

        self.assertEqual(validate_dual_sets(['right', 'left']), ('left', 'right'))
        cfg = cyclo_dual_config(['right', 'left'])
        params = cfg['orchestrator']['ros__parameters']['omx_dual']
        self.assertEqual(list(params['observation']['state']), ['arm_left', 'arm_right'])
        self.assertEqual(list(params['action']), ['arm_left', 'arm_right'])

    def test_tc_dua_002_01_cyclo_dual_config_structure(self):
        """TC-DUA-002-01: verify omx_dual section matches cyclo_config structure and SPEC-300 4.1."""
        single = cyclo_config('left', {})
        dual = cyclo_dual_config(['right', 'left'], ['side', 'top'])

        self.assertEqual(list(dual), list(single))
        self.assertEqual(list(dual['orchestrator']), list(single['orchestrator']))
        self.assertEqual(list(dual['orchestrator']['ros__parameters']), ['omx_dual'])

        single_sec = single['orchestrator']['ros__parameters']['omx_left']
        dual_sec = dual['orchestrator']['ros__parameters']['omx_dual']
        self.assertEqual(list(dual_sec), list(single_sec))
        self.assertEqual(list(dual_sec['observation']), list(single_sec['observation']))

        images = dual_sec['observation']['images']
        self.assertEqual(list(images), list(CAMERAS))
        self.assertEqual(
            images['top'],
            {'topic': '/top/image_raw/compressed', 'msg_type': 'sensor_msgs/msg/CompressedImage'},
        )
        self.assertEqual(
            images['side'],
            {'topic': '/side/image_raw/compressed', 'msg_type': 'sensor_msgs/msg/CompressedImage'},
        )

        state = dual_sec['observation']['state']
        action = dual_sec['action']
        self.assertEqual(list(state), ['arm_left', 'arm_right'])
        self.assertEqual(list(action), ['arm_left', 'arm_right'])

        expected_left = [f'left_{j}' for j in JOINTS]
        expected_right = [f'right_{j}' for j in JOINTS]
        self.assertEqual(state['arm_left']['msg_type'], 'sensor_msgs/msg/JointState')
        self.assertEqual(state['arm_right']['msg_type'], 'sensor_msgs/msg/JointState')
        self.assertEqual(state['arm_left']['joint_names'], expected_left)
        self.assertEqual(state['arm_right']['joint_names'], expected_right)

        self.assertEqual(action['arm_left']['msg_type'], 'trajectory_msgs/msg/JointTrajectory')
        self.assertEqual(action['arm_right']['msg_type'], 'trajectory_msgs/msg/JointTrajectory')
        self.assertEqual(action['arm_left']['joint_names'], expected_left)
        self.assertEqual(action['arm_right']['joint_names'], expected_right)

        state_names = state['arm_left']['joint_names'] + state['arm_right']['joint_names']
        action_names = action['arm_left']['joint_names'] + action['arm_right']['joint_names']
        self.assertEqual(len(set(state_names)), 12)
        self.assertEqual(len(set(action_names)), 12)
        self.assertEqual(state_names, action_names)

        self.assertEqual(dual_sec['recording']['extra_topics'], ['/tf', EVENTS_TOPIC])

        with self.assertRaises(ValueError):
            cyclo_dual_config(['left', 'right'], ['top', 'wrist'])


class JointOrderingTest(unittest.TestCase):

    def test_tc_sys_004_01_joint_order_and_missing_name(self):
        """TC-SYS-004-01: reorder shuffled JointState names/values into 12-DOF canonical order."""
        left_names = ['gripper_joint_1', 'joint3', 'joint1', 'joint5', 'joint2', 'joint4']
        left_vals = [0.6, 0.3, 0.1, 0.5, 0.2, 0.4]
        right_names = ['joint4', 'joint2', 'gripper_joint_1', 'joint1', 'joint5', 'joint3']
        right_vals = [1.4, 1.2, 1.6, 1.1, 1.5, 1.3]

        self.assertEqual(order_arm_values(left_names, left_vals), [0.1, 0.2, 0.3, 0.4, 0.5, 0.6])
        self.assertEqual(
            pack_dual_arms((left_names, left_vals), (right_names, right_vals)),
            [0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 1.1, 1.2, 1.3, 1.4, 1.5, 1.6],
        )

        with self.assertRaises(ValueError):
            order_arm_values(left_names[:-1], left_vals[:-1])
        with self.assertRaises(ValueError):
            pack_dual_arms((left_names[:-1], left_vals[:-1]), (right_names, right_vals))

    def test_tc_dua_003_01_prefixed_joints_shuffle_missing_duplicate(self):
        """TC-DUA-003-01: prefix/strip, shuffle 12-DOF restoration, and reject invalid samples."""
        self.assertEqual(prefix_joint('left', 'joint1'), 'left_joint1')
        self.assertEqual(strip_joint('right_gripper_joint_1', expected_arm='right'), ('right', 'gripper_joint_1'))
        with self.assertRaises(ValueError):
            strip_joint('left_joint1', expected_arm='right')

        expected_left = [0.11, -0.22, 0.33, -0.44, 0.55, 0.06]
        expected_right = [-1.11, 1.22, -1.33, 1.44, -1.55, 0.08]
        expected_12 = expected_left + expected_right

        shuffles = (
            [9, 2, 11, 0, 5, 7, 1, 10, 3, 8, 4, 6],
            [11, 10, 9, 8, 7, 6, 5, 4, 3, 2, 1, 0],
            [6, 0, 7, 1, 8, 2, 9, 3, 10, 4, 11, 5],
        )
        for perm in shuffles:
            with self.subTest(perm=perm):
                names = [DUAL_JOINTS[i] for i in perm]
                vals = [expected_12[i] for i in perm]
                packed = pack_dual_values(names, vals)
                self.assertEqual(packed, expected_12)
                unpacked = unpack_dual_values(packed, prefixed=False)
                self.assertEqual(unpacked['left'], (JOINTS, expected_left))
                self.assertEqual(unpacked['right'], (JOINTS, expected_right))

        renamed_prefixed = rename_arm_joints(
            'left',
            ['gripper_joint_1', 'joint1', 'joint2', 'joint3', 'joint4', 'joint5'],
            [0.06, 0.11, -0.22, 0.33, -0.44, 0.55],
            to_prefixed=True,
        )
        self.assertEqual(renamed_prefixed, (prefixed_joints('left'), expected_left))

        renamed_plain = rename_arm_joints(
            'right',
            list(reversed(prefixed_joints('right'))),
            list(reversed(expected_right)),
            to_prefixed=False,
        )
        self.assertEqual(renamed_plain, (JOINTS, expected_right))

        # Missing joint
        with self.assertRaises(ValueError):
            pack_dual_values(DUAL_JOINTS[:-1], expected_12[:-1])
        # Duplicate joint (12 items total, one duplicated, one missing)
        dup_names = list(DUAL_JOINTS[:-1]) + [DUAL_JOINTS[0]]
        with self.assertRaises(ValueError):
            pack_dual_values(dup_names, expected_12)
        # Non-finite or boolean value
        for bad_val in (math.nan, math.inf, -math.inf, True):
            with self.subTest(bad_val=bad_val):
                bad_vals = list(expected_12)
                bad_vals[3] = bad_val
                with self.assertRaises(ValueError):
                    pack_dual_values(DUAL_JOINTS, bad_vals)
        # Mixed prefixed and unprefixed in one arm
        with self.assertRaises(ValueError):
            order_arm_values(
                ['left_joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'gripper_joint_1'],
                expected_left,
                arm='left',
            )


class PosesYamlTest(unittest.TestCase):

    def test_tc_dua_011_01_load_poses_and_reject_missing(self):
        """TC-DUA-011-01: load start/end/wait poses in degrees and reject missing values."""
        example_poses = {
            'poses': {
                'start': {
                    'left': [0.0, -75.0, 80.0, 65.0, 0.0, 30.0],
                    'right': [0.0, -75.0, 80.0, 65.0, 0.0, 30.0],
                },
                'end': {
                    'left': [-15.0, -60.0, 70.0, 55.0, 0.0, 10.0],
                    'right': [15.0, -60.0, 70.0, 55.0, 0.0, 10.0],
                },
                'wait': {
                    'left': [-30.0, -85.0, 90.0, 70.0, 0.0, 0.0],
                    'right': [30.0, -85.0, 90.0, 70.0, 0.0, 0.0],
                },
            },
        }
        with tempfile.TemporaryDirectory() as tmpdir:
            path = os.path.join(tmpdir, 'poses.yaml')
            with open(path, 'w', encoding='utf-8') as f:
                yaml.safe_dump(example_poses, f, sort_keys=False)

            loaded = load_poses(path)
            self.assertEqual(set(loaded), {'start', 'end', 'wait'})
            self.assertEqual(loaded['start']['left'], example_poses['poses']['start']['left'])
            self.assertEqual(loaded['wait']['right'], example_poses['poses']['wait']['right'])

            rad_start = get_pose(loaded, 'start', radians=True)
            for deg_val, rad_val in zip(example_poses['poses']['start']['left'], rad_start['left']):
                self.assertAlmostEqual(rad_val, math.radians(deg_val), places=12)

            # Missing right arm
            missing_arm = {
                'poses': {
                    'start': {'left': [0, 0, 0, 0, 0, 0]},
                    'end': example_poses['poses']['end'],
                    'wait': example_poses['poses']['wait'],
                },
            }
            with open(path, 'w', encoding='utf-8') as f:
                yaml.safe_dump(missing_arm, f, sort_keys=False)
            with self.assertRaises(ValueError):
                load_poses(path)

            # Missing one joint (5 instead of 6) — must not pad
            short_arm = {
                'poses': {
                    'start': {
                        'left': [0, 0, 0, 0, 0],
                        'right': [0, 0, 0, 0, 0, 0],
                    },
                    'end': example_poses['poses']['end'],
                    'wait': example_poses['poses']['wait'],
                },
            }
            with open(path, 'w', encoding='utf-8') as f:
                yaml.safe_dump(short_arm, f, sort_keys=False)
            with self.assertRaises(ValueError):
                load_poses(path)

        # Missing required pose name ('wait' omitted)
        with self.assertRaises(ValueError):
            parse_poses({
                'poses': {
                    'start': example_poses['poses']['start'],
                    'end': example_poses['poses']['end'],
                },
            })


if __name__ == '__main__':
    unittest.main()
