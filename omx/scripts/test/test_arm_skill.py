"""Low level skills of one arm (scripts/arm_skill.py): safety checks, run through a fake gate, JSON output."""
import copy
import json
import math
import os
import subprocess
import sys
import tempfile
import unittest

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
SCRIPTS = os.path.dirname(HERE)
REPO = os.path.dirname(SCRIPTS)
sys.path.insert(0, SCRIPTS)
sys.path.insert(0, os.path.join(REPO, 'omx_collision_guard'))

import arm_ik  # noqa: E402
import arm_skill as sk  # noqa: E402

SKILL_EXAMPLE = os.path.join(REPO, 'configs', 'skill.example.yaml')
GATE_EXAMPLE = os.path.join(REPO, 'configs', 'dual_arm.example.yaml')
SET = 'arm_a'       # any name: nothing is tied to left
CFG = sk.load_config(SET, SKILL_EXAMPLE)
LIMITS, MAX_STEP, _ = sk.load_gate_values(SET, GATE_EXAMPLE)
REST = [0.0227, -1.8675, 1.6755, 1.4207, 0.0297, 0.087]     # follower resting pose (joint2 at its motor limit)
HOME = CFG['home'] + [0.5]
READY_STATE = json.dumps({'active': False, 'stopping': False, 'blocked': None, 'trial': 0, 'pose_hold_off': False})


def loose_joint4(cfg):
    """cfg without the R4a joint4 limit (move.joint4_max_rad 1.85): for tests of planning that goes through
    home (joint4 1.923) or a high vertical pose, which the PC config refuses until park and home are changed."""
    cfg = copy.deepcopy(cfg)
    cfg['move']['joint4_max_rad'] = 3.0
    return cfg


def solve6(x, y, z, pitch=90.0, gripper=0.5):
    return arm_ik.solve(x, y, z, pitch_deg=pitch, limits=LIMITS, surface_z_mm=0.0,
                        surface_margin_mm=3.0).q + [gripper]


class FakeLink(sk.Link):
    """A virtual clock, a gate that forwards what it gets once ready, and a follower that tracks it."""

    def __init__(self, start, ready_after=0.3, gate_state=READY_STATE, publishers=(['arm_skill'], ['policy_gate']),
                 forward=True, stuck=None, gripper_stop=None, tau=0.05):
        self.t = 0.0
        self.q = list(start)
        self.ready_after = ready_after
        self.state = gate_state           # str, None, or callable(t, link) -> str | None
        self.pubs = publishers
        self.forward = forward            # False: the gate stops forwarding after the first output
        self.stuck = stuck                # (joint index, highest value it reaches)
        self.gripper_stop = gripper_stop  # the gripper cannot close below this (an object)
        self.tau = tau
        self.out = (0, None, None)
        self.cmd = None
        self.published = []

    def now(self):
        return self.t

    def sleep(self, seconds):
        steps = max(1, int(math.ceil(seconds / 0.005)))
        for _ in range(steps):
            self.t += seconds / steps if seconds > 0 else 0.0
            if self.cmd is not None:
                a = min(1.0, (seconds / steps) / self.tau) if seconds > 0 else 0.0
                self.q = [q + (c - q) * a for q, c in zip(self.q, self.cmd)]
                if self.stuck is not None:
                    i, top = self.stuck
                    self.q[i] = min(self.q[i], top)
                if self.gripper_stop is not None:
                    self.q[-1] = max(self.q[-1], self.gripper_stop)
        if seconds <= 0:
            self.t += 1e-4

    def joint_state(self):
        return (self.t, list(self.q))

    def gate_state(self):
        return self.state(self.t, self) if callable(self.state) else self.state

    def gate_outputs(self):
        return self.out

    def publishers(self):
        return self.pubs

    def publish(self, q6):
        self.published.append(list(q6))
        if self.t < self.ready_after:
            return
        if not self.forward and self.out[0] > 0:
            return
        if self.gate_state() is None or sk.gate_problem(self.gate_state()):
            return
        self.cmd = list(q6)
        self.out = (self.out[0] + 1, self.t, list(q6))


class Box(unittest.TestCase):

    def test_target_outside_box_is_refused(self):
        start = HOME
        for xyz, what in (((300.0, 0.0, 50.0), 'x'), ((200.0, 210.0, 50.0), 'y'),
                          ((200.0, 0.0, 5.0), 'z'), ((200.0, 0.0, 230.0), 'z'),
                          ((110.0, 0.0, 50.0), '1번 관절 축')):
            with self.subTest(xyz=xyz), self.assertRaises(sk.SkillError) as cm:
                sk.plan_move_to(start, xyz, LIMITS, MAX_STEP, CFG)
            self.assertEqual(cm.exception.code, 'box')
            self.assertEqual(cm.exception.exit_code, sk.EXIT_REFUSED)
            self.assertIn(what, cm.exception.detail)
        plan = sk.plan_move_to(start, (200.0, 0.0, 50.0), LIMITS, MAX_STEP, CFG)
        np.testing.assert_allclose(arm_ik.fk(plan.target)['tcp_mm'], (200.0, 0.0, 50.0), atol=1e-6)

    def test_box_follows_the_table_height(self):
        cfg = copy.deepcopy(CFG)
        cfg['table']['z_mm'] = 30.0
        with self.assertRaises(sk.SkillError) as cm:
            sk.plan_move_to(HOME, (200.0, 0.0, 35.0), LIMITS, MAX_STEP, cfg)
        self.assertEqual(cm.exception.code, 'box')
        sk.plan_move_to(HOME, (200.0, 0.0, 45.0), LIMITS, MAX_STEP, cfg)

    def test_move_joints_end_is_boxed_too(self):
        with self.assertRaises(sk.SkillError) as cm:
            sk.plan_move_joints(HOME, [1.5, 0.0, 0.0, 0.0, 0.0], LIMITS, MAX_STEP, CFG)
        self.assertEqual(cm.exception.code, 'box')

    def test_fingers_below_the_grip_point_count(self):
        """With the box floor at the table, a grip point 5 mm up is refused: the closed fingers reach ~7.5 mm lower."""
        cfg = copy.deepcopy(CFG)
        cfg['box']['z_mm'] = (0.0, 200.0)
        closed = HOME[:5] + [CFG['gripper']['close']]
        with self.assertRaises(sk.SkillError) as cm:
            sk.plan_move_to(closed, (200.0, 0.0, 5.0), LIMITS, MAX_STEP, cfg)
        self.assertEqual(cm.exception.code, 'surface')
        self.assertIn('손가락', cm.exception.detail)
        plan = sk.plan_move_to(closed, (200.0, 0.0, 11.0), LIMITS, MAX_STEP, cfg)
        self.assertGreaterEqual(plan.path['min_finger_mm'], 3.0)
        self.assertLess(plan.path['min_finger_mm'], 11.0 - 7.0)

    def test_unreachable_and_bad_input(self):
        cfg = copy.deepcopy(CFG)
        cfg['box'].update(x_mm=(-400.0, 400.0), r_mm=(0.0, 400.0), z_mm=(0.0, 400.0))
        with self.assertRaises(sk.SkillError) as cm:
            sk.plan_move_to(HOME, (0.0, 0.0, 380.0), LIMITS, MAX_STEP, cfg)
        self.assertEqual(cm.exception.code, 'unreachable')
        for bad in (('a', 0, 0), (float('nan'), 0, 0), (1, 2)):
            with self.subTest(bad=bad), self.assertRaises(sk.SkillError) as cm:
                sk.plan_move_to(HOME, bad, LIMITS, MAX_STEP, CFG)
            self.assertEqual(cm.exception.code, 'invalid')


class MoveBy(unittest.TestCase):

    def test_largest_step(self):
        start = solve6(200.0, 0.0, 60.0)
        with self.assertRaises(sk.SkillError) as cm:
            sk.plan_move_by(start, (0.0, 0.0, -30.5), LIMITS, MAX_STEP, CFG)
        self.assertEqual(cm.exception.code, 'max_move')
        with self.assertRaises(sk.SkillError):
            sk.plan_move_by(start, (20.0, 20.0, 15.0), LIMITS, MAX_STEP, CFG)   # 31.9 mm
        plan = sk.plan_move_by(start, (0.0, 0.0, -30.0), LIMITS, MAX_STEP, CFG)
        np.testing.assert_allclose(arm_ik.fk(plan.target)['tcp_mm'], (200.0, 0.0, 30.0), atol=1e-6)
        self.assertAlmostEqual(arm_ik.fk(plan.target)['pitch_deg'], 90.0, places=5)
        self.assertEqual(plan.target[4], start[4])            # joint 5 kept
        self.assertEqual(plan.target[5], start[5])            # gripper kept

    def test_limit_comes_from_the_config(self):
        cfg = copy.deepcopy(CFG)
        cfg['move']['max_move_mm'] = 10.0
        start = solve6(200.0, 0.0, 60.0)
        with self.assertRaises(sk.SkillError):
            sk.plan_move_by(start, (0.0, 11.0, 0.0), LIMITS, MAX_STEP, cfg)
        sk.plan_move_by(start, (0.0, 10.0, 0.0), LIMITS, MAX_STEP, cfg)

    def test_move_by_cannot_leave_the_box(self):
        start = solve6(200.0, 0.0, 20.0)
        with self.assertRaises(sk.SkillError) as cm:
            sk.plan_move_by(start, (0.0, 0.0, -15.0), LIMITS, MAX_STEP, CFG)
        self.assertEqual(cm.exception.code, 'box')


def peak_speed(plan):
    pts = np.vstack([plan.start, plan.points])
    return np.abs(np.diff(pts, axis=0)).max(axis=0) * CFG['move']['rate_hz']


class Speed(unittest.TestCase):

    def test_no_joint_faster_than_the_limit(self):
        for start, goal in ((HOME, (240.0, 100.0, 20.0)), (solve6(130.0, -100.0, 40.0), (200.0, 60.0, 120.0))):
            plan = sk.plan_move_to(start, goal, LIMITS, MAX_STEP, CFG)
            v = peak_speed(plan)
            self.assertLessEqual(v[:5].max(), CFG['move']['joint_speed'] * 1.001)
            self.assertGreater(v[:5].max(), CFG['move']['joint_speed'] * 0.95)   # not needlessly slow
            self.assertFalse(plan.speed_limited)

    def test_requested_speed_is_capped(self):
        start = HOME
        fast = sk.plan_move_to(start, (250.0, 100.0, 40.0), LIMITS, MAX_STEP, CFG, speed=5.0)
        normal = sk.plan_move_to(start, (250.0, 100.0, 40.0), LIMITS, MAX_STEP, CFG)
        self.assertTrue(fast.speed_limited)
        self.assertAlmostEqual(fast.duration, normal.duration)
        slow = sk.plan_move_to(start, (250.0, 100.0, 40.0), LIMITS, MAX_STEP, CFG, speed=0.1)
        self.assertFalse(slow.speed_limited)
        self.assertLessEqual(peak_speed(slow)[:5].max(), 0.1 * 1.001)
        self.assertGreater(slow.duration, normal.duration * 2.5)
        with self.assertRaises(sk.SkillError):
            sk.plan_move_to(start, (250.0, 100.0, 40.0), LIMITS, MAX_STEP, CFG, speed=-1.0)

    def test_gripper_speed_and_gate_step(self):
        plan = sk.plan_gripper(HOME, CFG['gripper']['close'], LIMITS, MAX_STEP, CFG, 'close')
        self.assertLessEqual(peak_speed(plan)[5], CFG['move']['gripper_speed'] * 1.001)
        np.testing.assert_allclose(plan.points[:, :5], np.tile(HOME[:5], (len(plan.points), 1)))
        # A gate max_step smaller than speed/rate lowers the speed: the gate would clamp otherwise.
        small = [0.001] * 6
        plan = sk.plan_move_to(HOME, (220.0, 0.0, 100.0), LIMITS, small, CFG)
        steps = np.abs(np.diff(np.vstack([plan.start, plan.points]), axis=0)).max(axis=0)
        self.assertLessEqual(steps.max(), 0.001 * 0.9 + 1e-9)

    def test_short_moves_take_the_shortest_time(self):
        start = solve6(200.0, 0.0, 60.0)
        plan = sk.plan_move_by(start, (0.0, 0.0, 1.0), LIMITS, MAX_STEP, CFG)
        self.assertAlmostEqual(plan.duration, CFG['move']['min_duration_s'])
        self.assertEqual(len(plan.points), round(CFG['move']['min_duration_s'] * CFG['move']['rate_hz']))
        np.testing.assert_allclose(plan.points[-1], plan.target)


class Path(unittest.TestCase):

    def test_collision_in_the_middle_is_refused(self):
        """Both ends pass, a pose on the way puts the fingers into the table."""
        a = solve6(130.0, 0.0, 12.0, pitch=90.0, gripper=0.0)
        b = solve6(200.0, 150.0, 60.0, pitch=0.0, gripper=0.0)
        sk.check_path([a], LIMITS, CFG)
        sk.check_path([b], LIMITS, CFG)
        cfg = copy.deepcopy(CFG)
        cfg['box'].update(r_mm=(100.0, 280.0))
        with self.assertRaises(sk.SkillError) as cm:
            sk.make_plan('move_joints', a, b, LIMITS, MAX_STEP, cfg)
        self.assertEqual(cm.exception.code, 'path')
        self.assertEqual(cm.exception.exit_code, sk.EXIT_REFUSED)
        self.assertIn('손가락', cm.exception.detail)

    def test_endpoint_problem_names_the_reason(self):
        q = solve6(200.0, 0.0, 60.0)
        q[1] = 1.7          # past joint2 high limit
        with self.assertRaises(sk.SkillError) as cm:
            sk.check_path([HOME, q], LIMITS, CFG)
        self.assertEqual(cm.exception.code, 'joint_limit')

    def test_leaving_the_rest_pose(self):
        """The rest pose fails (joint2 at its motor limit, hand on the base capsules), home is allowed."""
        cfg = loose_joint4(CFG)
        plan = sk.plan_move_joints(REST, CFG['home'], LIMITS, MAX_STEP, cfg, cmd='home')
        self.assertIsNotNone(plan.path['start_violation'])
        # Every target sent is inside the gate limits: the trajectory starts at joint2's limit.
        self.assertEqual(plan.start[1], LIMITS['joint2'][0])
        self.assertIn('joint2', plan.info['start_clipped'])
        lows = np.array([LIMITS[j][0] for j in sk.JOINTS])
        highs = np.array([LIMITS[j][1] for j in sk.JOINTS])
        self.assertTrue(((plan.points >= lows) & (plan.points <= highs)).all())
        far = list(REST)
        far[1] = LIMITS['joint2'][0] - 0.2
        with self.assertRaises(sk.SkillError) as cm:
            sk.plan_move_joints(far, CFG['home'], LIMITS, MAX_STEP, CFG, cmd='home')
        self.assertEqual(cm.exception.code, 'joint_limit')
        # But not going back into it, nor passing through a bad pose after a clear one.
        with self.assertRaises(sk.SkillError):
            sk.make_plan('move_joints', HOME, REST, LIMITS, MAX_STEP, CFG, box_check=False)
        v = sk.violations(sk.path_samples(REST, HOME, 0.01), LIMITS, CFG)
        clear = np.flatnonzero((v <= 1e-6).all(axis=1))
        self.assertGreater(len(clear), 0)
        self.assertTrue((v[clear[0]:] <= 1e-6).all())

    def test_worse_than_the_start_is_refused(self):
        samples = [REST, [REST[0], REST[1], REST[2] + 0.4, REST[3], REST[4], REST[5]], HOME]
        with self.assertRaises(sk.SkillError) as cm:
            sk.check_path(samples, LIMITS, CFG)
        self.assertEqual(cm.exception.code, 'path')

    def test_gripper_command_keeps_the_arm_and_skips_the_box(self):
        start = solve6(200.0, 0.0, 60.0)
        plan = sk.plan_gripper(start, sk.gripper_value('grip', CFG, 0.5), LIMITS, MAX_STEP, CFG)
        self.assertAlmostEqual(plan.target[5], (CFG['gripper']['open'] + CFG['gripper']['close']) / 2)
        self.assertEqual(plan.target[:5], start[:5])
        for bad in (-0.1, 1.2, 'x', float('nan')):
            with self.subTest(bad=bad), self.assertRaises(sk.SkillError):
                sk.gripper_value('grip', CFG, bad)


class Run(unittest.TestCase):

    def plan_to(self, start, xyz):
        return sk.plan_move_to(start, xyz, LIMITS, MAX_STEP, CFG)

    def test_arrives_and_the_gate_gets_the_target(self):
        start = HOME
        plan = self.plan_to(start, (220.0, 60.0, 40.0))
        link = FakeLink(start)
        self.assertEqual(sk.preflight(link, CFG), start)
        result = sk.run_plan(link, plan, CFG)
        self.assertTrue(result['arrived'])
        self.assertEqual(result['gate_last_output'], [round(v, 4) for v in plan.target])
        self.assertLess(result['gate_final_diff_rad'], 1e-9)
        self.assertGreaterEqual(result['gate_out'], len(plan.points))
        self.assertGreaterEqual(result['primed_s'], 0.3)          # nothing passed before the gate was ready
        np.testing.assert_allclose(result['final_tcp_mm'], (220.0, 60.0, 40.0), atol=2.0)
        # Until the gate forwards, only the start pose is offered.
        primed = round(0.3 * CFG['move']['rate_hz'])
        self.assertTrue(all(p == start for p in link.published[:primed]))

    def test_no_arrival_fails(self):
        start = HOME
        plan = self.plan_to(start, (250.0, 0.0, 30.0))
        link = FakeLink(start, stuck=(1, start[1] + 0.05))        # joint2 blocked on the way
        with self.assertRaises(sk.SkillError) as cm:
            sk.run_plan(link, plan, CFG)
        self.assertEqual(cm.exception.code, 'not_arrived')
        self.assertEqual(cm.exception.exit_code, sk.EXIT_MOVE_FAILED)
        self.assertIn('joint2', cm.exception.detail)
        t_end = plan.duration + CFG['arrive']['timeout_s']
        self.assertLess(cm.exception.extra['elapsed_s'], t_end + 0.5)
        self.assertIn('final_q', cm.exception.extra)

    def test_closing_on_an_object_counts_as_arrived(self):
        start = HOME[:5] + [CFG['gripper']['open']]
        plan = sk.plan_gripper(start, CFG['gripper']['close'], LIMITS, MAX_STEP, CFG, 'close')
        result = sk.run_plan(FakeLink(start, gripper_stop=0.3), plan, CFG)
        self.assertTrue(result['gripper_blocked'])
        # Opening that stops short is a failure.
        start = HOME[:5] + [CFG['gripper']['close']]
        plan = sk.plan_gripper(start, CFG['gripper']['open'], LIMITS, MAX_STEP, CFG, 'open')
        link = FakeLink(start)
        link.stuck = (5, 0.3)
        with self.assertRaises(sk.SkillError) as cm:
            sk.run_plan(link, plan, CFG)
        self.assertEqual(cm.exception.code, 'not_arrived')

    def test_gate_closed_or_off_before_sending(self):
        blocked = json.dumps({'active': False, 'stopping': False, 'blocked': '정지 미확인', 'trial': 3,
                              'pose_hold_off': False})
        for state, code in ((blocked, 'gate_closed'), (None, 'gate_off'),
                            (json.dumps({'active': True, 'stopping': True, 'blocked': None}), 'gate_closed'),
                            (json.dumps({'pose_hold_off': True}), 'gate_closed'), ('not json', 'gate_closed')):
            link = FakeLink(HOME, gate_state=state)
            with self.subTest(state=state), self.assertRaises(sk.SkillError) as cm:
                sk.preflight(link, CFG)
            self.assertEqual(cm.exception.code, code)
            self.assertEqual(cm.exception.exit_code, sk.EXIT_NOT_READY)
            self.assertEqual(link.published, [])

    def test_leader_or_other_sender_is_refused(self):
        for pubs in ((['arm_skill', 'policy_record_relay'], ['policy_gate']),
                     (['arm_skill'], ['policy_gate', 'joint_trajectory_command_broadcaster']),
                     (['arm_skill'], ['policy_gate', 'omx_pose'])):
            link = FakeLink(HOME, publishers=pubs)
            with self.subTest(pubs=pubs), self.assertRaises(sk.SkillError) as cm:
                sk.preflight(link, CFG)
            self.assertEqual(cm.exception.code, 'other_source')
            self.assertEqual(link.published, [])

    def test_no_joint_state(self):
        link = FakeLink(HOME)
        link.joint_state = lambda: None
        with self.assertRaises(sk.SkillError) as cm:
            sk.preflight(link, CFG)
        self.assertEqual(cm.exception.code, 'no_state')
        self.assertGreaterEqual(link.t, CFG['gate']['wait_s'])

    def test_gate_never_forwards(self):
        plan = self.plan_to(HOME, (220.0, 0.0, 60.0))
        link = FakeLink(HOME, ready_after=1e9)
        with self.assertRaises(sk.SkillError) as cm:
            sk.run_plan(link, plan, CFG)
        self.assertEqual(cm.exception.code, 'gate_closed')
        self.assertEqual(cm.exception.exit_code, sk.EXIT_NOT_READY)
        self.assertEqual(cm.exception.extra['gate_out'], 0)
        self.assertTrue(all(p == HOME for p in link.published))   # only the start pose was offered

    def test_gate_stops_while_moving(self):
        plan = self.plan_to(HOME, (250.0, 100.0, 30.0))
        stopping = json.dumps({'active': True, 'stopping': True, 'blocked': None})
        link = FakeLink(HOME, gate_state=lambda t, lk: stopping if t > 1.0 else READY_STATE)
        with self.assertRaises(sk.SkillError) as cm:
            sk.run_plan(link, plan, CFG)
        self.assertEqual(cm.exception.code, 'gate_closed')
        self.assertEqual(cm.exception.exit_code, sk.EXIT_MOVE_FAILED)
        self.assertLess(link.t, 1.1)

    def test_gate_stops_forwarding(self):
        plan = self.plan_to(HOME, (250.0, 100.0, 30.0))
        link = FakeLink(HOME, forward=False)
        with self.assertRaises(sk.SkillError) as cm:
            sk.run_plan(link, plan, CFG)
        self.assertEqual(cm.exception.code, 'gate_rejected')
        self.assertLess(link.t, 0.3 + CFG['gate']['output_gap_s'] + 0.1)


class StartPose(unittest.TestCase):

    def test_last_command_when_the_arm_did_not_move(self):
        command = HOME[:5] + [-0.1]
        after = [v + 0.003 for v in HOME[:5]] + [0.3]            # gripper stopped on a cube
        start, src = sk.choose_start(after, {'command': command, 'measured': after}, 0.025)
        # The arm joints start from the command; the gripper is decided by keep_gripper (R2c).
        self.assertEqual((start, src), (command[:5] + [0.3], 'last_command'))
        self.assertEqual(sk.keep_gripper(start, after, {'command': command, 'measured': after}, 0.08),
                         (command, 'last_command'))
        moved = list(after)
        moved[0] += 0.1                                           # the arm was moved since
        self.assertEqual(sk.choose_start(moved, {'command': command, 'measured': after}, 0.025),
                         (moved, 'measured'))
        self.assertEqual(sk.choose_start(after, None, 0.025), (after, 'measured'))
        self.assertEqual(sk.choose_start(after, {'command': [1, 2]}, 0.025), (after, 'measured'))

    def test_saved_file(self):
        with tempfile.TemporaryDirectory() as d:
            sk.write_saved(d, SET, HOME, HOME)
            self.assertEqual(sk.read_saved(d, SET)['command'], HOME)
            self.assertIsNone(sk.read_saved(d, 'other'))


class Config(unittest.TestCase):

    def test_example_values(self):
        self.assertEqual(CFG['move']['max_move_mm'], 30.0)
        self.assertEqual(CFG['box']['r_mm'], (120.0, 270.0))
        problem = sk.box_problem(arm_ik.fk(CFG['home'])['tcp_mm'], CFG)
        self.assertIsNone(problem)
        sk.check_path([HOME], LIMITS, CFG)

    def test_missing_or_bad_values_are_refused(self):
        import yaml
        with open(SKILL_EXAMPLE, encoding='utf-8') as f:
            base = yaml.safe_load(f)
        cases = []
        d = copy.deepcopy(base); del d['move']['joint_speed']; cases.append(d)
        d = copy.deepcopy(base); d['box']['x_mm'] = [200, 100]; cases.append(d)
        d = copy.deepcopy(base); d['move']['joint_speed'] = 0; cases.append(d)
        d = copy.deepcopy(base); d['home_deg'] = [0, 0]; cases.append(d)
        d = copy.deepcopy(base); d['extra'] = 1; cases.append(d)
        with tempfile.TemporaryDirectory() as tmp:
            for i, data in enumerate(cases):
                path = os.path.join(tmp, f'{i}.yaml')
                with open(path, 'w', encoding='utf-8') as f:
                    yaml.safe_dump(data, f)
                with self.subTest(i=i), self.assertRaises(sk.SkillError) as cm:
                    sk.load_config(SET, path)
                self.assertEqual(cm.exception.code, 'config')
            data = copy.deepcopy(base)
            data['sets'] = {SET: {'table': {'z_mm': 20.0}}}
            path = os.path.join(tmp, 'per_set.yaml')
            with open(path, 'w', encoding='utf-8') as f:
                yaml.safe_dump(data, f)
            self.assertEqual(sk.load_config(SET, path)['table'], {'z_mm': 20.0, 'clearance_mm': 3.0})
            self.assertEqual(sk.load_config('other', path)['table']['z_mm'], 0.0)


class CommandLine(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.TemporaryDirectory()
        cls.sets = os.path.join(cls.tmp.name, 'sets.yaml')
        with open(cls.sets, 'w', encoding='utf-8') as f:
            f.write(f'sets:\n  {SET}:\n    follower_port: x\ncameras:\n  top: {{}}\n  wrist: {{}}\n')

    @classmethod
    def tearDownClass(cls):
        cls.tmp.cleanup()

    def run_tool(self, *args):
        cmd = [sys.executable, os.path.join(SCRIPTS, 'arm_skill.py'), *args, '--sets-file', self.sets,
               '--config', SKILL_EXAMPLE, '--gate-config', GATE_EXAMPLE]
        result = subprocess.run(cmd, capture_output=True, text=True, timeout=60)
        lines = result.stdout.strip().splitlines()
        self.assertEqual(len(lines), 1, result.stdout + result.stderr)
        return result.returncode, json.loads(lines[0])

    def test_dry_run_json(self):
        start = [f'{v}' for v in HOME]
        code, out = self.run_tool('move_to', '220', '30', '50', '--dry-run', '--from', *start)
        self.assertEqual(code, 0)
        for key in ('ok', 'cmd', 'set', 'dry_run', 'start_q', 'target_q', 'target_tcp_mm', 'duration_s',
                    'points', 'speed_limited', 'path', 'trajectory', 'exit'):
            self.assertIn(key, out)
        self.assertEqual((out['ok'], out['cmd'], out['set'], out['dry_run'], out['exit']),
                         (True, 'move_to', SET, True, 0))
        self.assertEqual(out['target_tcp_mm'], [220.0, 30.0, 50.0])
        self.assertEqual(out['trajectory'][-1][1], out['target_q'])

    def test_refusal_json_and_exit_codes(self):
        start = [f'{v}' for v in HOME]
        code, out = self.run_tool('move_to', '400', '0', '50', '--dry-run', '--from', *start)
        self.assertEqual((code, out['ok'], out['error']['code'], out['exit']), (1, False, 'box', 1))
        self.assertTrue(out['error']['reason'] and out['error']['detail'])
        code, out = self.run_tool('move_by', '0', '0', '-31', '--dry-run', '--from', *start)
        self.assertEqual((code, out['error']['code']), (1, 'max_move'))
        code, out = self.run_tool('move_to', '1', '2', '--dry-run', '--from', *start)
        self.assertEqual((code, out['error']['code']), (2, 'invalid'))
        code, out = self.run_tool('fly', '--dry-run')
        self.assertEqual((code, out['error']['code']), (2, 'invalid'))
        code, out = self.run_tool('home', '--set', 'nope', '--dry-run', '--from', *start)
        self.assertEqual((code, out['error']['code']), (2, 'invalid'))
        code, out = self.run_tool('home', '--from', *start)                    # --from only with --dry-run
        self.assertEqual((code, out['error']['code']), (2, 'invalid'))

    def test_every_motion_command_plans(self):
        start = [f'{v}' for v in HOME]
        for args in (('move_to', '200', '0', '40'), ('move_by', '0', '10', '-10'),
                     ('move_joints', '0.2', '0', '0', '1.5', '0'), ('open',), ('close',), ('grip', '0.3'),
                     ):
            code, out = self.run_tool(*args, '--dry-run', '--from', *start)
            with self.subTest(args=args):
                self.assertEqual(code, 0, out)
                self.assertEqual(out['cmd'], args[0])
        code, out = self.run_tool('home', '--dry-run', '--from', *start)      # joint4 1.923 (R4a)
        self.assertEqual((code, out['error']['code']), (1, 'joint4'))


class Joint4Limit(unittest.TestCase):
    """R4a: no command puts joint4 past move.joint4_max_rad (first real park, 2026-12-26)."""

    def test_moves_are_refused_with_the_reason(self):
        top = CFG['move']['joint4_max_rad']
        self.assertEqual(top, 1.85)
        start = solve6(200.0, 0.0, 60.0)
        for plan in (lambda: sk.plan_move_to(start, (200.0, 0.0, 150.0), LIMITS, MAX_STEP, CFG),
                     lambda: sk.plan_move_joints(start, [0.0, 0.0, -0.2, top + 0.01, 0.0], LIMITS, MAX_STEP, CFG)):
            with self.assertRaises(sk.SkillError) as cm:
                plan()
            self.assertEqual((cm.exception.code, cm.exception.exit_code), ('joint4', sk.EXIT_REFUSED))
            self.assertIn('1.85', cm.exception.detail)
            self.assertIn('전류', str(cm.exception))
        high = HOME                                              # already past it: may come down, may use the gripper
        self.assertGreater(high[3], top)
        sk.plan_move_to(high, (200.0, 0.0, 60.0), LIMITS, MAX_STEP, CFG)
        sk.plan_gripper(high, CFG['gripper']['close'], LIMITS, MAX_STEP, CFG, 'close')

    def test_park_refusal_says_how_to_switch_off(self):
        import types
        start = solve6(230.0, 60.0, 35.0)                        # where the first real park stuck
        args = types.SimpleNamespace(values=[], speed=None)
        with self.assertRaises(sk.SkillError) as cm:
            sk.plan_park_args(args, start, LIMITS, MAX_STEP, CFG)
        self.assertEqual(cm.exception.code, 'joint4')
        self.assertIn('고치는 중', cm.exception.detail)
        self.assertIn('손으로 받치고', cm.exception.detail)


if __name__ == '__main__':
    unittest.main()
