"""R2b: park before stop, the stop warning, the table height, sag correction (scripts/arm_skill.py, ./omx stop)."""
import copy
import itertools
import json
import os
import stat
import subprocess
import sys
import tempfile
import unittest

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
SCRIPTS = os.path.dirname(HERE)
REPO = os.path.dirname(SCRIPTS)
sys.path.insert(0, SCRIPTS)
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(REPO, 'omx_collision_guard'))

import arm_ik  # noqa: E402
import arm_skill as sk  # noqa: E402
from test_arm_skill import FakeLink, GATE_EXAMPLE, SKILL_EXAMPLE, loose_joint4  # noqa: E402

SET = 'arm_b'
CFG = sk.load_config(SET, SKILL_EXAMPLE)
LOOSE = loose_joint4(CFG)         # R4a: tests whose lift or carry height needs joint4 past 1.85
LIMITS, MAX_STEP, _ = sk.load_gate_values(SET, GATE_EXAMPLE)
LIMITS = dict(LIMITS, joint3=(LIMITS['joint3'][0], 1.65))     # configs/dual_arm.yaml after R3
REST = [0.0245, -1.8009, 1.7288, 1.5907, -0.0291, 0.6918]     # the follower with its power off (R3)


def solve6(x, y, z, gripper=0.8, cfg=CFG):
    return arm_ik.solve(x, y, z, limits=LIMITS, surface_z_mm=cfg['table']['z_mm'],
                        surface_margin_mm=cfg['table']['clearance_mm']).q + [gripper]


class Park(unittest.TestCase):

    def test_steps_close_lift_fold(self):
        for xyz in ((200.0, 0.0, 100.0), (230.0, -60.0, 100.0), (180.0, 0.0, 15.0), (130.0, -80.0, 13.0)):
            start = solve6(*xyz)
            steps = sk.plan_park(start, LIMITS, MAX_STEP, LOOSE)
            with self.subTest(xyz=xyz):
                self.assertEqual([p.cmd for p in steps], ['park_close', 'park_lift', 'park_fold'])
                self.assertEqual(steps[0].target[:5], start[:5])                    # close first, arm kept
                self.assertEqual(steps[0].target[5], CFG['gripper']['close'])
                lift_tcp = arm_ik.fk(steps[1].target)['tcp_mm']
                self.assertAlmostEqual(lift_tcp[2], CFG['table']['z_mm'] + CFG['park']['lift_mm'], places=6)
                np.testing.assert_allclose(lift_tcp[:2], arm_ik.fk(start)['tcp_mm'][:2], atol=1e-6)
                fold = steps[2]
                np.testing.assert_allclose(fold.target, CFG['park']['q_rad'] + [CFG['gripper']['close']])
                for a, b in zip(steps, steps[1:]):
                    self.assertEqual(a.target, b.start)                            # chained
                # The fold: table and plate kept, overlap only at the end and only growing.
                self.assertGreaterEqual(fold.path['min_finger_mm'], CFG['park']['floor_mm'])
                v = sk.violations(sk.path_samples(fold.start, fold.target, 0.01), LIMITS, CFG)
                self.assertTrue((v[:, :3] <= 1e-6).all())
                k = fold.path['overlap_from_sample']
                self.assertIsNotNone(k)
                self.assertTrue((v[:k, 3] <= 1e-6).all())
                self.assertLessEqual(v[-1, 3], CFG['park']['max_self_overlap_mm'])

    def test_park_end_is_exempt_from_the_box_only(self):
        park_tcp = arm_ik.fk(CFG['park']['q_rad'])['tcp_mm']
        self.assertIsNotNone(sk.box_problem(park_tcp, CFG))                     # outside the box, still planned
        sk.plan_park(solve6(200.0, 0.0, 100.0), LIMITS, MAX_STEP, CFG)
        # The ordinary check refuses the same fold (self overlap at the end).
        with self.assertRaises(sk.SkillError):
            sk.make_plan('move_joints', solve6(200.0, 0.0, 107.0, -0.1),
                         CFG['park']['q_rad'] + [-0.1], LIMITS, MAX_STEP, CFG, box_check=False)

    def test_fold_refusals(self):
        start = solve6(200.0, 0.0, 100.0)
        cases = []
        cfg = copy.deepcopy(LOOSE); cfg['park']['max_self_overlap_mm'] = 30.0; cases.append((cfg, '겹침'))
        cfg = copy.deepcopy(LOOSE); cfg['park']['floor_mm'] = 20.0; cases.append((cfg, 'floor_mm'))
        cfg = copy.deepcopy(LOOSE); cfg['park']['q_rad'] = [0.0, -1.78, 1.62, 2.4, 0.0]; cases.append((cfg, ''))
        cfg = copy.deepcopy(LOOSE); cfg['park']['q_rad'] = [0.0, -1.85, 1.62, 1.59, 0.0]; cases.append((cfg, '관절 한계'))
        for cfg, word in cases:
            with self.subTest(park=cfg['park']), self.assertRaises(sk.SkillError) as cm:
                sk.plan_park(start, LIMITS, MAX_STEP, cfg)
            self.assertEqual(cm.exception.code, 'park')
            self.assertEqual(cm.exception.exit_code, sk.EXIT_REFUSED)
            self.assertIn(word, cm.exception.detail)
        # A table that rises under the fold.
        cfg = copy.deepcopy(LOOSE); cfg['table']['z_mm'] = 15.0
        cfg['box']['z_mm'] = (0.0, 200.0)
        with self.assertRaises(sk.SkillError) as cm:
            sk.plan_park(solve6(200.0, 0.0, 100.0, cfg=cfg), LIMITS, MAX_STEP, cfg)
        self.assertIn('작업대', cm.exception.detail)

    def test_overlap_that_comes_and_goes_is_refused(self):
        a = solve6(200.0, 0.0, 107.0, -0.1)
        park = CFG['park']['q_rad'] + [-0.1]
        samples = np.vstack([sk.path_samples(a, park, 0.01), sk.path_samples(park, a, 0.01)[1:], [park]])
        with self.assertRaises(sk.SkillError) as cm:
            sk.check_fold(samples, LIMITS, CFG)
        self.assertIn('겹침', cm.exception.detail)

    def test_without_closing_and_at_park(self):
        cfg = copy.deepcopy(CFG); cfg['park']['close_gripper'] = False
        steps = sk.plan_park(solve6(200.0, 0.0, 100.0), LIMITS, MAX_STEP, cfg)
        self.assertEqual([p.cmd for p in steps], ['park_lift', 'park_fold'])
        self.assertEqual(steps[-1].target[5], 0.8)                                # gripper kept
        self.assertEqual(sk.plan_park(REST, LIMITS, MAX_STEP, CFG), [])         # the rest pose counts as parked
        self.assertEqual(sk.plan_park(CFG['park']['q_rad'] + [-0.1], LIMITS, MAX_STEP, CFG), [])

    def test_from_home_and_from_far_out(self):
        steps = sk.plan_park(CFG['home'] + [0.8], LIMITS, MAX_STEP, LOOSE)
        self.assertEqual([p.cmd for p in steps], ['park_close', 'park_fold'])     # already high: no lift
        far = solve6(260.0, 0.0, 12.0)                                            # straight up is out of reach
        steps = sk.plan_park(far, LIMITS, MAX_STEP, LOOSE)
        self.assertIn('home', steps[1].info['lift'])
        np.testing.assert_allclose(steps[1].target[:5], CFG['home'])

    def test_runs_through_the_gate(self):
        start = solve6(200.0, 0.0, 100.0)
        link = FakeLink(start)
        for p in sk.plan_park(start, LIMITS, MAX_STEP, CFG):
            result = sk.run_plan(link, p, CFG)
            self.assertTrue(result['arrived'])
        self.assertTrue(sk.park_status(link.q, CFG)['at_park'])

    def test_park_status(self):
        self.assertTrue(sk.park_status(CFG['park']['q_rad'] + [0.0], CFG)['at_park'])
        self.assertTrue(sk.park_status(REST, CFG)['at_park'])
        status = sk.park_status(solve6(180.0, 0.0, 15.0), CFG)
        self.assertFalse(status['at_park'])
        self.assertIn('허용 0.15', status['park_worst'])
        q = CFG['park']['q_rad'] + [0.0]
        q[0] = 1.0                                     # joint 1 and 5 do not drop: not compared
        q[4] = -2.0
        self.assertTrue(sk.park_status(q, CFG)['at_park'])

    def test_dry_run_command(self):
        with tempfile.TemporaryDirectory() as tmp:
            sets = os.path.join(tmp, 'sets.yaml')
            with open(sets, 'w', encoding='utf-8') as f:
                f.write(f'sets:\n  {SET}:\n    follower_port: x\ncameras:\n  top: {{}}\n')
            start = [f'{v}' for v in solve6(200.0, 0.0, 100.0, cfg=CFG)]
            out = subprocess.run([sys.executable, os.path.join(SCRIPTS, 'arm_skill.py'), 'park', '--dry-run',
                                  '--from', *start, '--sets-file', sets, '--config', SKILL_EXAMPLE,
                                  '--gate-config', GATE_EXAMPLE], capture_output=True, text=True, timeout=60)
        d = json.loads(out.stdout)
        self.assertEqual(out.returncode, 0, d)
        self.assertEqual([s['step'] for s in d['steps']], ['park_close', 'park_lift', 'park_fold'])
        self.assertEqual(d['park_q'][:5], [round(v, 4) for v in CFG['park']['q_rad']])


class TableHeight(unittest.TestCase):

    def test_pc_config_has_the_carpet_at_zero(self):
        """The 13 mm plate is part of link0 (follower_01_base.stl, z 0 to 57.5): its underside is z 0."""
        path = os.path.join(REPO, 'configs', 'skill.yaml')
        if not os.path.isfile(path):
            self.skipTest('configs/skill.yaml 없음 (PC 설정)')
        cfg = sk.load_config('left', path)
        self.assertEqual(cfg['table']['z_mm'], 0.0)
        example = sk.load_config('left', SKILL_EXAMPLE)
        for key in ('box', 'move', 'arrive', 'gripper', 'gate', 'look', 'park', 'correct', 'home'):
            self.assertEqual(cfg[key], example[key], key)

    def test_box_and_finger_floor_follow_the_table(self):
        for table_z in (0.0, -20.0, 15.0):
            with self.subTest(table_z=table_z):
                cfg = copy.deepcopy(CFG)
                cfg['table']['z_mm'] = table_z
                self.assertIsNone(sk.box_problem((200.0, 0.0, table_z + 10.0), cfg))
                self.assertIn(f'작업대 면 {table_z:.0f}', sk.box_problem((200.0, 0.0, table_z + 9.0), cfg))
                self.assertIsNotNone(sk.box_problem((200.0, 0.0, table_z + 201.0), cfg))
                # Without the box floor, the closed fingers may not go below the table + clearance.
                cfg['box']['z_mm'] = (0.0, 200.0)
                closed = CFG['home'] + [CFG['gripper']['close']]
                with self.assertRaises(sk.SkillError) as cm:
                    sk.plan_move_to(closed, (200.0, 0.0, table_z + 10.0), LIMITS, MAX_STEP, cfg)
                self.assertEqual(cm.exception.code, 'surface')
                self.assertIn('손가락', cm.exception.detail)
                plan = sk.plan_move_to(closed, (200.0, 0.0, table_z + 11.0), LIMITS, MAX_STEP, cfg)
                self.assertGreaterEqual(plan.path['min_finger_mm'], table_z + 3.0)
                self.assertLess(plan.path['min_finger_mm'], table_z + 4.0)


class FingerLength(unittest.TestCase):
    """R3e: the table checks see the end of the silicone tip, 70 mm from the gripper axis (measured)."""

    def test_straight_down(self):
        q = arm_ik.solve(200.0, 0.0, 100.0, limits=LIMITS).q
        axis_z = float(arm_ik.model.frames(arm_ik._BASE_T, q + [0.0])[0, 6][2, 3]) * 1000.0
        self.assertAlmostEqual(axis_z - 100.0, 62.4, delta=0.05)                 # the grip point is unchanged
        low = float(sk.pose_metrics([q + [0.0]])['finger_low_mm'][0])
        self.assertAlmostEqual(axis_z - low, 70.0, delta=0.05)
        report = sk.height_report(q + [0.0], CFG)
        self.assertEqual((report['finger_low_mm'], report['finger_above_table_mm']), (round(low, 1), round(low, 1)))

    def test_covers_the_tip_corners_in_any_pose(self):
        """Tip end 70 mm out, 9.2 mm to the outside and 7.1 mm up and down (meshes), at any gripper opening."""
        for pitch, roll, g in itertools.product((0, 45, 60, 75, 90), (0.0, 0.8, 1.57), (-0.15, -0.1, 0.0, 0.3, 0.8, 1.1)):
            with self.subTest(pitch=pitch, roll=roll, g=g):
                q = [0.0, 0.0, 0.0, np.radians(pitch), roll, g]
                t = arm_ik.model.frames(arm_ik._BASE_T, q)[0]
                tip = min((t[k] @ [0.070, side * y, z, 1.0])[2] * 1000.0 for k, side in ((6, 1), (7, -1))
                          for y in (-0.0092, 0.0) for z in (-0.0071, 0.0071))
                self.assertLessEqual(float(sk.pose_metrics([q])['finger_low_mm'][0]), tip + 1e-6)

    def test_the_overlap_model_is_unchanged(self):
        self.assertAlmostEqual(float(sk.pose_metrics([CFG['park']['q_rad'] + [-0.1]])['self_gap_mm'][0]), -48.6, delta=0.05)

    def test_start_heights_of_the_agent(self):
        """grasp 12 to 15 and carrying over the 135 mm cup pass with the carpet at z 0 (model heights only)."""
        import yaml
        with open(os.path.join(REPO, 'configs', 'agent.example.yaml'), encoding='utf-8') as f:
            agent = yaml.safe_load(f)
        h, o = agent['heights'], agent['objects']
        for gripper in (CFG['gripper']['close'], 0.3):                              # empty, holding the cube
            start = CFG['home'] + [gripper]
            for xy in ((200.0, 0.0), (230.0, 60.0), (150.0, -110.0)):
                for z in (*h['grasp_above_table_mm'], 25.0, h['lift_above_table_mm']):
                    with self.subTest(gripper=gripper, xy=xy, z=z):
                        plan = sk.plan_move_to(start, (*xy, z), LIMITS, MAX_STEP, LOOSE)
                        self.assertGreaterEqual(plan.path['min_finger_mm'], 3.0)
            rim = o['cup_height_mm']
            release = rim + h['rim_clearance_mm'] + h['grasp_above_table_mm'][0]
            for r in o['cup_distance_mm']:
                for z in (release, release + h['release_span_mm'], rim + h['travel_above_rim_mm']):
                    with self.subTest(gripper=gripper, r=r, z=z):
                        sk.plan_move_to(start, (r, 0.0, z), LIMITS, MAX_STEP, LOOSE)


def sag_link(start, sag):
    """FakeLink whose follower stops short: steady state = command + sag(command)."""
    link = FakeLink(start)
    base_sleep = link.sleep

    def sleep(seconds):
        cmd = link.cmd
        if cmd is not None:
            link.cmd = [c + s for c, s in zip(cmd, sag(cmd))]
        base_sleep(seconds)
        if cmd is not None:
            link.cmd = cmd
    link.sleep = sleep
    return link


def const_sag(j2=0.03, j3=0.03):
    return lambda cmd: [0.0, j2, j3, 0.0, 0.0, 0.0]


class Correction(unittest.TestCase):

    def go(self, goal, sag, cfg=CFG, start=None):
        start = start or (CFG['home'] + [0.5])
        plan = sk.plan_move_to(start, goal, LIMITS, MAX_STEP, cfg)
        link = sag_link(start, sag)
        last, result, info = sk.run_corrected(link, plan, goal, plan.info['pitch_deg'], plan.target[4],
                                              LIMITS, MAX_STEP, cfg)
        return plan, last, result, info, link

    def test_one_round(self):
        plan, last, result, info, link = self.go([200.0, 0.0, 87.0], const_sag())
        self.assertGreater(info['error_before_mm'], 5.0)
        self.assertEqual(info['rounds'], 1)
        self.assertEqual(info['status'], 'ok')
        self.assertLessEqual(info['error_after_mm'], 3.0)
        err, _ = sk.tcp_error(link.q, [200.0, 0.0, 87.0])
        self.assertAlmostEqual(err, info['error_after_mm'], delta=0.1)
        self.assertIsNot(last, plan)
        self.assertEqual(last.cmd, 'correct')
        # The goal sent was shifted by the first error, the opposite way.
        before = np.array(info['error_before_xyz_mm'])
        np.testing.assert_allclose(info['command_goal_mm'], np.array([200.0, 0.0, 87.0]) - before, atol=0.11)
        self.assertTrue(result['settled'])

    def test_two_rounds(self):
        cfg = copy.deepcopy(CFG); cfg['correct']['threshold_mm'] = 0.3
        _, _, _, info, _ = self.go([200.0, 0.0, 87.0], const_sag(0.04, 0.04), cfg)
        self.assertEqual(info['rounds'], 2)
        self.assertEqual(len(info['history']), 2)
        self.assertLess(info['history'][1]['error_mm'], info['history'][0]['error_mm'])
        cfg['correct']['threshold_mm'] = 0.001
        _, _, _, info, _ = self.go([200.0, 0.0, 87.0], const_sag(0.04, 0.04), cfg)
        self.assertEqual((info['rounds'], info['status']), (2, 'max_rounds'))     # no third round

    def test_shift_over_the_cap_is_not_sent(self):
        cfg = copy.deepcopy(CFG); cfg['correct']['max_step_mm'] = 5.0
        plan, last, result, info, link = self.go([200.0, 0.0, 87.0], const_sag(), cfg)
        self.assertEqual((info['rounds'], info['status']), (0, 'too_large'))
        self.assertIs(last, plan)
        self.assertEqual(link.cmd, plan.target)                                    # nothing after the first move
        self.assertGreater(info['error_after_mm'], 5.0)

    def test_shifted_goal_outside_the_box_is_refused(self):
        top = CFG['table']['z_mm'] + CFG['box']['z_mm'][1]                     # the box ceiling
        plan, last, result, info, link = self.go([150.0, 0.0, top], const_sag(), LOOSE)
        self.assertEqual((info['rounds'], info['status']), (0, 'refused'))
        self.assertEqual(info['refused']['code'], 'box')
        self.assertGreater(info['refused']['command_goal_mm'][2], top)
        self.assertEqual(link.cmd, plan.target)

    def test_off(self):
        cfg = copy.deepcopy(CFG); cfg['correct']['enabled'] = False
        plan, last, result, info, link = self.go([200.0, 0.0, 87.0], const_sag(), cfg)
        self.assertEqual((info['rounds'], info['status']), (0, 'off'))
        self.assertNotIn('settled', result)
        self.assertIs(last, plan)

    def test_no_sag_no_round(self):
        _, _, result, info, _ = self.go([200.0, 0.0, 87.0], const_sag(0.0, 0.0))
        self.assertEqual((info['rounds'], info['status']), (0, 'ok'))
        self.assertLess(info['error_after_mm'], 1.0)

    def test_tcp_error_is_reported_on_arrival(self):
        start = CFG['home'] + [0.5]
        plan = sk.plan_move_to(start, (200.0, 0.0, 87.0), LIMITS, MAX_STEP, CFG)
        result = sk.run_plan(sag_link(start, const_sag()), plan, CFG)
        self.assertTrue(result['arrived'])                                       # judged in rad as before
        self.assertGreater(result['tcp_error_mm'], 5.0)
        self.assertEqual(len(result['tcp_error_xyz_mm']), 3)
        self.assertLess(result['tcp_error_xyz_mm'][2], 0.0)                     # low

    def test_move_by_steps_from_the_goal(self):
        goal = [200.0, 0.0, 87.0]
        _, last, _, info, _ = self.go(goal, const_sag())
        plan = sk.plan_move_by(last.target, (0.0, 0.0, -10.0), LIMITS, MAX_STEP, CFG, from_goal=goal)
        self.assertEqual(plan.info['goal_mm'], [200.0, 0.0, 77.0])
        plain = sk.plan_move_by(last.target, (0.0, 0.0, -10.0), LIMITS, MAX_STEP, CFG)
        self.assertNotEqual(plain.info['goal_mm'], [200.0, 0.0, 77.0])          # would carry the shift along

    def test_config(self):
        import yaml
        with open(SKILL_EXAMPLE, encoding='utf-8') as f:
            base = yaml.safe_load(f)
        bad = []
        d = copy.deepcopy(base); d['correct']['enabled'] = 'yes'; bad.append(d)
        d = copy.deepcopy(base); d['correct']['max_rounds'] = 1.5; bad.append(d)
        d = copy.deepcopy(base); del d['park']['lift_mm']; bad.append(d)
        d = copy.deepcopy(base); d['park']['q_rad'] = [0, 0]; bad.append(d)
        d = copy.deepcopy(base); del d['correct']; bad.append(d)
        with tempfile.TemporaryDirectory() as tmp:
            for i, data in enumerate(bad):
                path = os.path.join(tmp, f'{i}.yaml')
                with open(path, 'w', encoding='utf-8') as f:
                    yaml.safe_dump(data, f)
                with self.subTest(i=i), self.assertRaises(sk.SkillError) as cm:
                    sk.load_config(SET, path)
                self.assertEqual(cm.exception.code, 'config')
        self.assertEqual(CFG['correct'], {'enabled': True, 'threshold_mm': 3.0, 'max_rounds': 2,
                                          'max_step_mm': 20.0, 'settle_s': 1.0})


FAKE_DOCKER = r'''#!/bin/bash
# docker for ./omx stop tests: the robot runs, start.env and the skill state come from the environment.
echo "$*" >> "$FAKE_LOG"
case "$1" in
  info) exit 0 ;;
  inspect) echo true ;;
  exec)
    shift
    [ "$1" = -i ] || [ "$1" = -it ] && shift
    shift   # container
    case "$*" in
      "ps -eo comm --no-headers") echo ros2_control_node ;;
      "cat /tmp/omx/start.env") printf '%b' "$FAKE_ENV" ;;
      *arm_skill.py\ state*) printf '%s\n' "$FAKE_STATE" ;;
    esac ;;
esac
exit 0
'''


class StopWarning(unittest.TestCase):
    """./omx stop asks before it powers the follower off; without the leader it checks park first."""

    def stop(self, env, state):
        with tempfile.TemporaryDirectory() as tmp:
            docker = os.path.join(tmp, 'docker')
            with open(docker, 'w') as f:
                f.write(FAKE_DOCKER)
            os.chmod(docker, stat.S_IRWXU)
            log = os.path.join(tmp, 'log')
            run_env = dict(os.environ, PATH=f'{tmp}:{os.environ["PATH"]}', FAKE_LOG=log, FAKE_ENV=env,
                           FAKE_STATE=json.dumps(state), OMX_MOCK='0')
            out = subprocess.run(['bash', os.path.join(REPO, 'omx'), 'stop'], input='', capture_output=True,
                                 text=True, env=run_env, timeout=60)
            with open(log) as f:
                calls = f.read()
        return out, calls

    def state(self, q):
        report = sk.state_report(q, CFG, None, [])
        return {'ok': True, 'cmd': 'state', **report}

    def test_not_at_park_warns(self):
        out, calls = self.stop('MOCK=0\nLEADER=0\nGUARD=0\nSETS=arm_b\n', self.state(solve6(180.0, 0.0, 15.0)))
        self.assertIn('arm_skill.py state --set arm_b', calls)
        self.assertIn('경고: 팔로워 arm_b 가 park 자세가 아닙니다', out.stderr)
        self.assertIn('./omx skill park --set arm_b', out.stderr)
        self.assertIn('확인 입력을 받지 못해 그만둡니다', out.stderr)            # asked, not refused outright
        self.assertNotIn('pkill', calls)                                         # nothing stopped without the answer
        self.assertNotIn('kill -INT', calls)

    def test_at_park_says_so(self):
        out, calls = self.stop('MOCK=0\nLEADER=0\nGUARD=0\nSETS=arm_b\n', self.state(CFG['park']['q_rad'] + [-0.1]))
        self.assertIn('팔로워 arm_b: park 자세입니다', out.stdout)
        self.assertNotIn('경고', out.stderr)

    def test_unreadable_state_warns(self):
        out, _ = self.stop('MOCK=0\nLEADER=0\nGUARD=0\nSETS=arm_b\n', {'ok': False, 'error': {'detail': '상태 없음'}})
        self.assertIn('park 자세가 아닙니다(상태 없음)', out.stderr)

    def test_leader_mode_unchanged(self):
        out, calls = self.stop('MOCK=0\nLEADER=1\nGUARD=0\nSETS=arm_b\n', self.state(solve6(180.0, 0.0, 15.0)))
        self.assertNotIn('arm_skill.py', calls)
        self.assertIn('팔로워 그리퍼를 테이블에 내려놓으세요', out.stdout)
        self.assertNotIn('park', out.stdout + out.stderr)

    def test_two_sets_each_checked(self):
        out, calls = self.stop('MOCK=0\nLEADER=0\nGUARD=1\nSETS=left,right\n', self.state(solve6(180.0, 0.0, 15.0)))
        self.assertIn('state --set left', calls)
        self.assertIn('state --set right', calls)


if __name__ == '__main__':
    unittest.main()
