"""R4a: poses taught with the leader and replayed through the gate (scripts/teach_replay.py) on a sagging fake arm."""
import json
import os
import shlex
import subprocess
import sys
import tempfile
import unittest
from unittest import mock

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
SCRIPTS = os.path.dirname(HERE)
sys.path.insert(0, SCRIPTS)
sys.path.insert(0, HERE)

import arm_ik  # noqa: E402
import arm_skill as sk  # noqa: E402
import teach_replay as tr  # noqa: E402
from test_arm_skill import GATE_EXAMPLE, SKILL_EXAMPLE  # noqa: E402
from test_arm_skill_park import sag_link  # noqa: E402

SET = 'arm_d'           # any name: nothing is tied to left
CFG = sk.load_config(SET, SKILL_EXAMPLE)
LIMITS, STEP, _ = sk.load_gate_values(SET, GATE_EXAMPLE)
LIMITS = dict(LIMITS, joint3=(LIMITS['joint3'][0], 1.65))      # configs/dual_arm.yaml of this PC
OPEN, SHUT, CUBE = 0.7, -0.19, 0.3       # leader gripper commands (shut is past the gate limit), measured on the cube
LEADER = (['policy_record_relay'], ['joint_trajectory_command_broadcaster'])
ALONE = (['arm_skill'], ['policy_gate'])


def sag(cmd):
    """Short of the command by an amount that depends on the pose, as under load."""
    return [0.0, 0.03 + 0.02 * np.cos(cmd[1]), 0.03, 0.02, 0.0, 0.0]


def q_at(x, y, z, gripper, pitch=90.0):
    return arm_ik.solve(x, y, z, pitch_deg=pitch, limits=LIMITS).q + [gripper]


COMMANDS = {
    'above_cube': q_at(200, 60, 80, OPEN), 'at_cube': q_at(200, 60, 25, OPEN), 'grasp': q_at(200, 60, 25, SHUT),
    'lift': q_at(170, 60, 165, SHUT, 60), 'above_cup': q_at(170, -80, 165, SHUT, 60),
    'release': q_at(170, -80, 165, OPEN, 60),
}


class Term:
    """The person: answers in order; before each Enter the leader is put on the next pose."""

    def __init__(self, answers=(), before=None):
        self.answers, self.before, self.text = list(answers), before, []

    def say(self, text=''):
        self.text.append(text)

    def wait_line(self, tick):
        if self.before:
            self.before()
        tick()
        return self.answers.pop(0) if self.answers else None

    def __str__(self):
        return '\n'.join(self.text)


def leader_link(command, cube=True):
    link = sag_link(list(command), sag)
    link.pubs = LEADER
    link.state = None
    link.close = lambda: None

    def forbidden(q6):
        raise AssertionError('teach published')
    link.publish = forbidden
    link.gripper_stop = CUBE if cube else None

    def lead(q):
        link.cmd = list(q)
        link.sleep(3.0)
    link.lead = lead
    link.gate_outputs = lambda: (int(link.t * 100), link.t, list(link.cmd))
    lead(command)
    return link


class Base(unittest.TestCase):

    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.d = tmp.name
        self.sets = os.path.join(self.d, 'sets.yaml')
        with open(self.sets, 'w', encoding='utf-8') as f:
            f.write(f'sets:\n  {SET}:\n    follower_port: x\n')
        with open(GATE_EXAMPLE, encoding='utf-8') as f:
            gate = f.read()
        self.gate = os.path.join(self.d, 'dual_arm.yaml')
        with open(self.gate, 'w', encoding='utf-8') as f:
            f.write(gate.replace('joint3: [-1.52, 1.62]', 'joint3: [-1.52, 1.65]'))
        self.taught = os.path.join(self.d, 'taught')

    def run_cmd(self, *args, link=None, term=None):
        term = term or Term()
        code, out = tr.run([*args, '--config', SKILL_EXAMPLE, '--gate-config', self.gate, '--sets-file', self.sets,
                            '--dir', self.taught, '--state-dir', os.path.join(self.d, 'state')],
                           term, lambda *a: link)
        return code, out, str(term)

    def teach(self, commands=COMMANDS):
        for name, command in commands.items():
            link = leader_link(command)
            link.gripper_stop = CUBE if name in tr.HELD else None
            link.lead(command)
            code, _, text = self.run_cmd('teach', name, link=link)
            self.assertEqual(code, 0, text)
        return tr.load_poses(self.taught, SET)

    def alone(self, start=None, cube=True):
        link = sag_link(start or tr.FOLDED, sag)
        link.pubs = ALONE
        link.close = lambda: None
        base = link.sleep

        def sleep(seconds):              # the cube is between the fingers only while they close at the cube or after
            link.gripper_stop = CUBE if cube and link.cmd and link.cmd[5] < CUBE else None
            base(seconds)
        link.sleep = sleep
        return link


class Teach(Base):

    def test_saves_command_and_measured_and_keeps_the_old_one(self):
        poses = self.teach()
        for name, command in COMMANDS.items():
            np.testing.assert_allclose(poses[name]['command'], command, atol=1e-4)
            np.testing.assert_allclose(poses[name]['measured'][:5], np.add(command, sag(command))[:5], atol=2e-3)
        self.assertAlmostEqual(poses['grasp']['measured'][5], CUBE, places=3)
        _, _, text = self.run_cmd('teach', 'grasp', link=leader_link(COMMANDS['grasp']))
        self.assertIn('백업', text)
        self.assertIn('쥔 것으로 보임', text)
        self.assertIn('-0.11', text)                      # the leader's shut command is past the gate limit
        with open(os.path.join(self.taught, f'{SET}.history.jsonl'), encoding='utf-8') as f:
            old = [json.loads(line) for line in f]
        self.assertEqual([(o['name'], o['command']) for o in old], [('grasp', poses['grasp']['command'])])

    def test_all_in_order_with_one_enter_each(self):
        link = leader_link(COMMANDS['above_cube'])
        order = iter(COMMANDS)

        def next_pose():
            name = next(order)
            link.gripper_stop = CUBE if name in tr.HELD else None
            link.lead(COMMANDS[name])
        code, _, text = self.run_cmd('teach', link=link, term=Term([''] * 6, next_pose))
        self.assertEqual(code, 0, text)
        self.assertEqual(list(tr.load_poses(self.taught, SET)), list(tr.POSES))
        code, _, text = self.run_cmd('teach', link=link, term=Term(['q']))
        self.assertEqual(code, 1)

    def test_moving_is_not_saved(self):
        link = leader_link(COMMANDS['above_cube'])
        base = link.sleep

        def sleep(seconds):
            link.cmd[0] += seconds * 0.2
            base(seconds)
        link.sleep = sleep
        code, _, text = self.run_cmd('teach', 'above_cube', link=link)
        self.assertEqual(code, 1)
        self.assertIn('joint1', text)
        self.assertEqual(tr.load_poses(self.taught, SET), {})

    def test_says_when_replay_would_refuse(self):
        for joint, value, word in ((3, 1.95, 'joint4 명령 1.950'), (1, -1.9, '관문 한계')):
            q = list(COMMANDS['above_cube'])
            q[joint] = value
            code, _, text = self.run_cmd('teach', 'above_cube', link=leader_link(q))
            self.assertEqual(code, 1)
            self.assertIn('거부됩니다', text)
            self.assertIn(word, text)

    def test_joint4_warning_while_waiting(self):
        q = list(COMMANDS['above_cube'])
        q[3] = 1.9
        _, _, text = self.run_cmd('teach', link=leader_link(q), term=Term(['q']))
        self.assertIn('상한을 넘었습니다', text)

    def test_needs_the_leader(self):
        link = leader_link(COMMANDS['above_cube'])
        link.gate_outputs = lambda: (0, None, None)
        code, _, text = self.run_cmd('teach', 'grasp', link=link)
        self.assertEqual(code, sk.EXIT_NOT_READY)
        self.assertIn('리더와 함께', text)
        link = leader_link(COMMANDS['above_cube'])
        link.pubs = ALONE
        self.assertEqual(self.run_cmd('teach', 'grasp', link=link)[0], sk.EXIT_NOT_READY)


class Replay(Base):

    def test_commands_bring_back_the_measured_poses(self):
        poses = self.teach()
        link = self.alone()
        code, out, text = self.run_cmd('replay', link=link)
        self.assertEqual(code, 0, text)
        steps = [d['step'] for d in out['done']]
        self.assertEqual(steps[:7], ['above_cube(팔)', *tr.POSES])
        self.assertEqual((steps[7], steps[-1]), ('above_cup(돌아오기)', 'above_cube(돌아오기)'))
        for d in out['done']:
            pose = poses[d['step'].split('(')[0]]
            np.testing.assert_allclose(d['final_q'][:5], pose['measured'][:5], atol=0.02, err_msg=d['step'])
            np.testing.assert_allclose(d['sent_q'][:5], pose['command'][:5], atol=1e-4)
            self.assertFalse(d.get('gripper_empty'))
        sent = np.array(link.published)
        self.assertGreaterEqual(sent[:, 5].min(), LIMITS['gripper_joint_1'][0])       # the gate drops anything lower
        self.assertLessEqual(sent[:, 3].max(), CFG['move']['joint4_max_rad'])
        self.assertLessEqual(np.abs(np.diff(sent[:, :5], axis=0)).max() * 100.0, 0.15 * 1.001)
        # Again from where it stopped: starts from its own last command, no dip to the measured pose.
        n = len(link.published)
        code, _, text = self.run_cmd('replay', link=link)
        self.assertEqual(code, 0, text)
        np.testing.assert_allclose(link.published[n][:5], poses['above_cube']['command'][:5], atol=1e-4)

    def test_without_a_cube_it_runs_and_says_so(self):
        self.teach()
        code, out, text = self.run_cmd('replay', link=self.alone(cube=False))
        self.assertEqual(code, 0, text)
        self.assertTrue(next(d for d in out['done'] if d['step'] == 'grasp')['gripper_empty'])
        self.assertIn('비어', text)

    def test_an_empty_gripper_is_told_from_a_nearly_closed_one(self):
        """Measured on the arm: 0.044 with the cube between the fingers, closed at about -0.106 without."""
        poses = self.teach()
        for name in tr.HELD:
            poses[name]['measured'][5] = 0.044
        sent = tr.replay_command(poses['grasp']['command'], LIMITS)[5]
        legs = {p.cmd: p for p in tr.plan_replay(poses, None, LIMITS, STEP, CFG)}
        for name in tr.HELD:
            for value, empty in ((0.044, False), (0.0, False), (-0.106, True), (sent, True)):
                ok, detail = legs[name].expect([*poses[name]['measured'][:5], value], True)
                self.assertEqual((ok, detail['gripper_empty']), (True, empty), (name, value))
            self.assertFalse(legs[name].expect([*poses[name]['measured'][:5], 0.044 + 0.16], True)[0])

    def test_stops_at_a_failure_in_the_middle(self):
        self.teach()
        link = self.alone()
        base = link.sleep
        elbow, there = COMMANDS['above_cube'][2], COMMANDS['at_cube'][2]
        top = (elbow + there) / 2 + 0.03
        self.assertGreater(abs(there - elbow), 0.15)

        def sleep(seconds):                                             # joint3 blocked half way down to the cube
            base(seconds)
            if len(link.published) > 0 and link.cmd and link.cmd[5] > 0.69:
                link.q[2] = min(link.q[2], top) if there > elbow else max(link.q[2], top)
        link.sleep = sleep
        code, out, text = self.run_cmd('replay', link=link)
        self.assertEqual(code, sk.EXIT_MOVE_FAILED, text)
        self.assertEqual(out['error']['code'], 'not_arrived')
        self.assertEqual([d['step'] for d in out['done']], ['above_cube(팔)', 'above_cube'])
        self.assertEqual(out['failed_step'], 'at_cube')
        self.assertGreater(min(q[5] for q in link.published[-50:]), 0.6)  # never went on to close
        self.assertIn('손으로 받치고', text)

    def test_joint4_and_missing_poses_send_nothing(self):
        poses = self.teach()
        link = self.alone()
        bad = json.loads(json.dumps(poses['lift']))
        bad['command'][3] = 1.86
        tr.save_pose(self.taught, SET, 'lift', bad)
        code, out, _ = self.run_cmd('replay', link=link)
        self.assertEqual((code, out['error']['code']), (sk.EXIT_REFUSED, 'joint4'))
        os.remove(tr.pose_file(self.taught, SET))
        tr.save_pose(self.taught, SET, 'grasp', poses['grasp'])
        code, _, text = self.run_cmd('replay', link=link)
        self.assertEqual(code, sk.EXIT_USAGE)
        self.assertIn('above_cube', text)
        self.assertEqual(link.published, [])

    def test_leader_on_is_refused(self):
        self.teach()
        link = self.alone()
        link.pubs = (['arm_skill', 'policy_record_relay'], ['policy_gate'])
        self.assertEqual(self.run_cmd('replay', link=link)[0], sk.EXIT_NOT_READY)
        self.assertEqual(link.published, [])

    def test_part_of_the_sequence(self):
        self.teach()
        link = self.alone()
        code, out, text = self.run_cmd('replay', '--to', 'at_cube', link=link)
        self.assertEqual(code, 0, text)
        self.assertEqual([d['step'] for d in out['done']], ['above_cube(팔)', 'above_cube', 'at_cube'])
        code, out, text = self.run_cmd('replay', '--from', 'lift', link=link)      # the arm is at at_cube
        self.assertEqual(code, sk.EXIT_REFUSED)
        code, out, text = self.run_cmd('replay', '--from', 'at_cube', '--to', 'lift', link=link)
        self.assertEqual(code, 0, text)
        self.assertEqual([d['step'] for d in out['done']], ['at_cube', 'grasp', 'lift'])

    def test_dry_run_with_and_without_the_arm(self):
        self.teach()
        link = self.alone()
        code, out, text = self.run_cmd('replay', '--dry-run', link=link)
        self.assertEqual((code, link.published), (0, []), text)
        code, out, text = self.run_cmd('replay', '--dry-run', '--offline')
        self.assertEqual(code, 0, text)
        self.assertIn('나오는 길', text)
        self.assertEqual(self.run_cmd('replay', '--offline')[0], sk.EXIT_USAGE)


class Paths(Base):

    def test_lower_than_both_ends_is_refused(self):
        a, b = q_at(130, 0, 40, 0.0), q_at(200, 150, 90, 0.0, 0)
        low = sk.pose_metrics(sk.path_samples(a, b, 0.01))['finger_low_mm']
        self.assertLess(low.min(), min(low[0], low[-1]) - CFG['replay']['path_dip_mm'])
        with self.assertRaises(sk.SkillError) as cm:
            tr.check_leg(a, b, None, CFG)
        self.assertIn('낮아집니다', cm.exception.detail)

    def tilted(self):
        """Taught with the hand turned about its axis, so that one finger swings lower while closing."""
        def q(x, y, z, gripper):
            q = q_at(x, y, z, gripper, 80)
            q[4] += 0.2
            return q
        return {**{n: {'command': c, 'measured': c} for n, c in COMMANDS.items()},
                'at_cube': {'command': q(200, 60, 40, OPEN), 'measured': q(200, 60, 40, OPEN)},
                'grasp': {'command': q(200, 60, 40, SHUT), 'measured': q(200, 60, 40, CUBE)}}

    def test_closing_may_swing_a_finger_lower_on_the_grasp_leg_only(self):
        poses = self.tilted()
        cfg = {**CFG, 'replay': {**CFG['replay'], 'path_dip_mm': 0.1}}
        a, b = (tr.replay_command(poses[n]['command'], LIMITS) for n in ('at_cube', 'grasp'))
        low = sk.pose_metrics(np.array([a, b]))['finger_low_mm']
        closing = tr.closing_low(a, b, cfg)
        swing = low.min() - closing
        self.assertGreater(swing, 0.5)
        with self.assertRaises(sk.SkillError):
            tr.check_leg(a, b, None, cfg)
        tr.check_leg(a, b, None, cfg, closing)
        tr.plan_replay(poses, a, LIMITS, STEP, cfg, first='at_cube', last='grasp')
        # A hand tilted so far that the arc itself is too deep is refused.
        with mock.patch.object(tr, 'MAX_SWING_MM', swing / 2), self.assertRaises(sk.SkillError) as cm:
            tr.plan_replay(poses, a, LIMITS, STEP, cfg, first='at_cube', last='grasp')
        self.assertIn('grasp: 집게를 닫는 동안', cm.exception.detail)

    def test_only_the_grasp_leg_gets_the_allowance(self):
        given = {}
        real = tr.check_leg

        def spy(start, target, cup, cfg, closing_mm=None):
            given.setdefault(closing_mm, []).append(target)
            real(start, target, cup, cfg, closing_mm)
        poses = self.teach()
        with mock.patch.object(tr, 'check_leg', spy), mock.patch.object(tr, 'closing_low', lambda *a: 1.25):
            legs = tr.plan_replay(poses, tr.FOLDED, LIMITS, STEP, CFG)
        self.assertEqual(given.pop(1.25), [next(p.target for p in legs if p.cmd == 'grasp')])
        self.assertEqual(list(given), [None])

    def test_lifting_or_sinking_a_little_while_closing_passes(self):
        # commands of 2026-12-26 14:32: the arm rises 7 mm while the gripper closes
        at_cube = [0.17487, 0.43565, -0.3114, 1.37291, 0.21476, 0.7133]
        grasp = tr.replay_command([0.17027, 0.39577, -0.28685, 1.30542, 0.16107, -0.19942], LIMITS)
        closing = tr.closing_low(at_cube, grasp, CFG)
        low = sk.pose_metrics(sk.path_samples(at_cube, grasp, CFG['move']['path_step_rad']))['finger_low_mm']
        self.assertGreater(min(low[0], low[-1]) - low.min(), CFG['replay']['path_dip_mm'])
        self.assertGreater(low.min(), closing)
        tr.check_leg(at_cube, grasp, None, CFG, closing)
        # A hand that sinks a little: under both ends and the close on the spot, but within path_dip_mm of the ends.
        sunk = list(grasp)
        sunk[:5] = at_cube[:5]
        tr.check_leg(at_cube, sunk, None, CFG, closing)
        sunk[1] += 0.005
        low = sk.pose_metrics(sk.path_samples(at_cube, sunk, CFG['move']['path_step_rad']))['finger_low_mm']
        self.assertLess(low.min(), min(low[0], low[-1], closing))
        self.assertLess(min(low[0], low[-1]) - low.min(), CFG['replay']['path_dip_mm'])
        tr.check_leg(at_cube, sunk, None, CFG, closing)

    def test_dipping_well_below_both_floors_while_closing_is_refused(self):
        """The hand leans at the cube and is upright when closed: the fingers swing down through the middle."""
        poses = self.tilted()
        a, b = q_at(200, 60, 40, OPEN, 35), q_at(200, 60, 40, SHUT, 85)
        poses['at_cube'], poses['grasp'] = ({'command': q, 'measured': q} for q in (a, b))
        a, b = (tr.replay_command(q, LIMITS) for q in (a, b))
        closing = tr.closing_low(a, b, CFG)
        low = sk.pose_metrics(sk.path_samples(a, b, CFG['move']['path_step_rad']))['finger_low_mm']
        self.assertLess(low.min(), min(min(low[0], low[-1]) - CFG['replay']['path_dip_mm'], closing) - 1.0)
        with self.assertRaises(sk.SkillError) as cm:
            tr.plan_replay(poses, a, LIMITS, STEP, CFG, first='at_cube', last='grasp')
        self.assertEqual(cm.exception.code, 'path')
        self.assertIn('grasp: 집게를 닫으며', cm.exception.detail)

    def test_a_low_lift_would_hit_the_cup(self):
        poses = self.teach()
        poses['lift'] = dict(poses['lift'], command=q_at(200, 60, 60, SHUT))
        with self.assertRaises(sk.SkillError) as cm:
            tr.plan_replay(poses, None, LIMITS, STEP, CFG)
        self.assertEqual(cm.exception.code, 'path')
        self.assertIn('컵', cm.exception.detail)

    def test_first_move_through_the_cup_is_refused(self):
        poses = self.teach()
        start = q_at(170, -140, 60, OPEN)                    # beside the cup, low; the cube is on the other side
        with self.assertRaises(sk.SkillError) as cm:
            tr.plan_replay(poses, start, LIMITS, STEP, CFG)
        self.assertIn('above_cube(팔)', cm.exception.detail)
        self.assertIn('컵', cm.exception.detail)


class ShellCommand(unittest.TestCase):

    def shell(self, call, code=0, log=''):
        """Run a function of ./omx with every docker call replaced: (exit code, command in the container, stderr)."""
        with tempfile.TemporaryDirectory() as d:
            with open(os.path.join(os.path.dirname(SCRIPTS), 'omx'), encoding='utf-8') as f:
                text = f.read()
            end = 'main "$@"; exit $?'
            self.assertEqual(text.count(end), 1)
            script = os.path.join(d, 'omx')
            with open(script, 'w', encoding='utf-8') as f:
                f.write(text.replace(end, '') + f'''
RUN={d}
need_robot() {{ :; }}; arms_up() {{ return 0; }}; sync_repo() {{ :; }}
rexec() {{ "$@"; }}
docker() {{ printf '%s' "${{@: -1}}" > {d}/sent; printf '%b' "$LOG" >> {d}/${{NAME}}.log; return "$CODE"; }}
{call}
''')
            name = 'cube_map' if 'cube' in call else 'teach_replay'
            with open(os.path.join(d, name + '.log'), 'w', encoding='utf-8') as f:
                f.write('old: error: from another day\n')
            r = subprocess.run(['bash', script], capture_output=True, text=True, timeout=20, stdin=subprocess.DEVNULL,
                               env={**os.environ, 'CODE': str(code), 'LOG': log, 'NAME': name})
            with open(os.path.join(d, 'sent'), encoding='utf-8') as f:
                return r.returncode, f.read(), r.stderr

    def test_no_empty_argument_is_passed(self):
        for call, words in (('cmd_taught teach', ['teach']), ('cmd_taught replay', ['replay']),
                            ('cmd_taught replay --dry-run --to "a b"', ['replay', '--dry-run', '--to', 'a b']),
                            ('cmd_cube teach', ['teach']), ('cmd_cube fit', ['fit'])):
            code, sent, err = self.shell(call)
            self.assertEqual((code, err), (0, ''), call)
            args = shlex.split(sent.split('.py ')[1].split(' 2>>')[0])
            self.assertEqual(args[:args.index('--dir')], words)

    def test_the_log_is_shown_when_the_screen_says_nothing(self):
        for call in ('cmd_taught teach', 'cmd_cube teach'):
            code, _, err = self.shell(call, 2, './omx teach: error: argument name\\n')
            self.assertEqual(code, 2)
            self.assertIn('error: argument name', err)
            self.assertNotIn('another day', err)
            self.assertIn('KeyError', self.shell(call, 1, 'Traceback (most recent call last):\\nKeyError: 3\\n')[2])
            self.assertIn('137', self.shell(call, 137)[2])
            for quiet in (0, 1, 3, 130):                 # the tool gave its reason itself, or nothing is wrong
                self.assertEqual(self.shell(call, quiet, 'zenoh ERROR rx-0\\n')[2], '', quiet)

    def test_stop_ends_it_and_start_modes_are_checked(self):
        with open(os.path.join(os.path.dirname(SCRIPTS), 'omx'), encoding='utf-8') as f:
            text = f.read()
        self.assertIn("'scripts/(pose|arm_skill|teach_replay)\\.py'", text)
        self.assertIn('teach|replay) cmd_taught "$@"', text)


if __name__ == '__main__':
    unittest.main()
