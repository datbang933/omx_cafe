"""R4b: cube in the top picture -> taught arm poses (scripts/cube_map.py), on a real picture and a sagging fake arm."""
import itertools
import json
import math
import os
import re
import sys
import threading
import unittest

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
sys.path.insert(0, HERE)

import arm_ik  # noqa: E402
import cube_map as cm  # noqa: E402
import teach_replay as tr  # noqa: E402
from test_arm_skill import SKILL_EXAMPLE  # noqa: E402
from test_teach_replay import CFG, COMMANDS, CUBE, LIMITS, OPEN, SET, SHUT, Base, Term, leader_link, q_at  # noqa: E402

PHOTO = cv2.imread(os.path.join(HERE, 'data', 'top_three_cubes.jpg'))      # 2026-12-26: three cubes, a glass cup
CUBES = [(147, 313), (209, 320), (268, 319)]
SPOTS = [(x, y) for x in (175, 210, 245) for y in (25, 65, 105)]              # mm, base frame
CLEAR = arm_ik.solve(150, 40, 170, pitch_deg=60, limits=LIMITS).q + [OPEN]


def bare():
    out = PHOTO.copy()
    for u, v in CUBES:
        out[v - 24:v + 24, u - 24:u + 24] = PHOTO[v + 26:v + 74, u - 24:u + 24]
    return out


BARE = bare()


def with_cubes(*places, angle=0.0):
    """The bare picture with the middle cube of the real one pasted at (u, v)."""
    out = BARE.astype(float)
    patch = PHOTO[320 - 24:320 + 24, 209 - 24:209 + 24].astype(float)
    weight = cv2.GaussianBlur(cv2.rectangle(np.zeros((48, 48), np.float32), (6, 6), (40, 40), 1.0, -1), (5, 5), 0)
    for u, v in places:
        m = cv2.getRotationMatrix2D((23.08, 23.7), -angle, 1.0)         # the cube's centre in the patch
        m[:, 2] += (u - 23.08, v - 23.7)
        w = cv2.warpAffine(weight, m, (640, 480))[..., None]
        out = out * (1 - w) + cv2.warpAffine(patch, m, (640, 480)) * w
    return out.astype(np.uint8)


CUP = (304, 180)                                          # the cup of the real picture
IN_CUP = [CUP, (286, 194), (322, 166), (284, 166), (322, 194), (304, 204)]     # where one cube after the other comes to lie


def dropped(link):
    """How often the gripper was opened over the cup so far."""
    open_ = np.array([q[5] > CUBE + 0.05 and q[0] > 0.9 for q in link.published] or [False])     # joint 1: over the cup
    return int((open_[1:] & ~open_[:-1]).sum())


def cup_moved(image, right, down):
    """The picture with the cup (and what is close around it) moved."""
    (u, v), r = CUP, 66
    out = image.copy()
    out[v - r:v + r, u - r:u + r] = image[v + 105 - r:v + 105 + r, u - r:u + r]
    if right is not None:
        out[v + down - r:v + down + r, u + right - r:u + right + r] = image[v - r:v + r, u - r:u + r]
    return out


def pixel(x, y):
    """A camera about 0.8 m up, turned and tilted a little: base frame mm -> picture."""
    a = math.radians(2.0)
    fx, fy = math.cos(a) * y + math.sin(a) * x, math.cos(a) * x - math.sin(a) * y
    w = 1.0 + 6e-5 * fx - 8e-5 * fy
    return 95 + 1.03 * fx / w, 60 + 1.03 * fy / w


def give_camera(link, picture):
    """picture() -> image, sent as jpg at every look."""
    class Frames:
        def get(self, camera):
            return (link.now(), 'jpeg', cv2.imencode('.jpg', picture())[1].tobytes()) if camera == 'top' else None
    link.lock, link.frames = threading.Lock(), Frames()
    return link


def sag(cmd):
    """More with the arm stretched out: up to 0.07 rad, as measured on the arm (R3)."""
    reach = math.sin(cmd[1]) + math.sin(cmd[1] + cmd[2])
    return [0.0, 0.03 + 0.015 * reach, 0.03 + 0.01 * reach, 0.01, 0.0, 0.0]


def tip(command):
    return np.array(arm_ik.fk(np.add(command, sag([*command, 0])[:len(command)])[:5])['tcp_mm'])


def reach(x, y, z, pitch, roll):
    """The command that brings the sagging hand to (x, y, z): what a person does with the leader."""
    goal = np.array([x, y, z], float)
    aim = goal.copy()
    for _ in range(8):
        q = arm_ik.solve(*aim, pitch_deg=pitch, roll=roll, limits=LIMITS, self_check=False).q
        aim += goal - tip(q)
    return q


def taught_spots(rng, places=SPOTS, noise=1.0):
    """The nine spots with a hand that is off by about 1.5 mm, 4 degrees, and a picture off by 0.5 px."""
    spots = []
    for x, y in places:
        spot = {}
        dx, dy = rng.normal(0, 1.5 * noise, 2)
        pitch, turn = 82 - 0.15 * (math.hypot(x, y) - 200) + rng.normal(0, 4 * noise), rng.normal(0, 0.05 * noise)
        for name, z, grip in (('above_cube', 75, OPEN), ('at_cube', 22, OPEN), ('grasp', 22, SHUT)):
            e = rng.normal(0, 0.7 * noise, 3)
            q = reach(x + dx + e[0], y + dy + e[1], z + 1.5 * e[2], min(pitch, 89), math.atan2(y, x) + turn)
            spot[name] = {'command': [*q, grip],
                          'measured': [*np.add(q, sag([*q, 0])[:5]), CUBE if name == 'grasp' else grip]}
        u, v = np.add(pixel(x, y), rng.normal(0, 0.5 * noise, 2))
        spot['cube'] = {'u': float(u), 'v': float(v), 'angle': 4.0, 'side': 28.0, 'score': 1.0}
        spots.append(spot)
    return spots


def new_places(rng, n=10):
    return [(x, y) for x, y in zip(rng.uniform(178, 242, n), rng.uniform(28, 102, n))]


class Find(unittest.TestCase):

    def test_the_real_picture(self):
        found = sorted((c['u'], c['v']) for c in cm.find_cubes(PHOTO))
        self.assertEqual(len(found), 3, found)               # the cup and the strawberry are not among them
        for got, true in zip(found, CUBES):
            self.assertLess(math.dist(got, true), 2.5)
        with self.assertRaisesRegex(cm.CubeError, '3개'):
            cm.one_cube(PHOTO)

    def test_one_none_two(self):
        self.assertEqual(cm.find_cubes(BARE), [])
        with self.assertRaisesRegex(cm.CubeError, '찾지 못'):
            cm.one_cube(BARE)
        with self.assertRaisesRegex(cm.CubeError, '2개'):
            cm.one_cube(with_cubes((150, 250), (230, 330)))
        for place in ((150.4, 250.2), (208, 319.7), (120, 340.6), (400, 330), (180, 200)):
            for light in (0.55, 1.0):
                cube = cm.one_cube((with_cubes(place) * light).astype(np.uint8))
                self.assertLess(math.dist((cube['u'], cube['v']), place), 1.5, (place, light))

    def test_angle(self):
        for angle in (-35, -15, 0, 10, 25, 40):
            cube = cm.one_cube(with_cubes((200, 300), angle=angle))
            self.assertLess(abs(cm.turn(cube['angle'], 4.3 + angle)), 5.0, angle)

    def test_half_hidden_is_not_a_cube(self):
        image = with_cubes((200, 300))
        image[270:330, 205:260] = 20
        self.assertEqual(cm.find_cubes(image), [])

    def test_camera_shift(self):
        a, b = with_cubes((150, 250)), with_cubes((230, 330))
        self.assertLess(cm.camera_shift(a, b)[0], 0.5)
        moved = cv2.warpAffine(b, np.float32([[1, 0, 5], [0, 1, -3]]), (640, 480))
        self.assertAlmostEqual(cm.camera_shift(a, moved)[0], math.hypot(5, 3), delta=1.0)
        self.assertIsNone(cm.camera_shift(a, np.zeros_like(a))[0])


class Fits(unittest.TestCase):

    def errors(self, seed, kind=None):
        """mm of the sagged hand from the cube at ten new places: (sideways, height), and the kind used."""
        rng = np.random.default_rng(seed)
        spots = taught_spots(rng)
        kind = kind or cm.choose_fit(spots)[0]
        fit = cm.Fit(spots, kind)
        out = []
        for x, y in new_places(rng):
            poses = fit.poses(np.add(pixel(x, y), rng.normal(0, 0.5, 2)))
            for name in ('at_cube', 'grasp'):
                d = tip(poses[name]['command']) - (x, y, 22)
                out.append((math.hypot(d[0], d[1]), abs(d[2])))
        return np.array(out), kind

    def test_exact_teaching_gives_small_errors(self):
        rng = np.random.default_rng(0)
        fit = cm.Fit(taught_spots(rng, noise=0.0), 'cart')
        for x, y in new_places(rng):
            d = tip(fit.poses(pixel(x, y))['grasp']['command']) - (x, y, 22)
            self.assertLess(np.abs(d).max(), 2.5)

    def test_new_places_after_nine_taught_ones(self):
        every = [self.errors(seed)[0] for seed in range(10)]
        worst = np.vstack(every).max(axis=0)
        self.assertLess(worst[0], 5.0)
        self.assertLess(worst[1], 3.0)
        self.assertLess(np.median(np.vstack(every)[:, 0]), 2.5)

    def test_a_bad_spot_is_pointed_out(self):
        spots = taught_spots(np.random.default_rng(3), noise=0.3)
        spots[4]['cube']['u'] += 25.0
        kind, errors = cm.choose_fit(spots)
        self.assertEqual(int(cm.spot_errors(errors[kind]).argmax()), 4)

    def test_height_guard(self):
        fit = cm.Fit(taught_spots(np.random.default_rng(1), noise=0.0), 'cart')
        fit.phase['grasp']['z'][0] -= 8.0
        with self.assertRaisesRegex(cm.CubeError, '낮습니다'):
            fit.poses(pixel(210, 65))


class Bench(Base):
    """A taught folder and a fake arm with a camera."""

    def setUp(self):
        super().setUp()
        with open(self.sets, 'a', encoding='utf-8') as f:
            f.write('cameras:\n  top:\n    device: x\n')

    def cube(self, *args, link=None, term=None):
        term = term or Term()
        code, out = cm.run([args[0], '--config', SKILL_EXAMPLE, *args[1:], '--gate-config', self.gate, '--sets-file', self.sets,
                            '--dir', self.taught, '--state-dir', os.path.join(self.d, 'state')], term, lambda *a: link)
        return code, out, str(term)

    def store(self):
        return cm.Store(self.taught, SET)

    def fill(self, seed=5):
        """Nine spots in the file, and lift, above_cup, release of ./omx teach."""
        self.teach({n: COMMANDS[n] for n in ('lift', 'above_cup', 'release')})
        store = self.store()
        store.spots = dict(enumerate(taught_spots(np.random.default_rng(seed)), 1))
        store.clear = {'command': CLEAR, 'measured': [*np.add(CLEAR[:5], sag(CLEAR)[:5]), OPEN]}
        store.picture('reference.jpg', BARE)
        store.write()

    def arm(self, *places, cube=True, start=None, picture=None):
        link = self.alone(start, cube)
        link.name, link.pubs = 'cube_map', (['cube_map'], ['policy_gate'])
        return give_camera(link, picture or (lambda: with_cubes(*places, *IN_CUP[:dropped(link)])))

    def with_cup(self, picture=BARE):
        """As fill, the taught cup under the hand of above_cup, and its picture with the last spot."""
        self.fill()
        self.teach({'above_cup': q_at(118, 200, 165, SHUT, 60), 'release': q_at(118, 200, 165, OPEN, 60)})
        self.store().picture('spot_09.jpg', picture)


class Flow(Bench):
    """The commands, from teaching to picking."""

    def test_teach_a_spot_again_and_delete(self):
        q = {n: reach(210, 45, z, 80, 0.2) + [g] for n, z, g in
             (('above_cube', 75, OPEN), ('at_cube', 22, OPEN), ('grasp', 22, SHUT))}
        link = give_camera(leader_link(CLEAR), lambda: with_cubes(pixel(210, 45)))
        order = [CLEAR, q['above_cube'], q['above_cube'], q['at_cube'], q['at_cube'], q['grasp'], q['grasp']]
        poses = iter(order)

        def lead():
            command = next(poses, order[-1])
            link.gripper_stop = CUBE
            link.lead(command)
        # The third Enter (still above the cube) and the fifth (not closed) are refused; b goes back one step.
        code, _, text = self.cube('teach', '2', link=link, term=Term(['', '', '', '', '', 'b', ''], lead))
        self.assertEqual(code, 1, text)              # input ended before the grasp: nothing kept
        self.assertEqual(self.store().spots, {})
        self.assertIn('충분히 낮지 않습니다', text)
        self.assertIn('꼭 쥐세요', text)
        poses = iter([CLEAR, *q.values()])
        code, _, text = self.cube('teach', '2', link=link, term=Term([''] * 4, lead))
        self.assertEqual(code, 0, text)
        spot = self.store().spots[2]
        np.testing.assert_allclose(spot['grasp']['command'], q['grasp'], atol=1e-4)
        self.assertLess(math.dist((spot['cube']['u'], spot['cube']['v']), pixel(210, 45)), 1.5)
        np.testing.assert_allclose(self.store().clear['command'], CLEAR, atol=1e-4)
        self.assertTrue(os.path.exists(os.path.join(self.taught, f'{SET}.cube', 'spot_02_found.jpg')))
        self.assertEqual(self.cube('teach', '--delete', '7')[0], 1)
        self.assertEqual(self.cube('teach', '--delete', '2')[0], 0)
        self.assertEqual(self.store().spots, {})
        with open(os.path.join(self.taught, f'{SET}.cube.history.jsonl'), encoding='utf-8') as f:
            self.assertEqual(json.loads(f.readline())['spot'], 2)

    def test_teach_wants_one_cube_the_same_way_round(self):
        self.fill()
        for picture, word in ((BARE, '찾지 못'), (with_cubes((150, 250), (230, 330)), '2개'),
                              (with_cubes((150, 250), angle=25), '같은 방향'),
                              (np.roll(with_cubes((150, 250)), 6, axis=1), '움직인 것')):
            link = give_camera(leader_link(CLEAR), lambda p=picture: p)
            code, _, text = self.cube('teach', '10', link=link, term=Term(['', 'q']))
            self.assertEqual(code, 1)
            self.assertIn(word, text)

    def test_fit_prints_every_spot(self):
        self.fill()
        code, out, text = self.cube('fit')
        self.assertEqual(code, 0, text)
        self.assertEqual(len(out['spots']), 9)
        self.assertLess(out['median_mm'], 6.0)
        self.assertIn('관절 1차식', text)
        self.assertEqual(set(out['paths']), {'1', '4'}, text)      # these stand within a hand's width of the cup
        self.assertIn('컵 자리 위', out['paths']['1'])
        store = self.store()
        store.spots = {n: store.spots[n] for n in (1, 2, 3)}
        store.write()
        self.assertEqual(self.cube('fit')[0], 1)

    def test_a_hand_dipping_while_it_closes_is_refused_as_in_replay(self):
        """Leaning at the cube, upright when closed: the fingers swing some mm below both on the way."""
        self.fill()
        store = self.store()
        for (x, y), spot in zip(SPOTS, store.spots.values()):
            q = reach(x, y, 22, 35, math.atan2(y, x))
            spot['at_cube'] = {'command': [*q, OPEN], 'measured': [*np.add(q, sag([*q, 0])[:5]), OPEN]}
        store.write()
        code, out, text = self.cube('fit')
        self.assertEqual(code, 0, text)
        self.assertIn('grasp: 집게를 닫으며', out['paths']['5'])
        link = self.arm(pixel(200, 70), start=self.store().clear['measured'])
        code, out, text = self.cube('pick', link=link)
        self.assertEqual((code, link.published), (tr.sk.EXIT_REFUSED, []), text)
        self.assertIn('grasp: 집게를 닫으며', text)

    def test_pick_goes_to_the_cube_and_back_to_the_clear_pose(self):
        self.fill()
        x, y = 200, 70
        link = self.arm(pixel(x, y), start=tr.FOLDED)
        code, out, text = self.cube('pick', '--dry-run', link=link)
        self.assertEqual(code, 0, text)
        self.assertEqual(link.published, [])
        code, out, text = self.cube('pick', link=link)
        self.assertEqual(code, 0, text)
        steps = [d['step'] for d in out['done']]
        self.assertEqual(steps[:7], ['above_cube(팔)', *tr.POSES])
        self.assertEqual(steps[-2:], ['대기 자세(돌아오기)', '집게 벌리기'])
        sent = next(d for d in out['done'] if d['step'] == 'grasp')['sent_q']
        self.assertLess(np.abs(tip(sent[:5]) - (x, y, 22)).max(), 6.0)
        everything = np.array(link.published)
        self.assertLessEqual(everything[:, 3].max(), CFG['move']['joint4_max_rad'])
        self.assertLessEqual(np.abs(np.diff(everything[:, :5], axis=0)).max() * 100.0, 0.15 * 1.001)
        code, out, text = self.cube('pick', link=link)              # again, from the clear pose
        self.assertEqual(code, 0, text)
        self.assertNotIn('대기 자세 (', text)

    def test_pick_refuses_before_going_to_the_cube(self):
        self.fill()
        inside = pixel(200, 70)
        for picture, word in ((BARE, '찾지 못'), (with_cubes(inside, (330, 330)), '2개'),
                              (with_cubes(pixel(200, 150)), '범위 밖'), (with_cubes(inside, angle=25), '돌아가'),
                              (np.roll(with_cubes(inside), 6, axis=1), '움직인 것')):
            for mode in (['--dry-run'], []):
                with self.subTest(word=word, mode=mode):
                    link = self.arm(picture=lambda p=picture: p, start=self.store().clear['measured'])
                    code, _, text = self.cube('pick', *mode, link=link)
                    self.assertEqual(code, 1, text)
                    self.assertIn(word, text)
                    self.assertEqual(link.published, [])

    def test_pick_stops_with_nothing_in_the_gripper(self):
        self.fill()
        link = self.arm(pixel(200, 70), cube=False)
        code, out, text = self.cube('pick', link=link)
        self.assertEqual(code, 1, text)
        self.assertEqual(out['failed_step'], 'grasp')
        self.assertEqual(out['done'][-1]['step'], 'grasp')
        code, _, text = self.cube('pick', link=self.arm(pixel(200, 70), start=link.q))    # and on from there
        self.assertEqual(code, 0, text)

    def test_an_empty_gripper_is_told_from_a_nearly_closed_one(self):
        """Measured on the arm: 0.04 with the cube between the fingers, closed at about -0.11 without."""
        self.fill()
        store = self.store()
        for spot in store.spots.values():
            spot['grasp']['measured'][5] = 0.04
        store.write()
        lift = tr.load_poses(self.taught, SET)['lift']
        lift['measured'][5] = 0.04
        tr.save_pose(self.taught, SET, 'lift', lift)
        code, out, text = self.cube('pick', link=self.arm(pixel(200, 70), cube=False))
        self.assertEqual((code, out.get('failed_step')), (1, 'grasp'), text)

    def test_pick_stops_when_the_arm_does_not_arrive(self):
        self.fill()
        link = self.arm(pixel(200, 70), start=self.store().clear['measured'])
        link.stuck = (0, 0.27)               # joint 1 does not turn as far as the cube
        code, out, text = self.cube('pick', link=link)
        self.assertEqual(code, 4, text)
        self.assertIn('더 보내지 않습니다', text)

    def test_pick_needs_the_taught_cup(self):
        self.fill()
        os.remove(tr.pose_file(self.taught, SET))
        code, _, text = self.cube('pick', '--dry-run', link=self.arm(pixel(200, 70)))
        self.assertEqual(code, 2)
        self.assertIn('lift', text)

    def test_the_cube_is_dropped_over_the_cup_with_the_arm_standing(self):
        self.with_cup()
        link = self.arm(pixel(200, 70), start=self.store().clear['measured'])
        code, out, text = self.cube('pick', link=link)
        self.assertEqual(code, 0, text)
        sent = {d['step']: d['sent_q'] for d in out['done']}
        self.assertEqual(sent['release'][:5], sent['above_cup'][:5])
        self.assertAlmostEqual(sent['release'][5], CUBE + CFG['pick']['open_by_rad'], places=2)
        self.assertEqual(sent['대기 자세(돌아오기)'][5], sent['release'][5])          # not wider on the way out
        self.assertEqual(list(sent)[-2:], ['대기 자세(돌아오기)', '집게 벌리기'])
        self.assertAlmostEqual(sent['집게 벌리기'][5], OPEN, places=3)
        self.assertEqual(out['cup'], {'reference': 'spot_09.jpg', 'before_px': [0, 0], 'after_px': [0, 0], 'moved_px': [0, 0], 'changed_px': out['cup']['changed_px']})
        self.assertGreater(out['cup']['changed_px'], cm.CUP_CHANGED)

    def test_a_gripper_that_hardly_opens_does_not_leave_with_the_cube(self):
        self.with_cup()
        link = self.arm(pixel(200, 70), start=self.store().clear['measured'])
        base = link.sleep

        def sleep(seconds):
            base(seconds)
            if link.published and abs(link.published[-1][5] - CUBE - CFG['pick']['open_by_rad']) < 0.02:
                link.q[5] = CUBE + 0.03
        link.sleep = sleep
        code, out, text = self.cube('pick', link=link)
        self.assertEqual((code, out.get('failed_step')), (4, 'release'), text)

    def test_the_old_release_can_be_set(self):
        self.with_cup()
        config = os.path.join(self.d, 'skill.yaml')
        with open(SKILL_EXAMPLE, encoding='utf-8') as f, open(config, 'w', encoding='utf-8') as g:
            g.write(f.read().replace('release: in_place', 'release: taught'))
        link = self.arm(pixel(200, 70), start=self.store().clear['measured'])
        code, out, text = self.cube('pick', '--config', config, link=link)
        self.assertEqual(code, 0, text)
        self.assertEqual([d['step'] for d in out['done']][-3:], ['release', 'above_cup(돌아오기)', '대기 자세(돌아오기)'])
        release = tr.load_poses(self.taught, SET)['release']['command']
        np.testing.assert_allclose(out['done'][-3]['sent_q'], release, atol=1e-3)

    def offset_config(self, offset):
        config = os.path.join(self.d, 'skill_offset.yaml')
        with open(SKILL_EXAMPLE, encoding='utf-8') as f, open(config, 'w', encoding='utf-8') as g:
            g.write(f.read().replace('above_cup_offset_mm: [0, 0, 0]', f'above_cup_offset_mm: {offset}'))
        return config

    def test_above_cup_is_moved_by_the_offset(self):
        self.with_cup()
        with open(tr.pose_file(self.taught, SET), encoding='utf-8') as f:
            file = f.read()
        old = json.loads(file)['poses']['above_cup']['command']
        link = self.arm(pixel(200, 70), start=self.store().clear['measured'])
        code, out, text = self.cube('pick', '--config', self.offset_config([12, -4, 10]), link=link)
        self.assertEqual(code, 0, text)
        sent = {d['step']: d['sent_q'] for d in out['done']}
        moved = np.subtract(arm_ik.fk(sent['above_cup'])['tcp_mm'], arm_ik.fk(old)['tcp_mm'])
        np.testing.assert_allclose(moved, [12, -4, 10], atol=0.1)
        self.assertAlmostEqual(sent['above_cup'][4], old[4], places=3)
        self.assertAlmostEqual(sum(sent['above_cup'][1:4]), sum(old[1:4]) + math.radians(out['above_cup']['tilt_deg']), places=3)
        self.assertEqual(sent['release'][:5], sent['above_cup'][:5])
        self.assertEqual(out['above_cup']['offset_mm'], [12, -4, 10])
        self.assertIn('x +12, y -4, z +10 mm', text)
        with open(tr.pose_file(self.taught, SET), encoding='utf-8') as f:
            self.assertEqual(f.read(), file)                     # what was taught stays

    def test_the_moved_above_cup_of_the_real_arm(self):
        """Taught 2026-12-26. With the hand kept as it was joint 4 would go to 1.97 rad: tilted as little as needed."""
        real = {'command': [0.82682, -0.10584, -0.4648, 1.82237, -0.08437, -0.19942],
                'measured': [0.84216, -0.05983, -0.43718, 1.8193, -0.08283, 0.04449]}
        cfg = {**CFG, 'pick': {**CFG['pick'], 'above_cup_offset_mm': [15, 0, 10]}}
        out = {}
        new = cm.move_above_cup({'above_cup': real}, LIMITS, cfg, lambda _: None, out)['above_cup']
        np.testing.assert_allclose(np.subtract(arm_ik.fk(new['command'])['tcp_mm'], arm_ik.fk(real['command'])['tcp_mm']),
                                   [15, 0, 10], atol=1e-6)
        self.assertLessEqual(new['command'][3], CFG['move']['joint4_max_rad'])
        self.assertLess(abs(out['above_cup']['tilt_deg']), 4.0)
        np.testing.assert_allclose(np.subtract(new['measured'], real['measured']),
                                   np.subtract(new['command'], real['command']), atol=1e-9)
        # The cup check goes with the hand, and is not lower than before.
        (_, before), (centre, after) = cm.cup_of({'above_cup': real}, LIMITS, cfg), cm.cup_of({'above_cup': new}, LIMITS, cfg)
        np.testing.assert_allclose(centre, arm_ik.fk(new['command'])['tcp_mm'][:2])
        self.assertGreater(after, before)

    def test_no_offset_changes_nothing_and_a_bad_one_is_refused(self):
        taught, out = {'above_cup': {}}, {}
        self.assertIs(cm.move_above_cup(taught, LIMITS, CFG, None, out), taught)
        self.assertEqual(out, {})
        self.with_cup()
        for offset in ([0, 0, -5], [40, 0, 0], [1, 2], '5'):
            link = self.arm(pixel(200, 70), start=self.store().clear['measured'])
            code, _, text = self.cube('pick', '--config', self.offset_config(offset), link=link)
            self.assertEqual((code, link.published), (2, []), text)
            self.assertIn('above_cup_offset_mm', text)

    def test_an_offset_out_of_reach_is_refused_before_anything_moves(self):
        self.with_cup()
        self.teach({'above_cup': q_at(330, 0, 165, SHUT, 40), 'release': q_at(330, 0, 165, OPEN, 40)})
        link = self.arm(pixel(200, 70))
        code, _, text = self.cube('pick', '--config', self.offset_config([28, 0, 0]), link=link)
        self.assertEqual((code, link.published), (1, []), text)
        self.assertIn('pick.above_cup_offset_mm', text)

    def test_a_moved_cup_is_refused_before_anything_moves(self):
        self.with_cup()
        scene = with_cubes(pixel(200, 70))
        for start in (tr.FOLDED, self.store().clear['measured']):
            for shift, words in (((-12, 0), ('왼쪽 12 px', '오른쪽 12 px')), ((0, 70), ('아래 70 px', '위 70 px'))):
                for mode in (['--dry-run'], []):
                    with self.subTest(shift=shift, mode=mode):
                        link = self.arm(start=start, picture=lambda: cup_moved(scene, *shift))
                        code, out, text = self.cube('pick', *mode, link=link)
                        self.assertEqual((code, link.published), (1, []), text)
                        self.assertEqual(out['cup_px'], list(shift))
                        for word in words:
                            self.assertIn(word, text)
        link = self.arm(start=start, picture=lambda: cup_moved(scene, 5, -3))
        self.assertEqual(self.cube('pick', '--dry-run', link=link)[0], 0)

    def test_a_cup_pushed_by_the_pick_is_told(self):
        self.with_cup()
        link = self.arm(start=self.store().clear['measured'],
                        picture=lambda: cup_moved(with_cubes(pixel(200, 70), *IN_CUP[:dropped(link)]), -9 if len(link.published) > 1000 else 2, 0))
        code, out, text = self.cube('pick', link=link)
        self.assertEqual(code, 0, text)
        self.assertEqual((out['cup']['before_px'], out['cup']['moved_px']), ([2, 0], [-11, 0]))
        self.assertIn('이번에 밀린 거리: 왼쪽 11 px', text)
        self.assertIn('오른쪽 9 px', text)

    def test_no_cup_is_only_a_warning(self):
        for taught, now in ((cup_moved(BARE, None, 0), BARE), (BARE, cup_moved(BARE, None, 0))):
            self.with_cup(taught)
            scene = with_cubes(pixel(200, 70))
            picture = scene if now is BARE else cup_moved(scene, None, 0)
            link = self.arm(start=self.store().clear['measured'], picture=lambda: picture)
            code, out, text = self.cube('pick', link=link)
            self.assertEqual(code, 0, text)
            self.assertIsNone(out['cup']['before_px'])
            self.assertIn('컵 자리를 확인하지 못했습니다', text)


class SeveralCubes(Bench):
    """pick --count: a new photo for each cube, what lies in the cup left out, never low over the others."""
    NEAR, FAR = (185, 60), (241, 60)            # mm; the far one is 56 mm further from the arm

    def scene(self, link, order, cup=lambda dropped: (0, 0), inside=True):
        """The picture after so many releases: the cubes of order go into the cup one by one."""
        def picture():
            n = dropped(link)
            image = with_cubes(*[pixel(*c) for c in order[n:]], *(IN_CUP[:n] if inside else []))
            return cup_moved(image, *cup(n)) if cup(n) != (0, 0) else image
        return give_camera(link, picture)

    def standing(self, **kw):
        link = self.arm(pixel(*self.NEAR), start=kw.pop('start', self.store().clear['measured']), **kw)
        return link

    def sent_to(self, entry, place):
        grasp = next(d for d in entry['done'] if d['step'] == 'grasp')['sent_q']
        self.assertLess(math.dist(tip(grasp[:5])[:2], place), 6.0)

    def test_two_cubes_one_after_the_other(self):
        self.with_cup()
        for start in (tr.FOLDED, None):
            link = self.standing(**({'start': start} if start else {}))
            self.scene(link, [self.NEAR, self.FAR])
            code, out, text = self.cube('pick', '--count', '2', '--dry-run', link=link)
            self.assertEqual((code, link.published), (0, []), text)
            self.assertEqual(text.count('통과: grasp'), 2)
            code, out, text = self.cube('pick', '--count', '2', link=link)
            self.assertEqual(code, 0, text)
            self.assertEqual(out['placed'], 2)
            self.sent_to(out['picks'][0], self.NEAR)
            self.sent_to(out['picks'][1], self.FAR)
            self.assertIn('모두 넣었습니다', text)
            lines = cm.records(out)
            self.assertEqual([(r['cube_no'], r['ok'], r['set'], r['count']) for r in lines], [(1, True, SET, 2), (2, True, SET, 2)])
            self.assertNotIn('picks', lines[1])

    def test_the_wrong_number_is_refused_before_anything_moves(self):
        self.with_cup()
        for places, count in (([self.NEAR], '2'), ([self.NEAR, self.FAR], '3'), ([self.NEAR, self.FAR, (210, 100)], '2')):
            for start in (tr.FOLDED, self.store().clear['measured']):
                link = self.scene(self.standing(start=start), places)
                code, out, text = self.cube('pick', '--count', count, link=link)
                self.assertEqual((code, link.published, out['placed']), (1, [], 0), text)
                self.assertIn(f'{count}개 있어야 하는데 {len(places)}개', text)
        with self.assertRaises(SystemExit):
            cm.parse_args(['pick', '--count', '7'])

    def test_two_side_by_side_are_refused_with_what_to_move(self):
        self.with_cup()
        places = [(200, 45), (200, 90)]
        for start in (tr.FOLDED, self.store().clear['measured']):
            link = self.scene(self.standing(start=start), places)
            code, _, text = self.cube('pick', '--count', '2', '--turn', '0', link=link)
            self.assertEqual((code, link.published), (1, []), text)
            self.assertIn('안전하게 집을 순서가 없습니다', text)
            self.assertRegex(text, r'사진 기준으로 .* [1-9] cm')

    def test_the_advice_can_be_followed(self):
        self.with_cup()
        spots = cm.usable_spots(self.store())
        taught = tr.load_poses(self.taught, SET)
        clear = tr.replay_command(CLEAR, LIMITS)
        max_step = tr.sk.load_gate_values(SET, self.gate)[1]
        them = cm.Several(spots, arm_ik.fk(taught['above_cup']['command'])['tcp_mm'][:2],
                          lambda p, turn: cm.plan_pick(p, taught, self.store().clear, clear, LIMITS, max_step, CFG))
        a, b = ({'u': u, 'v': v, 'angle': 4.0, 'score': 1.0} for u, v in (pixel(200, 45), pixel(200, 90)))
        self.assertEqual(them.order([a, b]), ([], [a, b]))
        words = them.advice([a, b])
        moved = [a, b]
        for u, v, way in re.findall(r'\((\d+), (\d+)\) 큐브를 ([^;]*)', words):
            i = min((0, 1), key=lambda k: math.dist((moved[k]['u'], moved[k]['v']), (int(u), int(v))))
            step = {w: int(n) for w, n in re.findall(r'(오른쪽|왼쪽|아래|위)[^\d]*(\d+) cm', way)}
            moved[i] = them.moved(moved[i], step.get('오른쪽', 0) - step.get('왼쪽', 0), step.get('아래', 0) - step.get('위', 0))
        self.assertEqual(them.order(moved)[1], [], words)

    def test_the_hand_is_measured_against_the_other_cube(self):
        self.with_cup()
        store, taught = self.store(), tr.load_poses(self.taught, SET)
        spots = cm.usable_spots(store)
        max_step = tr.sk.load_gate_values(SET, self.gate)[1]
        poses = cm.Fit(spots, 'cart').poses(pixel(*self.NEAR))
        legs = cm.plan_pick(poses, taught, store.clear, tr.replay_command(CLEAR, LIMITS), LIMITS, max_step, CFG)
        mat = cm.Mat(spots)
        x, y = arm_ik.fk(poses['grasp']['command'])['tcp_mm'][:2]
        self.assertEqual(cm.beside_mm(legs, poses, (x, y + 40), mat)[0], 0.0)          # where the fingers open
        self.assertGreater(cm.beside_mm(legs, poses, (x + 58, y), mat)[0], cm.BESIDE_MM)
        self.assertGreater(cm.beside_mm(legs, poses, (x + 75, y), mat)[0], cm.beside_mm(legs, poses, (x + 58, y), mat)[0])
        # A lift that goes out low over the other cube, with what is in the hand.
        i = [p.cmd for p in legs].index('lift')
        low = cm.one_leg('lift', legs[i].start, {'command': [*reach(260, y, 30, 82, legs[i].start[4]), -0.11],
                                                 'measured': [0.0] * 6}, -0.11, None, LIMITS, max_step, CFG, 0.15)
        self.assertEqual(cm.beside_mm([*legs[:i], low, *legs[i + 1:]], poses, (x + 58, y), mat), (0.0, 'lift'))

    def test_a_pushed_cup_stops_before_the_second(self):
        self.with_cup()
        link = self.standing()
        self.scene(link, [self.NEAR, self.FAR], cup=lambda dropped: (-10, 0) if dropped else (0, 0))
        code, out, text = self.cube('pick', '--count', '2', link=link)
        self.assertEqual((code, out['placed']), (1, 1), text)
        self.assertIn('2개 중 1개를 넣고', text)
        self.assertNotIn('done', out['picks'][1])
        lines = cm.records(out)
        self.assertEqual([r['ok'] for r in lines], [True, False])
        self.assertIn('오른쪽 10 px', lines[1]['error']['detail'])
        self.assertNotIn('error', lines[0])

    def test_a_cup_that_is_gone_stops_before_the_second(self):
        self.with_cup()
        link = self.standing()
        self.scene(link, [self.NEAR, self.FAR], cup=lambda dropped: (None, 0) if dropped else (0, 0), inside=False)
        code, out, text = self.cube('pick', '--count', '2', link=link)
        self.assertEqual((code, out['placed']), (1, 1), text)
        self.assertIn('컵을 찾지 못했습니다', text)

    def test_a_cube_beside_the_cup_stops(self):
        self.with_cup()
        link = self.standing()
        self.scene(link, [self.NEAR, self.FAR, (230, 230)])                 # third: shows up only as a wrong count
        code, out, text = self.cube('pick', '--count', '2', link=link)
        self.assertEqual((code, link.published), (1, []), text)
        link = self.standing()
        give_camera(link, lambda: with_cubes(*[pixel(*c) for c in (
            [self.NEAR, self.FAR] if len(link.published) < 1000 else [self.FAR, (230, 230)])], *IN_CUP[:dropped(link)]))      # dropped outside
        code, out, text = self.cube('pick', '--count', '2', link=link)
        self.assertEqual((code, out['placed'], len(out['picks'])), (1, 0, 1), text)
        self.assertIn('1개 있어야 하는데 2개', text)

    def test_nothing_in_the_gripper_stops_without_a_retry(self):
        self.with_cup()
        link = self.standing(cube=False)
        self.scene(link, [self.NEAR, self.FAR])
        code, out, text = self.cube('pick', '--count', '2', link=link)
        self.assertEqual((code, out['placed'], out['failed_step']), (1, 0, 'grasp'), text)
        self.assertIn('2개 중 0개', text)
        self.assertEqual([(r['cube_no'], r['ok'], r['failed_step']) for r in cm.records(out)], [(1, False, 'grasp')])


class Stacked(Bench):
    """pick --stacked 2: the upper cube of a stack first, then the lower one as any other."""

    NEAR, FAR = SeveralCubes.NEAR, SeveralCubes.FAR
    scene, standing, sent_to = SeveralCubes.scene, SeveralCubes.standing, SeveralCubes.sent_to

    def seen(self, place):
        """Where the camera sees the top of a stack that stands at place: under() backwards."""
        part = cm.CUBE_MM / cm.CAMERA_ABOVE_MM
        return tuple((p - f * part) / (1 - part) for p, f in zip(pixel(*place), cm.CAMERA_FOOT_PX))

    def stack(self, link, place, *after):
        """The stack until the first release, then the cubes of after, one less after every other release."""
        def picture():
            n = dropped(link)
            return with_cubes(*([self.seen(place)] if not n else [*map(lambda c: pixel(*c), after[n - 1:]), *IN_CUP[:n]]))
        return give_camera(link, picture)

    def test_both_go_into_the_cup(self):
        self.with_cup()
        for start in (tr.FOLDED, self.store().clear['measured']):
            link = self.stack(self.standing(start=start), self.NEAR, (188, 62))
            code, out, text = self.cube('pick', '--stacked', '2', '--dry-run', link=link)
            self.assertEqual((code, link.published), (0, []), text)
            self.assertEqual((text.count('통과: grasp'), text.count('통과: 곧게 올리기')), (2, 1), text)
            code, out, text = self.cube('pick', '--stacked', '2', link=link)
            self.assertEqual((code, out['placed']), (0, 2), text)
            high, low = ({d['step']: d['sent_q'] for d in p['done']} for p in out['picks'])
            self.sent_to(out['picks'][0], self.NEAR)
            self.sent_to(out['picks'][1], (188, 62))
            self.assertAlmostEqual(tip(high['grasp'][:5])[2] - tip(low['grasp'][:5])[2], 23.0, delta=2.0)
            self.assertNotIn('곧게 올리기', low)
            self.assertLess(out['picks'][0]['lower_moved_mm'], 7.0)
            self.assertEqual([(r['ok'], r['stacked']) for r in cm.records(out)], [(True, True)] * 2)

    def test_the_upper_cube_goes_straight_up(self):
        self.with_cup()
        store, taught = self.store(), tr.load_poses(self.taught, SET)
        poses = cm.Fit(cm.usable_spots(store), 'cart').poses(pixel(*self.NEAR))
        high, legs = cm.plan_upper(poses, taught, store.clear, tr.replay_command(CLEAR, LIMITS), LIMITS,
                                   tr.sk.load_gate_values(SET, self.gate)[1], CFG)
        for name in cm.PHASES:
            a, b = (arm_ik.fk(p[name]['command']) for p in (poses, high))
            np.testing.assert_allclose(np.subtract(b['tcp_mm'], a['tcp_mm']), (0, 0, 23), atol=0.01)
            self.assertAlmostEqual(a['pitch_deg'], b['pitch_deg'], places=4)
        names = [p.cmd for p in legs]
        up = legs[names.index('grasp') + 1]
        self.assertEqual((up.cmd, names[names.index('grasp') + 2]), ('곧게 올리기', 'lift'))
        way = np.array([arm_ik.fk(q[:5])['tcp_mm'] for q in tr.sk.path_samples(up.start, up.target, 0.01)]) - arm_ik.fk(up.start[:5])['tcp_mm']
        self.assertAlmostEqual(way[-1, 2], cm.STRAIGHT_UP_MM, places=2)
        self.assertLess(np.hypot(way[:, 0], way[:, 1]).max(), 2.0)

    def test_the_wrong_number_afterwards_stops(self):
        self.with_cup()
        for after, word in (((), '0개 보입니다'), (((185, 60), (241, 60)), '2개 보입니다')):
            link = self.stack(self.standing(), self.NEAR, *after)
            code, out, text = self.cube('pick', '--stacked', '2', link=link)
            self.assertEqual((code, out['placed'], len(out['picks'])), (1, 0, 1), text)
            self.assertIn(word, text)

    def test_refused_before_anything_moves(self):
        self.with_cup()
        for places, word in (([], '0개'), ([self.NEAR, self.FAR], '2개'), ([(262, 60)], '옮기세요')):
            link = self.scene(self.standing(), places)
            code, _, text = self.cube('pick', '--stacked', '2', link=link)
            self.assertEqual((code, link.published), (1, []), text)
            self.assertIn(word, text)
        for more in (['--count', '2'], ['--count', '1']):
            with self.assertRaises(SystemExit):
                cm.parse_args(['pick', '--stacked', '2', *more])

    def test_nothing_in_the_gripper_stops(self):
        self.with_cup()
        link = self.stack(self.standing(cube=False), self.NEAR)
        code, out, text = self.cube('pick', '--stacked', '2', link=link)
        self.assertEqual((code, out['placed'], out['failed_step']), (1, 0, 'grasp'), text)


class SeveralPiles(Bench):
    """pick --piles: two or three piles, the height of each counted, the cup looked into, a part taken and gone on with."""
    NEAR, A, B = SeveralCubes.NEAR, (180, 60), (243, 62)
    standing, sent_to, seen = SeveralCubes.standing, SeveralCubes.sent_to, Stacked.seen

    def setUp(self):
        super().setUp()
        self.with_cup()
        self.heap, self.link, self.before = {}, None, 0

    def arm_at(self, places, high=2, land=True, **kw):
        """A fake arm and what stands there; every release takes the top of the pile grasped last."""
        self.heap, link, state = dict.fromkeys(places, high), self.standing(**kw), {'n': 0}
        inside = self.before

        def picture():
            while state['n'] < dropped(link):
                state['n'] += 1
                grip = np.array([q[5] for q in link.published])
                q = link.published[int(np.where(np.diff((grip < CUBE).astype(int)) == 1)[0][state['n'] - 1])]
                near = min(self.heap, key=lambda p: math.dist(p, tip(q[:5])[:2]))
                self.heap[near] -= 1
            shown = [(self.seen(p) if h == 2 else pixel(*p)) for p, h in self.heap.items() if h]
            return with_cubes(*shown, *(IN_CUP[:inside + state['n']] if land else []))
        self.link = link
        return give_camera(link, picture)

    def result(self):
        with open(os.path.join(self.taught, f'{SET}.pick_result.json'), encoding='utf-8') as f:
            return json.load(f)

    def test_all_of_two_piles(self):
        link = self.arm_at([self.A, self.B], start=tr.FOLDED)
        code, out, text = self.cube('pick', '--piles', '2', '--dry-run', link=link)
        self.assertEqual((code, link.published), (0, []), text)
        self.assertEqual((text.count('통과: grasp'), text.count('통과: 곧게 올리기')), (4, 2), text)
        self.assertFalse(os.path.exists(os.path.join(self.taught, f'{SET}.pick_result.json')))
        code, out, text = self.cube('pick', '--piles', '2', link=link)
        self.assertEqual((code, out['placed'], set(self.heap.values())), (0, 4, {0}), text)
        self.assertEqual(sorted(p['high'] for p in out['picks']), [1, 1, 2, 2])
        r = self.result()
        self.assertEqual((r['state'], r['ok'], r['exit'], r['asked'], r['placed'], r['unsure'], r['left'], r['piles'], r['moved'], r['warnings']),
                         ('done', True, 0, 4, 4, 0, 0, [], True, []))
        self.assertEqual([x['piles'] and x['cube_no'] for x in cm.records(out)], [1, 2, 3, 4])
        code, _, text = self.cube('pick', '--piles', 'rest', link=link)
        self.assertEqual(code, 1)
        self.assertIn('남긴 더미가 없습니다', text)

    def test_a_part_and_then_the_rest(self):
        link = self.arm_at([self.A, self.B])
        code, _, text = self.cube('pick', '--piles', '2', '--take', '1', link=link)
        self.assertEqual(code, 0, text)
        r = self.result()
        self.assertEqual((r['placed'], r['left'], sorted(p['high'] for p in r['piles']), r['resumable']), (1, 3, [1, 2], True))
        # Refused before anything moves: what is left is still known.
        code, _, text = self.cube('pick', '--piles', 'rest', '--take', '4', link=link)
        self.assertEqual((code, self.result()['moved'], self.result()['piles'], self.result()['resumable']), (1, False, r['piles'], True), text)
        stands, self.before = {p: h for p, h in self.heap.items() if h}, 1
        link = self.arm_at(stands)
        self.heap.update(stands)
        code, out, text = self.cube('pick', '--piles', 'rest', '--take', '2', link=link)
        self.assertEqual((code, out['placed'], sum(self.heap.values())), (0, 2, 1), text)
        self.assertEqual([p['high'] for p in self.result()['piles']], [1])

    def test_a_pile_that_is_not_where_it_was_is_refused(self):
        link = self.arm_at([self.A, self.B])
        self.assertEqual(self.cube('pick', '--piles', '2', '--take', '2', link=link)[0], 0)
        stands, self.before = {(x, y + 9 * (x > 200)): h for (x, y), h in self.heap.items()}, 2
        self.assertEqual(sorted(stands.values()), [1, 1])
        link = self.arm_at(stands, 1)
        code, _, text = self.cube('pick', '--piles', 'rest', link=link)
        self.assertEqual((code, link.published), (1, []), text)
        self.assertIn('벗어나 보입니다', text)

    def test_nothing_new_in_the_cup_stops_and_the_rest_is_not_trusted(self):
        link = self.arm_at([self.A, self.B], land=False)
        code, out, text = self.cube('pick', '--piles', '2', link=link)
        self.assertEqual((code, out['placed'], len(out['picks'])), (1, 0, 1), text)
        self.assertIn('컵 안이 놓기 전과 똑같습니다', text)
        r = self.result()
        self.assertEqual((r['state'], r['placed'], r['unsure'], r['resumable'], r['error']['code']), ('stopped', 0, 1, False, 'cube'))
        self.assertIn('믿을 수 없습니다', self.cube('pick', '--piles', 'rest', link=link)[2])

    def test_an_empty_gripper_is_not_unsure(self):
        link = self.arm_at([self.A], cube=False)
        code, _, text = self.cube('pick', '--piles', '1', link=link)
        self.assertEqual((code, self.result()['unsure'], self.result()['resumable']), (1, 0, False), text)

    def test_the_wrong_number_and_too_close_are_refused(self):
        for places, piles, word in (([self.A], '2', '2개 있어야'), ([self.A, self.B], '1', '1개 있어야'), ([(200, 45), (200, 90)], '2', '안전하게 집을 순서')):
            link = self.arm_at(places)
            code, _, text = self.cube('pick', '--piles', piles, link=link)
            self.assertEqual((code, link.published), (1, []), text)
            self.assertIn(word, text)
            self.assertEqual((self.result()['moved'], self.result()['placed']), (False, 0))
        for bad in (['--piles', '4'], ['--piles', '2', '--count', '2'], ['--take', '2'], ['--piles', 'rest', '--high', '1'], ['--piles', '1', '--take', '0']):
            with self.assertRaises(SystemExit):
                cm.parse_args(['pick', *bad])

    def test_the_order_with_the_most_room(self):
        """Against every order gone through by hand, with made up distances."""
        them = cm.Piles.__new__(cm.Piles)
        them.cup_xy, them.xy = np.zeros(2), lambda uv: np.array(uv, float)
        rng = np.random.default_rng(1)
        piles = [{'u': 100.0 * i, 'v': 0.0, 'angle': 0.0, 'high': h} for i, h in enumerate((2, 1, 2), 1)]
        mm = {k: float(rng.uniform(0, 50)) for k in np.ndindex(4, 3, 4, 3)}
        them.room = lambda a, b: (mm[int(a['u'] / 100), a['high'], int(b['u'] / 100), b['high']], '')

        def worst(order):
            high, out = [2, 1, 2], math.inf
            for i in order:
                now = [{**p, 'high': h} for p, h in zip(piles, high)]
                out = min([out, *(them.room(now[i], o)[0] for j, o in enumerate(now) if j != i and high[j])])
                high[i] -= 1
            return out
        best = max(map(worst, set(itertools.permutations([0, 0, 1, 2, 2]))))
        got, order = them.best(piles)
        self.assertEqual((got, worst(order)), (best, best))

    def test_the_result_is_the_last_line(self):
        cm_run, said = cm.run, []
        try:
            cm.run = lambda argv, term: (1, {'cmd': 'pick', 'set': SET, 'result': {'placed': 1}})
            real, cm.tr.Terminal = cm.tr.Terminal, lambda f: type('T', (), {'say': lambda _, t: said.append(t)})()
            keep = os.dup(1)
            try:
                self.assertEqual(cm.main(['pick', '--piles', '1', '--json', '--dir', self.taught]), 1)
            finally:
                os.dup2(keep, 1)
                os.close(keep)
                cm.tr.Terminal = real
        finally:
            cm.run = cm_run
        self.assertEqual(json.loads(said[-1]), {'placed': 1})


class Turned(Bench):
    """pick --count with the hand turned 90 degrees where the open fingers would touch the next cube; six cubes; a part of them."""
    WIDE = [(x, y) for x in (175, 220, 265) for y in (-60, 10, 80)]
    SIX = [(258, 32), (231, -45), (201, -3), (240, 74), (189, 75), (186, -51)]
    standing, sent_to, seen, arm_at, result = SeveralCubes.standing, SeveralCubes.sent_to, Stacked.seen, SeveralPiles.arm_at, SeveralPiles.result
    NEAR = SeveralCubes.NEAR

    def setUp(self):
        super().setUp()
        self.with_cup()
        self.heap, self.link, self.before = {}, None, 0

    def wide(self):
        """Taught over more of the mat."""
        store = self.store()
        store.spots = {n: {**s, 'time': str(n)} for n, s in enumerate(taught_spots(np.random.default_rng(5), self.WIDE, 0.5), 1)}
        store.write()

    def test_the_turned_hand(self):
        spots = taught_spots(np.random.default_rng(2))
        fit = cm.Fit(spots, 'cart')
        for x, y in ((185, 40), (210, 65), (225, 90)):
            straight = fit.poses(pixel(x, y))
            goal = arm_ik.fk(straight['grasp']['command'])['tcp_mm'][:2]
            for degrees in (90, -90):
                poses = fit.poses(pixel(x, y), degrees)
                for name in cm.PHASES:
                    a, b = straight[name], poses[name]
                    np.testing.assert_allclose(arm_ik.fk(b['command'])['tcp_mm'][:2], goal, atol=0.01)
                    self.assertAlmostEqual(cm.finger_low(a['command']), cm.finger_low(b['command']), delta=0.05)
                    self.assertAlmostEqual(cm.turn(cm.hand_yaw(a['command']), cm.hand_yaw(b['command'])), 0.0, delta=0.1)
                    self.assertAlmostEqual(math.degrees(b['command'][4] - a['command'][4]), degrees, delta=8.0)
                    self.assertAlmostEqual(math.degrees(sum(b['measured'][1:4])), 90.0, delta=max(cm.TURN_TILT_DEG) + 0.01)
                    np.testing.assert_allclose(np.subtract(b['measured'], b['command']), np.subtract(a['measured'], a['command']), atol=1e-9)
                    t = arm_ik.model.frames(arm_ik._BASE_T, [b['measured']])[0]
                    lows = [(t[k, 2] @ (cm._FINGER * (1, side, 1, 1)).T).min() * 1000 for k, side in ((6, 1), (7, -1))]
                    self.assertLess(abs(lows[0] - lows[1]), 7.0)          # the open fingers stand level

    def test_the_checks_of_the_other_joints_stay(self):
        fit = cm.Fit(taught_spots(np.random.default_rng(2)), 'cart')
        self.assertTrue(fit.poses(pixel(210, 65), 90))
        fit.phase['grasp']['high'] = fit.phase['grasp']['high'] - (0, 0, 0, 0.6, 0)
        with self.assertRaisesRegex(cm.CubeError, '돌린 자세: grasp: 계산한 joint4'):
            fit.turned(cm.Fit(taught_spots(np.random.default_rng(2)), 'cart').poses(pixel(210, 65)), 90)
        far = cm.Fit(taught_spots(np.random.default_rng(2), [(x, y) for x in (230, 260, 285) for y in (-30, 20, 70)], 0.0), 'cart')
        far.poses(pixel(283, 20))
        with self.assertRaisesRegex(cm.CubeError, '돌린 자세'):          # straight down does not reach that far
            far.poses(pixel(283, 20), 90)

    def test_one_cube_taken_turned(self):
        for degrees in ('90', '-90'):
            link = self.arm_at([(200, 60)], 1, start=tr.FOLDED)
            code, out, text = self.cube('pick', '--turn', degrees, '--dry-run', link=link)
            self.assertEqual((code, link.published), (0, []), text)
            code, out, text = self.cube('pick', '--turn', degrees, link=link)
            self.assertEqual((code, out['turn_deg'], out['cube']['turn']), (0, int(degrees), int(degrees)), text)
            self.assertIn(f'집게 방향 {int(degrees):+d}°', text)
            sent = {d['step']: d['sent_q'] for d in out['done']}
            self.assertGreater(abs(sent['grasp'][4]), 1.0)
            self.assertAlmostEqual(sent['곧게 올리기'][4], sent['grasp'][4], delta=0.1)          # joint 5 goes back above the cubes
            self.assertLess(abs(sent['above_cup'][4]), 0.6)
            self.assertAlmostEqual(tip(sent['곧게 올리기'][:5])[2] - tip(sent['grasp'][:5])[2], cm.TURNED_UP_MM, delta=2.0)
            self.sent_to(out, (200, 60))
        for bad in (['--turn', '45'], ['--piles', '1', '--turn', '90'], ['--stacked', '2', '--turn', '90'], ['--take', '1']):
            with self.assertRaises(SystemExit):
                cm.parse_args(['pick', *bad])

    def test_side_by_side_needs_the_turn_and_the_taught_way_comes_first(self):
        link = self.arm_at([(200, 45), (200, 90)], 1)
        code, out, text = self.cube('pick', '--count', '2', link=link)
        self.assertEqual((code, out['placed']), (0, 2), text)
        self.assertEqual([abs(p['turn_deg']) for p in out['picks']], [90, 0], text)
        self.assertRegex(text, r'순서: \(\d+, \d+\) 집게 [+-]90° → \(\d+, \d+\)\n')
        self.assertEqual([abs(r['turn_deg']) for r in cm.records(out)], [90, 0])
        link = self.arm_at([(185, 60), (241, 60)], 1)
        code, out, text = self.cube('pick', '--count', '2', link=link)
        self.assertEqual((code, [p['turn_deg'] for p in out['picks']]), (0, [0, 0]), text)

    def test_six_in_three_parts(self):
        self.wide()
        link = self.arm_at(self.SIX, 1)
        code, out, text = self.cube('pick', '--count', '6', '--dry-run', link=link)
        self.assertEqual((code, link.published), (0, []), text)
        self.assertEqual(text.count('통과: grasp'), 6, text)
        heap = None
        for args, left in ((('--count', '6', '--take', '2'), 4), (('--count', 'rest', '--take', '2'), 2), (('--count', 'rest'), 0)):
            if heap is not None:
                self.before += 2
                link = self.arm_at(heap, 1)
            code, out, text = self.cube('pick', *args, link=link)
            self.assertEqual((code, out['placed'], sum(self.heap.values())), (0, 2, left), text)
            r = self.result()
            self.assertEqual((r['state'], r['asked'], r['placed'], r['left'], len(r['piles']), r['scattered'], r['resumable']),
                             ('done', 2, 2, left, left, True, True))
            heap = [p for p, n in self.heap.items() if n]
        self.assertIn('남긴 큐브가 없습니다', self.cube('pick', '--count', 'rest', link=link)[2])

    def test_the_rest_is_only_gone_on_with_as_it_was_left(self):
        places = [(180, 45), (240, 50)]
        link = self.arm_at(places, 1)
        self.assertEqual(self.cube('pick', '--count', '2', '--take', '1', link=link)[0], 0)
        (x, y), = [p for p, n in self.heap.items() if n]
        self.before = 1
        for moved, word in ((0, None), (9, '벗어나 보입니다')):
            link = self.arm_at([(x, y + moved)], 1)
            code, _, text = self.cube('pick', '--count', 'rest', '--dry-run', link=link)
            self.assertEqual((code, link.published), (1 if word else 0, []), text)
            self.assertIn(word or '검사 통과', text)
        self.assertIn('--count 였습니다', self.cube('pick', '--piles', 'rest', link=link)[2])
        code, _, text = self.cube('pick', '--count', 'rest', '--take', '2', link=link)
        self.assertEqual((code, self.result()['resumable'], self.result()['left']), (1, True, 1), text)

    def test_a_pushed_neighbour_stops(self):
        link = self.arm_at([(180, 45), (240, 50)], 1)
        base = link.frames.get
        picture = [False]

        def get(camera):
            if dropped(link) and not picture[0]:
                base(camera)                        # which one is gone
                (p,), picture[0] = [p for p, n in self.heap.items() if n], True
                self.heap[p], self.heap[(p[0] + 8, p[1])] = 0, 1
            return base(camera)
        link.frames.get = get
        code, out, text = self.cube('pick', '--count', '2', link=link)
        self.assertEqual((code, out['placed']), (1, 1), text)
        self.assertIn('벗어나 보입니다', text)
        self.assertFalse(self.result()['resumable'])

    def test_the_wrist_camera_is_kept_off_the_cup(self):
        """Turned to the side of the cup the camera stands out 70 mm; the capsules of the arm do not have it."""
        store, taught = self.store(), tr.load_poses(self.taught, SET)
        poses = cm.Fit(cm.usable_spots(store), 'cart').poses(pixel(215, 95))
        args = taught, store.clear, tr.replay_command(CLEAR, LIMITS), LIMITS, tr.sk.load_gate_values(SET, self.gate)[1], CFG
        self.assertTrue(cm.plan_pick(poses, *args))
        old, cm._WRIST_CAMERA = cm._WRIST_CAMERA, cm._WRIST_CAMERA + (0, 0.08, -0.05, 0)
        try:
            with self.assertRaisesRegex(tr.sk.SkillError, '손목 카메라'):
                cm.plan_pick(poses, *args)
        finally:
            cm._WRIST_CAMERA = old

    def test_the_order_against_all_of_them(self):
        """Made up distances: an order is found whenever there is one, and 90 only when 0 is not enough."""
        them = cm.Several.__new__(cm.Several)
        them.cup_xy, them.xy, them.turns = np.zeros(2), lambda uv: np.array(uv, float), cm.TURNS
        them.one = lambda c: {}
        cubes = [{'u': float(i), 'v': 0.0, 'angle': 0.0} for i in range(4)]
        found = 0
        for seed in range(60):
            mm = np.random.default_rng(seed).uniform(0, 14, (3, 4, 4))
            them.close = lambda a, b: (mm[cm.TURNS.index(a['turn']), int(a['u']), int(b['u'])], '')

            def fits(order):
                return all(max(min([mm[t, i, j] for j in order[k + 1:]], default=99) for t in range(3)) >= cm.BESIDE_MM for k, i in enumerate(order))
            order, left = them.order(cubes)
            self.assertEqual(not left, any(map(fits, itertools.permutations(range(4)))))
            for k, c in enumerate(order):
                rest = [i for i in range(4) if i not in [int(o['u']) for o in order[:k]]]
                straight = [i for i in rest if min([mm[0, i, j] for j in rest if j != i], default=99) >= cm.BESIDE_MM]
                self.assertEqual(c['turn'] == 0, bool(straight))
            found += not left
        self.assertTrue(5 < found < 55, found)

    def test_six_cubes_close_together_are_all_found(self):
        for gap in (40, 45):
            places = [(60 + gap * i, 300 + gap * j) for i in range(3) for j in range(2)]
            seen = sorted((c['u'], c['v']) for c in cm.find_cubes(with_cubes(*places)))
            self.assertEqual(len(seen), 6)
            for got, true in zip(seen, sorted(places)):
                self.assertLess(math.dist(got, true), 2.0)


if __name__ == '__main__':
    unittest.main()
