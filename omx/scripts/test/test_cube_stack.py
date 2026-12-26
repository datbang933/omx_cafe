"""S1: one of two cubes put on the other (./omx cube stack), on made-up pictures and a sagging fake arm."""
import math
import re
import unittest

import numpy as np

import test_cube_map as base
from test_teach_replay import sag as arm_sag
from test_cube_map import CFG, CUBE, CUP, LIMITS, SET, arm_ik, cm, cup_moved, pixel, tr, with_cubes

NEAR, FAR = (182, 60), (241, 60)            # mm, base frame
STACK = CFG['stack']


def hand(q):
    return np.array(arm_ik.fk(q[:5])['tcp_mm'])


class Stacking(base.Bench):

    def scene(self, link, places=(NEAR, FAR), after=None, cup=True):
        """The picture: places, and once the cube has been let go, after (default: one cube where the lower one was)."""
        def picture():
            shut = [q[5] < 0.0 for q in link.published]
            done = True in shut and not shut[-1]
            if done and after is None:
                low = hand(link.published[len(shut) - 1 - shut[::-1].index(True)])
                now = [min(places, key=lambda p: math.dist(p, low[:2]))]
            else:
                now = after if done else places
            image = with_cubes(*[pixel(*p) for p in now])
            return image if cup else cup_moved(image, None, 0)
        return base.give_camera(link, picture)

    def standing(self, start=None, load=0.0, **kw):
        link = self.arm(pixel(*NEAR), start=start or self.store().clear['measured'], **kw)
        if load:
            slept = link.sleep

            def sleep(seconds):         # the cube in the air pulls joint 2 down
                slept(seconds)
                if link.cmd and link.cmd[5] < 0.0 and hand(link.cmd)[2] > 45:
                    link.q[1] = max(link.q[1], link.cmd[1] + arm_sag(link.cmd)[1] + load)
            link.sleep = sleep
        return link

    def put_down(self, out):
        """(grasp, put) measured joints, and the lower cube's true place."""
        at = {d['step']: d['final_q'] for d in out['done']}
        return at['grasp'], at['놓는 자리'], NEAR if out['b']['v'] < 260 else FAR

    def test_one_cube_ends_on_the_other(self):
        self.with_cup()
        for start, load, cup in ((tr.FOLDED, 0.0, True), (None, 0.015, True), (None, 0.0, False)):
            with self.subTest(start=start, load=load, cup=cup):
                link = self.scene(self.standing(start, load), cup=cup)
                code, out, text = self.cube('stack', '--dry-run', link=link)
                self.assertEqual((code, link.published), (0, []), text)
                code, out, text = self.cube('stack', link=link)
                self.assertEqual(code, 0, text)
                grasp, put, lower = self.put_down(out)
                # The upper cube's bottom over the lower one's top, and sideways.
                self.assertAlmostEqual(hand(put)[2] - hand(grasp)[2] - cm.CUBE_MM, STACK['clearance_mm'], delta=4.0)
                self.assertLess(math.dist(hand(put)[:2], lower), 6.0)
                self.assertLess(np.abs(out['put_miss_mm']).max(), 1.5)
                # As level as it stood on the mat.
                self.assertAlmostEqual(sum(put[1:4]), sum(grasp[1:4]), delta=0.03)
                self.assertEqual(out['cup_seen'], cup)
                self.assertEqual('컵이 없어' in text, not cup)
                self.assertEqual(out['done'][-1]['step'], '집게 벌리기')
                self.assertLessEqual(np.array(link.published)[:, 3].max(), CFG['move']['joint4_max_rad'])
                self.assertLess(out['after']['off_mm_rough'][0], 5.0)

    def test_the_hand_goes_straight_and_slowly_over_the_lower_cube(self):
        self.with_cup()
        link = self.scene(self.standing())
        code, out, text = self.cube('stack', link=link)
        self.assertEqual(code, 0, text)
        sent = {d['step']: d['sent_q'] for d in out['done']}
        steps = [d['step'] for d in out['done']]
        names = [n for n in steps if re.match('내리기|놓는|release|올라오기', n)]
        self.assertEqual(steps[steps.index(names[0]):steps.index(names[0]) + len(names)], names)
        end = hand(sent['놓는 자리'])[:2]
        track = np.array(link.published)
        i = next(i for i, q in enumerate(track) if np.allclose(q, sent['받칠 큐브 위'], atol=1e-3))
        j = next(j for j in range(i, len(track)) if np.allclose(track[j], sent['올라오기'], atol=1e-3))
        xy = np.array([hand(q)[:2] for q in track[i:j + 1:10]])
        self.assertLess(np.hypot(*(xy - end).T).max(), 4.0)            # the sag over the way is in the commands
        self.assertLessEqual(np.abs(np.diff(track[i:j + 1, :5], axis=0)).max() * 100.0, STACK['speed'] * 1.001)
        self.assertEqual(sent['release'][:5], sent['놓는 자리'][:5])
        self.assertAlmostEqual(sent['release'][5], CUBE + CFG['pick']['open_by_rad'], places=2)
        self.assertEqual(sent['대기 자세(돌아오기)'][5], sent['release'][5])       # wide only away from the cubes

    def stack_of(self, a, b, angles=(4.0, 4.0), cup=None):
        store = self.store()
        one, two = ({'u': p[0], 'v': p[1], 'angle': g, 'side': 26.0, 'score': 1.0} for p, g in zip((pixel(*a), pixel(*b)), angles))
        step = tr.sk.load_gate_values(SET, self.gate)[1]
        return cm.Stack(one, two, cm.usable_spots(store), cup, store.clear, LIMITS, step, CFG)

    def test_a_turned_lower_cube_is_followed_only_past_eight_degrees(self):
        self.with_cup()
        for angle in (-10.0, 0.0, 4.0, 8.0, 18.0):
            s = self.stack_of(NEAR, FAR, (4.0, angle))
            q = np.array(s.over_b(s.at_a, 3.0, s.sag[1])['measured'])
            # A cube turned clockwise in the picture (u to v) is turned clockwise seen from above.
            self.assertAlmostEqual(cm.turn(s.b_yaw, cm.hand_yaw(s.at_b)), 4.0 - angle, delta=1.5)
            self.assertLessEqual(abs(cm.turn(cm.hand_yaw(q), s.b_yaw)), cm.SAME_WAY_DEG + 1.0, angle)
        s = self.stack_of(NEAR, FAR)
        self.assertEqual(s.over_b(s.at_a, 3.0, s.sag[1])['measured'][4], s.at_a[4])      # joint 5 is left alone

    def test_the_hand_that_closed_higher_or_further_puts_the_cube_accordingly(self):
        self.with_cup()
        s = self.stack_of(NEAR, FAR)
        x, y, z = hand(s.at_a)
        yaw = math.radians(cm.hand_yaw(s.at_a))
        along = np.array([math.cos(yaw), math.sin(yaw), 0.0])
        across = np.array([-along[1], along[0], 0.0])
        before = hand(s.over_b(s.at_a, 3.0, s.sag[1])['measured'])
        for moved, wanted in (((0, 0, 3), (0, 0, 3)), (across * 3, across * 3), (along * 3, (0, 0, 0))):
            goal = np.add((x, y, z), moved)
            held = min((q for q, _ in arm_ik._arm_solutions(*goal / 1000.0, sum(s.at_a[1:4]), s.at_a[4])), key=lambda q: np.abs(q - s.at_a).max())
            np.testing.assert_allclose(hand(s.over_b(held, 3.0, s.sag[1])['measured']) - before, wanted, atol=0.2)

    def test_the_way_with_the_smaller_error_is_taken(self):
        self.with_cup()
        there, back = self.stack_of(NEAR, FAR), self.stack_of(FAR, NEAR)
        start = tr.replay_command(self.store().clear['command'], LIMITS)
        made = {there.a['v']: there, back.a['v']: back}
        for mm in ((1.0, 2.0), (2.0, 1.0)):
            there.expected['mm'], back.expected['mm'] = mm
            s, _ = cm.choose_stack([there.a, there.b], start, lambda a, b: made[a['v']], lambda _: None)
            self.assertIs(s, there if mm[0] < mm[1] else back)

    def test_refused_before_anything_moves(self):
        self.with_cup()
        ok = with_cubes(pixel(*NEAR), pixel(*FAR))
        for picture, words in ((with_cubes(pixel(*NEAR)), '1개 보입니다'), (with_cubes(pixel(*NEAR), pixel(*FAR), (300, 330)), '3개 보입니다'),
                               (with_cubes(pixel(200, 40), pixel(200, 85)), '두 방향 모두'), (with_cubes(pixel(*NEAR), pixel(260, 170)), '범위 밖'),
                               (cup_moved(ok, -12, 0), '컵이 가르칠 때보다')):
            for start in (tr.FOLDED, None):
                for mode in (['--dry-run'], []):
                    with self.subTest(words=words, start=start, mode=mode):
                        link = base.give_camera(self.standing(start), lambda p=picture: p)
                        code, _, text = self.cube('stack', *mode, link=link)
                        self.assertEqual((code, link.published), (1, []), text)
                        self.assertIn(words, text)

    def test_a_cube_in_the_cup_is_not_counted(self):
        self.with_cup()
        link = base.give_camera(self.standing(), lambda: with_cubes(pixel(*NEAR), pixel(*FAR), CUP))
        self.assertEqual(len(cm.find_cubes(with_cubes(pixel(*NEAR), pixel(*FAR), CUP))), 3)
        code, _, text = self.cube('stack', '--dry-run', link=link)
        self.assertEqual(code, 0, text)

    def test_nothing_in_the_gripper_or_a_lost_cube_stops(self):
        self.with_cup()
        code, out, text = self.cube('stack', link=self.scene(self.standing(cube=False)))
        self.assertEqual((code, out['failed_step'], out['done'][-1]['step']), (1, 'grasp', 'grasp'), text)
        self.assertIn('./omx cube stack', text)
        link = self.scene(self.standing())
        slept = link.sleep

        def sleep(seconds):
            slept(seconds)
            if link.cmd and link.cmd[5] < 0.0 and hand(link.cmd)[2] > 60:
                link.q[5] = link.cmd[5]
        link.sleep = sleep
        code, out, text = self.cube('stack', link=link)
        self.assertEqual((code, out['failed_step']), (1, '들기'), text)
        self.assertLess(max(q[5] for q in link.published[-50:]), 0.0)            # nothing was opened

    def test_the_arm_that_does_not_come_down_does_not_let_go(self):
        self.with_cup()
        link = self.scene(self.standing())
        slept = link.sleep

        def sleep(seconds):
            slept(seconds)
            if link.published and np.allclose(link.published[-1][5], LIMITS[tr.sk.JOINTS[-1]][0]) and hand(link.cmd)[0] > 230:
                link.q[1] = link.cmd[1] - 0.08
        link.sleep = sleep
        code, out, text = self.cube('stack', link=link)
        self.assertEqual(code, 4, text)
        self.assertLess(link.published[-1][5], 0.0)

    def test_the_picture_after(self):
        self.with_cup()
        for after, words in (([NEAR, FAR], '2개입니다'), ([], '눈으로'), ([(212, 60)], '쌓이지 않은')):
            with self.subTest(words=words):
                code, out, text = self.cube('stack', link=self.scene(self.standing(), after=after))
                self.assertEqual((code, out['done'][-1]['step']), (1, '집게 벌리기'), text)
                self.assertIn(words, text)
                self.assertNotIn('after', out)

    def test_config(self):
        good = {'clearance_mm': 3.0, 'hover_mm': 8, 'carry_mm': 30, 'step_mm': 10, 'speed': 0.05}
        self.assertEqual(tr.sk._stack_config(good)['carry_mm'], 30.0)
        for bad in ({**good, 'clearance_mm': 9}, {**good, 'carry_mm': 11}, {**good, 'speed': 0}, {**good, 'more': 1}):
            with self.assertRaises(tr.sk.SkillError):
                tr.sk._stack_config(bad)



if __name__ == '__main__':
    unittest.main()
