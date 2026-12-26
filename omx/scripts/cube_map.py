#!/usr/bin/env python3
"""Camera to arm map of one OMX-F follower, taught cube by cube (docs/plan R4b).

    teach [N]    with the leader on. At every spot: a photo of the top camera with the arm out of the way, then
                 the leader is put above the cube, beside it and closed on it. Reads only: nothing is published.
    fit          cube in the photo (u, v) -> commanded poses, and the error at every spot left out of the fit.
    pick         without the leader: photo, find the cube, compute the three poses, go through the same checks
                 and the same gate as replay. Lift and cup are the poses of ./omx teach. The cube is dropped by opening
                 the gripper a little over the cup (pick.release in configs/skill.yaml: taught = go to release).
                 --count N: N cubes one after the other, a new photo for each, never low over the others. Where the
                 open fingers would come close to the next cube, the hand is turned 90 deg (joint 5, Fit.turned).
                 --take N of them; --count rest goes on where that stopped. --turn: only this way (0, 90, -90).
                 --stacked 2: two cubes standing on each other, the upper one first (STACKED below).
                 --piles P: P piles of --high cubes, --take N of them; --piles rest goes on where that stopped.
                 Every pick compares the cup before and after: nothing changed in it stops the run.
    stack        the same start with two cubes on the mat: one is put on top of the other (docs/plan S1).

What is fitted is the COMMAND, as replay sends it: the sag under load is inside the taught values, so no true
hand height is needed. The cube always lies on the mat, so its centre in the picture fixes where it is.
Valid for this arm, this camera mount and one cube, inside the hull of the taught spots, with the cube turned
as it was when taught.

Files in --dir (outside git): <set>.cube.json, replaced or deleted spots in <set>.cube.history.jsonl,
pictures in <set>.cube/, one line per pick in <set>.pick.jsonl, per stack in <set>.stack.jsonl.
<set>.pick_result.json: what the last pick did and what is left (class Result), read by --piles rest and by callers.
"""
from __future__ import annotations

import argparse
import itertools
import json
import math
import os
import sys
import tempfile
import time

import cv2
import numpy as np

HERE = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, HERE)

import arm_ik  # noqa: E402
import arm_skill as sk  # noqa: E402
import teach_replay as tr  # noqa: E402

PHASES = ('above_cube', 'at_cube', 'grasp')
SPOTS = 9
MIN_SPOTS = 6
# The cube in the 640x480 picture (about 1 px per mm on the mat): 23 mm, seen as 24 to 30 px.
SIDE_PX = (20.0, 36.0)
SQUARE = 0.78           # shortest / longest side
FILL = 0.76             # outline area / its rectangle (rounded corners: 0.82 to 0.90)
CONTRAST = 2.0          # median grey inside / 80th percentile of the ring around it (cubes 3.1 or more)
THRESHOLDS = range(40, 221, 10)
MIN_HITS = 4            # thresholds at which the same square must appear
FRAMES, PHOTO_WAIT_S = 5, 3.0
CAMERA_MOVED_PX = 3.0
ANGLE_TEACH_DEG, ANGLE_PICK_DEG = 10.0, 15.0
HULL_MARGIN_PX = 3.0
LOW_MARGIN_MM = 3.0     # a computed command may be this much lower than the lowest taught one
JOINT_MARGIN_RAD = 0.2  # and this far outside the range of the taught joint values
ODD_MM = 6.0            # a spot worse than this and 2.5 times the median is pointed out
AT_CLEAR_RAD = 0.05
CUP_NEAR_PX = 60.0      # the cup's mouth in the picture is this close to where the taught above_cup falls on the mat
CUP_R_PX = (40, 70)     # its radius (2026-12-26: 54)
CUP_SCORE = 0.8         # likeness of the ring; 0.93 or more in every picture of 2026-12-26 with the cup in it
CUP_MOUTH_MM = 90.0
MAX_COUNT, MAX_PILES = 6, 3
# A cube fell into the cup: pixels within CUP_IN_PX of the middle of its mouth that differ by more than CUP_GREY.
# 2026-12-26: five cubes that landed changed 684 to 1072 of them, the same cup in two photos of one run 0, turned or
# moved by hand between runs up to 170. Between the two limits: told and recorded only.
CUP_IN_PX, CUP_GREY, CUP_SAME, CUP_CHANGED = 40, 40, 60, 350
PILE_MOVED_MM, TAKEN_MOVED_MM = 5.0, 8.0    # a pile may be this far from where it was; the one just taken from (rough height)
CUBE_MM = 23.0
BESIDE_MM, OVER_MM = 8.0, 10.0  # the hand keeps this much sideways from another cube, or passes this much over its top
MOVE_CM = 15             # how far a cube is tried elsewhere for the advice
ADVICE_S = 20.0          # and how long
TURNS = (0, 90, -90)     # ways to take a cube, degrees of joint 5 from the taught one, which comes first
TURN_TILT_DEG = (0, 2, 4)   # the turned hand from straight down: 1 deg puts one open finger 1.7 mm lower than the other
# Outline of the real fingers (meshes follower_07, follower_08 and the silicone tip): x along the finger from the
# gripper axis, y from, y to, half width z, mm in link6 (y mirrored in link7). The capsules of model.py are
# 23 mm thick there, far too loose between two cubes.
_FINGER = np.array([(x, y, z, 1000.0) for x, y0, y1, h in (
    (0, -10, 10.1, 21.3), (10, -5.9, 10.1, 20), (20, -2.2, 9.9, 19.8), (30, -0.3, 9.4, 18.5), (40, -0.2, 7.8, 15.8),
    (50, -5.7, 5.1, 13), (60, -9.1, 1.3, 10.3), (sk.FINGER_LENGTH_MM, -9.2, 1.1, 9.3))
    for y in np.linspace(y0, y1, 3) for z in np.linspace(-h, h, 5)]) / 1000.0
# The wrist camera, on the side away from the base: read off a side photo (2026-12-26), to some mm. mm in link5.
_WRIST_CAMERA = np.array([(x, y, z, 1000.0) for x in (30, 62) for y in (-20, 0, 20) for z in (30, 50, 70)]) / 1000.0
# STACKED: the top of a stack is CUBE_MM nearer to the camera, so it is seen further out from the point straight below
# the camera. Both values are rough (2026-12-26): the mouth of the cup is seen 22 px above its bottom, and the lower
# cube looks out about 6 px from under the upper one at (159, 270). 500 to 1000 mm give 6.5 to 3.3 px there.
CAMERA_ABOVE_MM, CAMERA_FOOT_PX = 700.0, (300.0, 288.0)
STRAIGHT_UP_MM = 30.0    # the upper cube is lifted this much before the hand turns away
TURNED_UP_MM = CUBE_MM + OVER_MM + 2.0   # and one taken with the hand turned: over the others before joint 5 goes back
MAX_CUP_TILT_DEG = 10.0  # the hand may be tilted this much from the taught above_cup to get to the moved one


class CubeError(sk.SkillError):
    """A refusal of this file, with its own words (sk.REASONS stays as it is)."""

    def __init__(self, detail: str, extra: dict | None = None):
        Exception.__init__(self, detail)
        self.code, self.detail, self.exit_code, self.extra = 'cube', detail, sk.EXIT_REFUSED, dict(extra or {})


# ---------------------------------------------------------------- the picture

def grey(image):
    return image if image.ndim == 2 else cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)


def turn(a, b=0.0):
    """a - b of two directions of a square, degrees in [-45, 45)."""
    return (a - b + 45.0) % 90.0 - 45.0


def mean_turn(angles) -> float:
    z = np.exp(4j * np.radians(np.asarray(angles, float))).sum()
    return turn(math.degrees(np.angle(z)) / 4.0)


def find_cubes(image) -> list[dict]:
    """Bright squares of the cube's size on a dark ground, [{'u', 'v', 'angle', 'side', 'score'}], best first.

    By grey value, size and shape at many thresholds, not by colour (the picture is green). The outline at
    the lowest thresholds is the whole cube; the higher ones only see the reflection in its top. Glints of the
    cup fail on shape, or on the ring around them, which is not dark. score: 0 to 1, share of thresholds."""
    g = grey(image)
    hits = []
    for level in THRESHOLDS:
        outlines, _ = cv2.findContours((g > level).astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
        for c in outlines:
            (u, v), (w, h), angle = cv2.minAreaRect(c)
            w, h = w + 1.0, h + 1.0
            if not (min(w, h) >= SIDE_PX[0] and max(w, h) <= SIDE_PX[1] and min(w, h) >= SQUARE * max(w, h)):
                continue
            mask = np.zeros((81, 81), np.uint8)
            x0, y0 = int(u) - 40, int(v) - 40
            cv2.drawContours(mask, [c], -1, 1, -1, offset=(-x0, -y0))
            if mask.sum() < FILL * w * h:
                continue
            patch = cv2.copyMakeBorder(g, 81, 81, 81, 81, cv2.BORDER_REPLICATE)[y0 + 81:y0 + 162, x0 + 81:x0 + 162]

            def grown(n):
                return cv2.dilate(mask, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (n, n)))
            ring = (grown(17) - grown(7)) > 0
            if np.median(patch[mask > 0]) < CONTRAST * max(10.0, np.percentile(patch[ring], 80)):
                continue
            hits.append((u, v, angle, math.sqrt(w * h)))
    groups: list[list] = []
    for hit in hits:
        for group in groups:
            if math.hypot(hit[0] - group[0][0], hit[1] - group[0][1]) < SIDE_PX[0] / 2:
                group.append(hit)
                break
        else:
            groups.append([hit])
    out = []
    for group in groups:
        if len(group) < MIN_HITS:
            continue
        outer = np.array(group[:5])
        out.append({'u': round(float(np.median(outer[:, 0])), 2), 'v': round(float(np.median(outer[:, 1])), 2),
                    'angle': round(mean_turn(outer[:, 2]), 1), 'side': round(float(np.median(outer[:, 3])), 1),
                    'score': round(min(1.0, len(group) / 6.0), 2)})
    return sorted(out, key=lambda c: -c['score'])


def draw(image, cubes, hull=None):
    out = image.copy() if image.ndim == 3 else cv2.cvtColor(image, cv2.COLOR_GRAY2BGR)
    if hull is not None:
        cv2.polylines(out, [np.round(hull).astype(np.int32).reshape(-1, 1, 2)], True, (255, 160, 0), 1)
    for c in cubes:
        box = cv2.boxPoints(((c['u'], c['v']), (c['side'], c['side']), c['angle']))
        cv2.polylines(out, [np.round(box).astype(np.int32)], True, (0, 0, 255), 1)
        cv2.putText(out, f'{c["u"]:.0f},{c["v"]:.0f} {c["angle"]:+.0f}deg', (int(c['u']) - 40, int(c['v']) - 24),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 255), 1)
    return out


def camera_shift(reference, image) -> tuple[float | None, int]:
    """(median shift px of what stands still, patches compared). None when too little of it is recognised.

    Corners of the reference picture are looked for up to 15 px around where they were. What was moved
    (arm, cube, cup) no longer matches or is outvoted by the bases and the edges of the mat."""
    a, b = grey(reference), grey(image)
    if a.shape != b.shape:
        return None, 0
    r, m = 16, 15
    edge = np.zeros_like(a)
    edge[r + m:-r - m, r + m:-r - m] = 1
    corners = cv2.goodFeaturesToTrack(a, 80, 0.02, 20, mask=edge)
    shifts = []
    for x, y in np.empty((0, 2)) if corners is None else corners.reshape(-1, 2).astype(int):
        window = b[y - r - m:y + r + m + 1, x - r - m:x + r + m + 1]
        _, best, _, at = cv2.minMaxLoc(cv2.matchTemplate(window, a[y - r:y + r + 1, x - r:x + r + 1],
                                                         cv2.TM_CCOEFF_NORMED))
        if best > 0.85:
            shifts.append((at[0] - m, at[1] - m))
    if len(shifts) < 6:
        return None, len(shifts)
    return round(float(np.hypot(*np.median(shifts, axis=0))), 1), len(shifts)


def photo(link, camera) -> np.ndarray:
    """Median of FRAMES pictures received from now on."""
    t0 = seen = link.now()
    frames = []
    while len(frames) < FRAMES:
        with link.lock:
            frame = link.frames.get(camera)
        if frame is not None and frame[0] > seen:
            seen = frame[0]
            image = cv2.imdecode(np.frombuffer(frame[2], np.uint8), cv2.IMREAD_COLOR)
            if image is not None and (not frames or image.shape == frames[0].shape):
                frames.append(image)
        if link.now() - t0 > PHOTO_WAIT_S:
            raise sk.SkillError('no_image', f'{camera}: {PHOTO_WAIT_S:.0f} s 동안 {len(frames)}장. ./omx status 의 카메라 수를 보세요')
        link.sleep(0.02)
    return np.median(np.stack(frames), axis=0).astype(np.uint8)


def one_cube(image) -> dict:
    cubes = find_cubes(image)
    if len(cubes) != 1:
        where = ', '.join(f'({c["u"]:.0f}, {c["v"]:.0f})' for c in cubes)
        raise CubeError('사진에서 큐브를 찾지 못했습니다. 팔이나 손이 가리지 않는지 보세요' if not cubes else
                        f'큐브로 보이는 것이 {len(cubes)}개입니다: {where}. 하나만 남기세요')
    return cubes[0]


# ---------------------------------------------------------------- the file

class Store:
    def __init__(self, folder, set_name):
        self.folder, self.set = folder, set_name
        self.path = os.path.join(folder, f'{set_name}.cube.json')
        self.pictures = os.path.join(folder, f'{set_name}.cube')
        self.clear, self.spots = None, {}
        try:
            with open(self.path, encoding='utf-8') as f:
                data = json.load(f)
        except FileNotFoundError:
            return
        except (OSError, ValueError) as exc:
            raise sk.SkillError('config', f'{self.path}: {exc}') from None
        try:
            if data['set'] != set_name or data['joints'] != list(sk.JOINTS):
                raise ValueError('다른 세트의 파일')
            self.spots = {int(n): s for n, s in data['spots'].items()}
            self.clear = data['clear']
            for p in [s[k] for s in self.spots.values() for k in PHASES] + ([self.clear] if self.clear else []):
                if sk._saved_poses(p) is None:
                    raise ValueError('자세 값')
            for s in self.spots.values():
                if not all(math.isfinite(float(s['cube'][k])) for k in ('u', 'v', 'angle')):
                    raise ValueError('큐브 위치')
        except (KeyError, TypeError, ValueError, AttributeError) as exc:
            raise sk.SkillError('config', f'{self.path} 의 값이 깨졌습니다: {exc}') from None

    def write(self):
        os.makedirs(self.folder, exist_ok=True)
        with open(self.path + '.tmp', 'w', encoding='utf-8') as f:
            json.dump({'set': self.set, 'joints': list(sk.JOINTS), 'clear': self.clear,
                       'spots': {str(n): self.spots[n] for n in sorted(self.spots)}}, f, ensure_ascii=False, indent=1)
        os.replace(self.path + '.tmp', self.path)

    def backup(self, n):
        if n in self.spots:
            with open(os.path.join(self.folder, f'{self.set}.cube.history.jsonl'), 'a', encoding='utf-8') as f:
                f.write(json.dumps({'spot': n, **self.spots[n]}, ensure_ascii=False) + '\n')

    def picture(self, name, image) -> str:
        os.makedirs(self.pictures, exist_ok=True)
        path = os.path.join(self.pictures, name)
        if not cv2.imwrite(path, image, [cv2.IMWRITE_JPEG_QUALITY, 95]):
            raise sk.SkillError('config', f'{path} 를 쓰지 못했습니다')
        return path

    def reference(self):
        return cv2.imread(os.path.join(self.pictures, 'reference.jpg'))


def check_camera(store, image, say) -> None:
    reference = store.reference()
    if reference is None:
        return
    shift, n = camera_shift(reference, image)
    if shift is None:
        say(f'  주의: 카메라가 움직였는지 알 수 없습니다(알아본 곳 {n}개). 조명이나 가림을 보세요.')
    elif shift > CAMERA_MOVED_PX:
        raise CubeError(f'카메라나 매트가 움직인 것 같습니다: 기준 사진과 {shift:.1f} px 차이. 되돌리거나, 처음부터 다시 가르치세요(./omx cube teach --delete all)')


# ---------------------------------------------------------------- teach

def taught_pose(link, name, before, limits, cfg, say) -> dict | None:
    """One pose of the leader, or None (said why) when it has to be done again."""
    try:
        entry = tr.capture(link, cfg)
    except sk.SkillError as exc:
        if exc.code != 'moving':
            raise
        say(f'  움직이고 있어 저장하지 않았습니다({exc.detail}). 멈춘 채 다시 Enter.')
        return None
    problems = tr.pose_problems(entry['command'], limits, cfg)
    if name == 'at_cube' and arm_ik.fk(entry['command'])['tcp_mm'][2] \
            > arm_ik.fk(before['above_cube']['command'])['tcp_mm'][2] - 15.0:
        problems.append('큐브 위 자세보다 충분히 낮지 않습니다. 큐브 옆까지 내리세요')
    if name == 'grasp' and entry['command'][-1] > before['at_cube']['command'][-1] - 0.1:
        problems.append('집게가 큐브 옆 자세만큼 벌어져 있습니다. 리더 집게를 꼭 쥐세요')
    for p in problems:
        say(f'  !! 저장하지 않았습니다: {p}')
    if problems:
        return None
    if name == 'grasp':
        for note in tr.pose_notes(name, entry, before, limits, cfg):
            if '쥐었는지' in note:
                say(f'  - {note}')
    return entry


def teach_spot(link, term, store, n, camera, limits, max_step, cfg) -> str:
    """'ok', 'skip' or 'quit'. The spot is written only when all of it is there."""
    say, watch = term.say, tr.Joint4Watch(link, cfg, term.say)
    say(f'\n===== 자리 {n} =====')
    say(f'[{n}-사진] 큐브 하나를 자리 {n}에 놓고, 팔을 큐브와 카메라 사이에서 비키세요. 손도 치우고 Enter')
    if n == 1 or store.clear is None:
        say('  (지금 팔 자세가 cube pick 의 대기 자세가 됩니다. 큐브 놓을 곳들을 가리지 않고, 컵에서 떨어지고 컵보다 높은 곳으로)')
    spot: dict = {}
    clear = image = None
    step = 0
    while step <= len(PHASES):
        line = term.wait_line(watch)
        if line is None or line == 'q':
            return 'quit'
        if line == 's':
            return 'skip'
        if line == 'b':
            step = max(0, step - 1)
        elif line:
            say('  Enter = 저장, b = 앞 단계, s = 이 자리 건너뜀, q = 그만')
        elif step == 0:
            try:
                image = photo(link, camera)
                if store.spots and set(store.spots) != {n}:
                    check_camera(store, image, say)
                cube = one_cube(image)
            except CubeError as exc:
                if image is not None:
                    path = store.picture('failed.jpg', draw(image, find_cubes(image)))
                    say(f'  !! {exc}. 고치고 다시 Enter (사진 {os.path.basename(path)})')
                continue
            if n == 1 or store.clear is None:
                clear = taught_pose(link, 'clear', {}, limits, cfg, say)
                if clear is None:
                    continue
            others = {k: s['cube'] for k, s in store.spots.items() if k != n}
            say(f'  큐브 ({cube["u"]:.0f}, {cube["v"]:.0f}), 기울기 {cube["angle"]:+.0f}°, 확신 {cube["score"]:.2f}')
            if others:
                off = turn(cube['angle'], mean_turn([c['angle'] for c in others.values()]))
                if abs(off) > ANGLE_TEACH_DEG:
                    say(f'  !! 큐브가 앞 자리들보다 {off:+.0f}° 돌아가 있습니다. 같은 방향으로 놓고 다시 Enter')
                    continue
                near = [k for k, c in others.items() if math.hypot(c['u'] - cube['u'], c['v'] - cube['v']) < 20.0]
                if near:
                    say(f'  주의: 자리 {near[0]} 와 거의 같은 곳입니다. 더 떨어뜨리려면 옮기고 b Enter, Enter')
            spot['cube'] = cube
            step = 1
        else:
            name = PHASES[step - 1]
            entry = taught_pose(link, name, spot, limits, cfg, say)
            if entry is None:
                continue
            spot[name] = entry
            step += 1
        if step == 0:
            say(f'[{n}-사진] 팔을 비키고 Enter')
        elif step <= len(PHASES):
            say(f'[{n}-{step}/3] {tr.GUIDE[PHASES[step - 1]]}. 큐브는 옮기지 말고, 멈춘 채 Enter')
    first = not store.spots or set(store.spots) == {n}
    store.backup(n)
    store.picture(f'spot_{n:02d}.jpg', image)
    store.picture(f'spot_{n:02d}_found.jpg', draw(image, [spot['cube']]))
    if first:
        store.picture('reference.jpg', image)
    if clear is not None:
        store.clear = clear
    store.spots[n] = {**spot, 'time': time.strftime('%Y-%m-%d %H:%M:%S')}
    store.write()
    say(f'  자리 {n} 저장. 지금까지 {len(store.spots)}곳: {", ".join(map(str, sorted(store.spots)))}')
    problems = path_problems(store, tr.load_poses(store.folder, store.set), limits, max_step, cfg)
    say_paths({k: v for k, v in problems.items() if k == n or (k == 'folded' and clear is not None)}, say)
    return 'ok'


def teach(args, link, term, store, limits, max_step, cfg) -> bool:
    term.say('자리마다 사진 1번, 자세 3번입니다. Enter = 저장, b Enter = 앞 단계, s Enter = 이 자리 건너뜀, q Enter = 그만')
    term.say('큐브는 모든 자리에서 같은 방향(매트 줄무늬와 나란히)으로 놓으세요. 바깥 자리들이 집을 수 있는 범위를 정합니다.')
    term.say('리더로 편하게 닿는 곳에, 컵 가운데에서 14 cm 넘게 떨어뜨려 앞뒤·좌우로 펼쳐 놓으세요(3줄 x 3칸).')
    todo = [args.spot] if args.spot else [n for n in range(1, args.spots + 1) if n not in store.spots]
    if not todo:
        term.say(f'자리 1~{args.spots} 가 모두 있습니다. 하나만 다시: ./omx cube teach <번호>')
    done = True
    for n in todo:
        result = teach_spot(link, term, store, n, args.camera, limits, max_step, cfg)
        if result == 'quit':
            done = False
            break
        done = done and result == 'ok'
    term.say(f'\n저장된 자리 {len(store.spots)}곳. ' + ('다음: ./omx cube fit' if len(store.spots) >= MIN_SPOTS else
                                                 f'적어도 {MIN_SPOTS}곳, 보통 {SPOTS}곳이 필요합니다. 이어서: ./omx cube teach'))
    return done


# ---------------------------------------------------------------- fit

KINDS = {   # name -> (text, needed spots); in order of preference
    'cart': ('좌표 1차식 + 역기구학', 4),
    'joint': ('관절 1차식', 4),
    'cart2': ('좌표 2차식 + 역기구학', 8),
    'joint2': ('관절 2차식', 8),
}


def basis(uv, quadratic=False) -> np.ndarray:
    u, v = ((np.atleast_2d(np.asarray(uv, float)) - (320.0, 240.0)) / 100.0).T
    return np.stack([np.ones_like(u), u, v] + ([u * u, u * v, v * v] if quadratic else []), axis=1)


def hand_yaw(q) -> float:
    """Direction of the finger axis on the mat, degrees modulo 90 (that of a cube between the fingers)."""
    x, y, _ = arm_ik.fk(q)['finger_axis']
    return math.degrees(math.atan2(y, x))


def finger_low(q) -> float:
    """z mm of the lowest point of the outline of the fingers."""
    t = arm_ik.model.frames(arm_ik._BASE_T, [q])[0]
    return 1000.0 * min(float((t[k, 2] @ (_FINGER * (1, side, 1, 1)).T).min()) for k, side in ((6, 1), (7, -1)))


class Fit:
    """(u, v) -> the three poses, from taught spots. A pose is {'command': 6, 'measured': 6} as a taught one."""

    def __init__(self, spots, kind):
        self.kind = kind
        self.uv = np.array([[s['cube']['u'], s['cube']['v']] for s in spots])
        self.quadratic = kind.endswith('2')
        line, curve = basis(self.uv), basis(self.uv, self.quadratic)

        def solve(a, b):
            return np.linalg.lstsq(a, b, rcond=None)[0]
        self.phase = {}
        for name in PHASES:
            q = np.array([s[name]['command'] for s in spots])
            m = np.array([s[name]['measured'] for s in spots])
            arm = q[:, :sk.ARM_N]
            f = {'sag': solve(line, m[:, :sk.ARM_N] - arm), 'grip': (float(np.median(q[:, -1])), float(np.median(m[:, -1]))),
                 'low': arm.min(axis=0), 'high': arm.max(axis=0), 'q': solve(curve, arm)}
            xyz = np.array([arm_ik.fk(a)['tcp_mm'] for a in arm])
            f['z_min'] = float(xyz[:, 2].min())
            f['xy'], f['z'] = solve(curve, xyz[:, :2]), solve(line, xyz[:, 2])
            f['pitch'] = solve(line, arm[:, 1:4].sum(axis=1))
            # The cube lies the same way everywhere: the hand keeps its direction on the mat, so joint 5
            # follows joint 1.
            f['turn'] = float(np.mean(arm[:, 4] - arm[:, 0]))
            self.phase[name] = f

    def command(self, name, uv) -> np.ndarray:
        """joint1..joint5. IKError when the point cannot be reached."""
        f = self.phase[name]
        line, curve = basis(uv)[0], basis(uv, self.quadratic)[0]
        q = curve @ f['q']
        if self.kind.startswith('joint'):
            return q
        (x, y), z, pitch = curve @ f['xy'], line @ f['z'], line @ f['pitch']
        roll = math.atan2(y, x) + f['turn']
        for _ in range(3):              # joint 1 differs a little from the direction of the point
            options = [np.array(s) for s, _ in arm_ik._arm_solutions(x / 1e3, y / 1e3, z / 1e3, pitch, roll)]
            out = min(options, key=lambda s: np.abs(s[1:4] - q[1:4]).max())
            roll = out[0] + f['turn']
        return out

    def guard(self, name, q, turned=0):
        """CubeError when a computed command is further from the taught ones than a fit can be trusted."""
        f = self.phase[name]
        z = arm_ik.fk(q)['tcp_mm'][2]
        if z < f['z_min'] - LOW_MARGIN_MM * (3.0 if name == 'above_cube' else 1.0):
            raise CubeError(f'{name}: 계산한 높이가 가르친 가장 낮은 높이보다 {f["z_min"] - z:.1f} mm 낮습니다')
        q = np.subtract(q, (0.0, 0.0, 0.0, 0.0, math.radians(turned)))
        over = np.maximum(f['low'] - q, q - f['high'])
        if over.max() > JOINT_MARGIN_RAD:
            raise CubeError(f'{name}: 계산한 {sk.JOINTS[int(over.argmax())]} 이 가르친 범위를 {over.max():.2f} rad 벗어납니다')

    def turned(self, poses, degrees) -> dict:
        """The three poses with joint 5 turned: the grip point of grasp in all of them, the hand straight down.

        The taught hand leans 10 to 23 deg away from the arm. As the fingers open across that it does not matter;
        turned they open along it, and one would stand up to 40 mm lower than the other. The lowest finger point
        stays at its height. The fingers go down and close without moving on the mat (the taught hand slid up
        to 15 mm outwards while closing, which would now push the cube)."""
        x, y, _ = arm_ik.fk(poses['grasp']['command'])['tcp_mm']
        why = None
        for tilt in TURN_TILT_DEG:
            out = {}
            try:
                for name in PHASES:
                    old, grip = np.array(poses[name]['command'][:sk.ARM_N]), poses[name]['command'][-1]
                    sag = np.subtract(poses[name]['measured'][:sk.ARM_N], old)
                    pitch, roll = math.pi / 2 - sag[1:4].sum() - math.radians(tilt), old[4] + math.radians(degrees)
                    z, low, yaw = arm_ik.fk(old)['tcp_mm'][2], finger_low([*old, grip]), hand_yaw(old)
                    for _ in range(4):
                        found = arm_ik._arm_solutions(x / 1e3, y / 1e3, z / 1e3, pitch, roll)
                        q = min((np.array(q) for q, _ in found), key=lambda q: np.abs(q[1:4] - old[1:4]).max())
                        roll += math.radians(turn(hand_yaw(q), yaw))
                        z += low - finger_low([*q, grip])
                    self.guard(name, q, degrees)
                    out[name] = {'command': [*map(float, q), grip], 'measured': [*map(float, q + sag), poses[name]['measured'][-1]]}
                return out
            except (CubeError, arm_ik.IKError) as exc:
                why = why or exc
        raise CubeError(f'집게를 {degrees:+d}° 돌린 자세: {why}')

    def poses(self, uv, turned=0) -> dict:
        out = {}
        for name in PHASES:
            f = self.phase[name]
            try:
                q = self.command(name, uv)
            except arm_ik.IKError as exc:
                raise CubeError(f'{name}: {exc}') from None
            self.guard(name, q)
            measured = q + basis(uv)[0] @ f['sag']
            out[name] = {'command': [*map(float, q), f['grip'][0]], 'measured': [*map(float, measured), f['grip'][1]]}
        return self.turned(out, turned) if turned else out


def left_out_errors(spots, kind) -> np.ndarray:
    """(N, 3 phases, 3): each spot from the others: sideways mm, height mm, joint 5 degrees."""
    out = np.full((len(spots), len(PHASES), 3), np.inf)
    for i, spot in enumerate(spots):
        fit = Fit(spots[:i] + spots[i + 1:], kind)
        for j, name in enumerate(PHASES):
            try:
                q = fit.command(name, (spot['cube']['u'], spot['cube']['v']))
            except arm_ik.IKError:
                continue
            true = spot[name]['command']
            d = np.subtract(arm_ik.fk(q)['tcp_mm'], arm_ik.fk(true)['tcp_mm'])
            out[i, j] = math.hypot(d[0], d[1]), d[2], math.degrees(q[4] - true[4])
    return out


def choose_fit(spots) -> tuple[str, dict]:
    """(kind, {kind: errors}). A later kind must be 15 % better than the one before it: fewer numbers fit less noise."""
    errors = {k: left_out_errors(spots, k) for k, (_, need) in KINDS.items() if len(spots) >= need}
    best = None
    for k, e in errors.items():
        if best is None or typical(e) < 0.85 * typical(errors[best]):
            best = k
    return best, errors


def spot_errors(e) -> np.ndarray:
    """(N,) mm: the worse of beside and closed, sideways and height together."""
    return np.hypot(e[:, 1:, 0], e[:, 1:, 1]).max(axis=1)


def typical(e) -> float:
    return float(np.median(spot_errors(e)))


def hull_of(spots) -> np.ndarray:
    return cv2.convexHull(np.array([[s['cube']['u'], s['cube']['v']] for s in spots], np.float32)).reshape(-1, 2)


def usable_spots(store) -> list[dict]:
    spots = [store.spots[n] for n in sorted(store.spots)]
    if len(spots) < MIN_SPOTS:
        raise CubeError(f'가르친 자리가 {len(spots)}곳뿐입니다. 적어도 {MIN_SPOTS}곳. ./omx cube teach')
    if cv2.contourArea(hull_of(spots)) < 2500.0:
        raise CubeError('가르친 자리가 한 줄이거나 너무 모여 있습니다. 앞뒤와 좌우로 펼쳐 더 가르치세요')
    return spots


def report_fit(store, taught, limits, max_step, cfg, say, out) -> None:
    spots, numbers = usable_spots(store), sorted(store.spots)
    kind, errors = choose_fit(spots)
    say('한 자리씩 빼고 나머지로 맞춘 오차 (명령 자세 기준, 큐브 23 mm)')
    for k, e in errors.items():
        s = spot_errors(e)
        say(f'  {"*" if k == kind else " "} {KINDS[k][0]}: 중앙값 {np.median(s):.1f} mm, 최대 {s.max():.1f} mm')
    e, total = errors[kind], spot_errors(errors[kind])
    limit = max(ODD_MM, 2.5 * float(np.median(total)))
    hull = hull_of(spots)
    say(f'\n* 표시한 식을 씁니다.\n{"자리":>3} {"(u, v)":>12} {"기울기":>5} {"옆":>6} {"쥠":>6} {"높이":>6} {"손목":>6}   (옆·쥠 = 수평 mm)')
    odd = []
    for n, s, err, worst in zip(numbers, spots, e, total):
        c = s['cube']
        outer = np.hypot(*(hull - (c['u'], c['v'])).T).min() < 0.5
        flag = '  <- 튀는 자리' if worst > limit else ''
        if flag:
            odd.append(n)
        say(f'{n:>4} {c["u"]:>6.0f},{c["v"]:>5.0f} {c["angle"]:>+6.0f}° {err[1][0]:>6.1f} {err[2][0]:>6.1f} {err[2][1]:>+6.1f} '
            f'{err[2][2]:>+6.1f}°{"  (바깥)" if outer else ""}{flag}')
    say('바깥 자리는 빼면 범위 밖을 어림하게 되어 오차가 실제보다 크게 나옵니다.')
    if odd:
        worst = numbers[int(total.argmax())]
        say(f'튀는 자리: {", ".join(map(str, odd))}. 가장 큰 {worst} 부터 다시: ./omx cube teach {worst} (지우기: ./omx cube teach --delete {worst})')
    out.update(kind=kind, median_mm=round(float(np.median(total)), 2), max_mm=round(float(total.max()), 2), odd=odd,
               spots={str(n): round(float(t), 2) for n, t in zip(numbers, total)})
    taught = move_above_cup(taught, limits, cfg, say, out)
    problems = path_problems(store, taught, limits, max_step, cfg)
    say_paths(problems, say)
    out['paths'] = {str(n): why for n, why in problems.items()}
    missing = [n for n in ('lift', 'above_cup', 'release') if n not in taught]
    if missing:
        say(f'!! {", ".join(missing)} 가 없습니다. cube pick 전에 ./omx teach 로 저장하세요')
    say(f'다음: 팔로워를 받치고 ./omx stop → ./omx start {store.set} --no-leader --no-ui → ./omx cube pick --dry-run')


# ---------------------------------------------------------------- the cup

class Cup:
    """The cup's mouth, a bright ring, in the photo of the spot taught last, looked for in later photos.

    Only the ring is compared: what lies in the cup does not matter. ring None: no cup in that photo."""

    def __init__(self, store, spots, taught):
        self.ring = None
        n = max(store.spots, key=lambda k: (store.spots[k].get('time', ''), k))
        self.name = f'spot_{n:02d}.jpg'
        image = cv2.imread(os.path.join(store.pictures, self.name))
        if image is None:
            return
        # Where the hand over the cup falls on the mat, by the spots. Rough: outside of them, and the mouth is higher.
        hands = np.array([[*arm_ik.fk(s['grasp']['measured'])['tcp_mm'][:2], 1.0] for s in spots])
        uv = np.array([[s['cube']['u'], s['cube']['v']] for s in spots])
        near = np.array([*arm_ik.fk(taught['above_cup']['measured'])['tcp_mm'][:2], 1.0]) \
            @ np.linalg.lstsq(hands, uv, rcond=None)[0]
        circles = cv2.HoughCircles(cv2.GaussianBlur(grey(image), (0, 0), 1.5), cv2.HOUGH_GRADIENT, 1, 20, param1=80,
                                   param2=20, minRadius=CUP_R_PX[0], maxRadius=CUP_R_PX[1])
        circles = [] if circles is None else [c for c in circles.reshape(-1, circles.shape[-1])[:, :3]
                                              if math.hypot(c[0] - near[0], c[1] - near[1]) < CUP_NEAR_PX]
        if not circles:
            return
        u, v, r = circles[0]                       # the strongest
        half, self.at = int(r) + 10, (int(round(u)), int(round(v)))
        x, y = self.at[0] - half, self.at[1] - half
        ring = grey(image)[max(y, 0):y + 2 * half + 1, max(x, 0):x + 2 * half + 1]
        if ring.shape != (2 * half + 1, 2 * half + 1):
            return
        far = np.hypot(*np.mgrid[-half:half + 1, -half:half + 1])
        self.ring, self.corner, self.r = ring, (x, y), float(r)
        self.mask = ((far > r - 6) & (far < r + 7)).astype(np.uint8)

    def shift(self, image) -> list[int] | None:
        """[right, down] px from the taught photo; None when no cup is recognised."""
        if self.ring is None:
            return None
        like = cv2.matchTemplate(grey(image), self.ring, cv2.TM_CCOEFF_NORMED, mask=self.mask)
        _, best, _, at = cv2.minMaxLoc(np.where(np.isfinite(like) & (like <= 1.001), like, -1.0))
        return [at[0] - self.corner[0], at[1] - self.corner[1]] if best >= CUP_SCORE else None

    def changed(self, before, after) -> int | None:
        """Pixels inside the mouth that differ, at the best of small shifts; None when the cup is not found in both."""
        shifts, reach = [self.shift(i) for i in (before, after)], CUP_IN_PX + 6
        if None in shifts:
            return None
        parts = []
        for image, (right, down) in zip((before, after), shifts):
            u, v = self.at[0] + right, self.at[1] + down
            part = grey(image)[max(v - reach, 0):v + reach + 1, max(u - reach, 0):u + reach + 1]
            if part.shape != (2 * reach + 1,) * 2:
                return None
            parts.append(cv2.GaussianBlur(part, (0, 0), 1.2).astype(np.float32))
        n = 2 * reach + 1
        inside = np.hypot(*np.mgrid[-reach + 2:reach - 1, -reach + 2:reach - 1]) <= CUP_IN_PX
        old = parts[0][2:-2, 2:-2]
        return min(int((np.abs(parts[1][2 + y:n - 2 + y, 2 + x:n - 2 + x] - old)[inside] > CUP_GREY).sum())
                   for y in range(-2, 3) for x in range(-2, 3))

    def outside(self, image, cubes) -> list[dict]:
        """The cubes that do not lie in the cup (its taught place when it is not recognised now)."""
        if self.ring is None:
            return cubes
        right, down = self.shift(image) or (0, 0)
        return [c for c in cubes if math.hypot(c['u'] - self.at[0] - right, c['v'] - self.at[1] - down) > self.r]

    def way(self, right, down) -> str:
        parts = [f'{a if d > 0 else b} {abs(d)} px' for d, a, b in ((right, '오른쪽', '왼쪽'), (down, '아래', '위')) if d]
        return f'{", ".join(parts) or "0 px"}(약 {math.hypot(right, down) * CUP_MOUTH_MM / 2 / self.r:.0f} mm)'

    def check(self, image, limit, say, last=True) -> list[int] | None:
        """The shift, told. Refuses a cup that is off by more than limit. last: nothing is said later if not found."""
        moved = self.shift(image)
        if moved is None:
            if last:
                say(f'  주의: 컵 자리를 확인하지 못했습니다({self.name if self.ring is None else "지금 사진"}에서 컵을 못 찾음). 컵이 가르친 자리에 있는지 눈으로 보세요.')
        elif math.hypot(*moved) > limit:
            raise CubeError(f'컵이 가르칠 때보다 사진에서 {self.way(*moved)} 벗어나 있습니다(허용 {limit:g} px). '
                            f'컵을 사진 기준 {self.way(-moved[0], -moved[1])} 옮기세요(기준 사진 {self.name})', {'cup_px': moved})
        elif last:
            say(f'  컵: 가르칠 때와 차이 {self.way(*moved)}')
        return moved


# ---------------------------------------------------------------- pick

def locate(cube, spots, say, fit=None) -> dict:
    """The three poses for a cube found, the hand turned by cube['turn']. Refuses one outside the taught spots, or turned."""
    outside = -cv2.pointPolygonTest(hull_of(spots).reshape(-1, 1, 2), (cube['u'], cube['v']), True)
    if outside > HULL_MARGIN_PX:
        raise CubeError(f'큐브 ({cube["u"]:.0f}, {cube["v"]:.0f})가 가르친 범위 밖으로 {outside:.0f} px 나가 있습니다. 안쪽으로 옮기세요')
    off = turn(cube['angle'], mean_turn([s['cube']['angle'] for s in spots]))
    if abs(off) > ANGLE_PICK_DEG:
        raise CubeError(f'큐브가 가르칠 때보다 {off:+.0f}° 돌아가 있습니다(허용 {ANGLE_PICK_DEG:.0f}°). 매트 줄무늬와 나란히 놓으세요')
    fit, turned = fit or Fit(spots, choose_fit(spots)[0]), cube.get('turn', 0)
    say(f'  큐브 ({cube["u"]:.0f}, {cube["v"]:.0f}), 기울기 차이 {off:+.0f}°, 확신 {cube["score"]:.2f}. {KINDS[fit.kind][0]}. 집게 방향 {turned:+d}°')
    return fit.poses((cube['u'], cube['v']), turned)


def move_above_cup(taught, limits, cfg, say, out) -> dict:
    """taught with above_cup moved by pick.above_cup_offset_mm (base frame). The file is not touched.

    Joint 5 stays; the pitch stays too, or changes by the fewest 0.1 deg that keep the command inside the joint
    limits and joint4_max_rad. The measured values, for the arrival check, move by the same joint changes: the
    sag is taken as that of the taught pose. The cup checks (cup_of, plan_replay) follow the moved pose."""
    offset = cfg['pick']['above_cup_offset_mm']
    if not any(offset) or 'above_cup' not in taught:
        return taught
    pose = taught['above_cup']
    old = pose['command'][:sk.ARM_N]
    goal = [(a + b) / 1000.0 for a, b in zip(arm_ik.fk(old)['tcp_mm'], offset)]
    why = ['닿지 않는 자리입니다']
    for tilt in sorted((k / 10.0 for k in range(-round(MAX_CUP_TILT_DEG * 10), round(MAX_CUP_TILT_DEG * 10) + 1)), key=abs):
        try:
            # The pitch as the sum of the joints: fk's is folded at 90 deg.
            found = arm_ik._arm_solutions(*goal, sum(old[1:4]) + math.radians(tilt), old[4])
        except arm_ik.IKError:
            continue
        new = min((q for q, _ in found), key=lambda q: max(abs(a - b) for a, b in zip(q, old)))
        problems = tr.pose_problems([*new, pose['command'][-1]], limits, cfg)
        if not problems:
            break
        if tilt == 0.0:
            why = problems
    else:
        raise CubeError(f'above_cup 을 {offset} mm 옮긴 자세를 손을 {MAX_CUP_TILT_DEG:g}° 까지 기울여도 만들 수 없습니다'
                        f'(그대로일 때: {"; ".join(why)}). pick.above_cup_offset_mm 를 줄이세요')
    say(f'  above_cup 을 가르친 자리에서 x {offset[0]:+g}, y {offset[1]:+g}, z {offset[2]:+g} mm 옮겨 씁니다'
        f'(손 기울기 {tilt:+.1f}°, joint4 명령 {new[3]:.3f} rad)')
    out['above_cup'] = {'offset_mm': offset, 'tilt_deg': tilt, 'command': sk._r(new)}
    measured = [m + b - a for m, a, b in zip(pose['measured'], old, new)]
    return {**taught, 'above_cup': {**pose, 'command': [*new, pose['command'][-1]],
                                    'measured': [*measured, pose['measured'][-1]]}}


def cup_of(taught, limits, cfg):
    """As plan_replay: where the cup stands and how low the arm may pass over it."""
    if 'above_cup' not in taught:
        return None
    q = tr.replay_command(taught['above_cup']['command'], limits)
    centre = arm_ik.fk(q)['tcp_mm'][:2]
    return centre, float(tr.cup_low([q], centre, cfg['replay']['cup_radius_mm'])[0]) - cfg['replay']['cup_drop_mm']


def one_leg(label, at, pose, gripper, cup, limits, max_step, cfg, speed, judged=None):
    """A leg to the arm of pose with the gripper sent at `gripper` (on arrival only judged against `judged`)."""
    target = [*pose['command'][:sk.ARM_N], gripper]
    try:
        p = sk.make_plan(label, at, target, limits, max_step, cfg, speed, box_check=False)
        tr.check_leg(at, target, cup, cfg)
    except sk.SkillError as exc:
        raise sk.SkillError(exc.code, f'{label}: {exc.detail}') from None
    p.gripper_moves, p.expect = True, tr.expectation(pose, judged, None, cfg)
    return p


def plan_pick(poses, taught, clear, start, limits, max_step, cfg, speed=None) -> list:
    """Every leg from the clear pose to the cup and back to the clear pose, all checked."""
    every = {**{n: taught[n] for n in tr.POSES if n in taught}, **poses}
    cup = cup_of(taught, limits, cfg)
    in_place = cfg['pick']['release'] == 'in_place'
    legs = tr.plan_replay(every, start, limits, max_step, cfg, speed, last='above_cup' if in_place else 'release')
    speed = cfg['replay']['speed'] if speed is None else speed

    def leg(label, at, pose, gripper, over=False):
        return one_leg(label, at, pose, gripper, None if over else cup, limits, max_step, cfg, speed)
    wide = tr.replay_command(clear['command'], limits)[-1]
    if in_place:
        held = taught['above_cup']['measured'][-1]
        opened = min(held + cfg['pick']['open_by_rad'], tr.replay_command(taught['release']['command'], limits)[-1])
        if opened - held < 0.04:
            raise CubeError(f'놓을 때 집게가 {opened - held:.3f} rad 밖에 벌어지지 않습니다. pick.open_by_rad 와 가르친 release 를 보세요')
        # Half way open is not open: a tighter arrival than elsewhere, or the arm would leave with the cube.
        near = {**cfg, 'arrive': {**cfg['arrive'], 'gripper_tolerance_rad':
                                  min(cfg['arrive']['gripper_tolerance_rad'], (opened - held) / 2)}}
        legs.append(one_leg('release', legs[-1].target, taught['above_cup'], opened, None, limits, max_step, near, speed, opened))
        shut = opened                   # wide only when the hand is away from the cup
    else:
        opened, shut = legs[-1].target[-1], wide
        legs.append(leg('above_cup(돌아오기)', legs[-1].target, taught['above_cup'], opened, True))
    try:
        legs.append(leg('대기 자세(돌아오기)', legs[-1].target, clear, shut))
    except sk.SkillError as exc:
        if exc.code != 'path':
            raise
        up = leg('lift(돌아오기)', legs[-1].target, taught['lift'], opened)
        legs += [up, leg('대기 자세(돌아오기)', up.target, clear, shut)]
    if wide > shut:
        legs.append(leg('집게 벌리기', legs[-1].target, clear, wide))
    if cup is not None:
        for p in legs:
            at = (arm_ik.model.frames(arm_ik._BASE_T, sk.path_samples(p.start, p.target, 0.02))[:, 5] @ _WRIST_CAMERA.T)[:, :3] * 1000.0
            over = np.hypot(at[:, 0] - cup[0][0], at[:, 1] - cup[0][1]) <= cfg['replay']['cup_radius_mm']
            if np.where(over, at[:, 2], np.inf).min() < cup[1]:
                raise sk.SkillError('path', f'{p.cmd}: 손목 카메라가 컵 자리를 낮게 지나 컵을 칠 수 있습니다')
    return legs


def plan_turned(poses, taught, clear, start, limits, max_step, cfg, speed=None) -> list:
    """plan_pick with the hand turned: straight up over the other cubes before joint 5 goes back."""
    return straight_up(plan_pick(poses, taught, clear, start, limits, max_step, cfg, speed), poses, TURNED_UP_MM, taught, limits, max_step, cfg, speed)


def straight_up(legs, poses, mm, taught, limits, max_step, cfg, speed=None) -> list:
    """The legs with lift in two: mm straight up from grasp, then on to lift."""
    i = [p.cmd for p in legs].index('lift')
    lift, held = legs[i], poses['grasp']['measured'][-1]
    speed = cfg['replay']['speed'] if speed is None else speed
    cup, high = cup_of(taught, limits, cfg), raised(poses['grasp'], mm)
    up = one_leg('곧게 올리기', lift.start, high, lift.start[-1], cup, limits, max_step, cfg, speed)
    up.expect = tr.expectation(high, held, tr.empty_below(held, lift.start[-1]), cfg)
    on = one_leg('lift', up.target, taught['lift'], lift.target[-1], cup, limits, max_step, cfg, speed)
    on.expect = lift.expect
    return [*legs[:i], up, on, *legs[i + 1:]]


# ---------------------------------------------------------------- one cube on another

def under(cube) -> dict:
    """The upper cube of a stack, as if it lay on the mat: where the fit has to be asked."""
    part = CUBE_MM / CAMERA_ABOVE_MM
    return {**cube, **{k: round(cube[k] + (foot - cube[k]) * part, 2) for k, foot in zip('uv', CAMERA_FOOT_PX)}}


def raised(pose, mm) -> dict:
    """The pose mm higher, the hand turned the same. The sag is taken as unchanged, as in move_above_cup."""
    old = pose['command'][:sk.ARM_N]
    x, y, z = arm_ik.fk(old)['tcp_mm']
    try:
        found = arm_ik._arm_solutions(x / 1000.0, y / 1000.0, (z + mm) / 1000.0, sum(old[1:4]), old[4])
    except arm_ik.IKError as exc:
        raise CubeError(f'들어 올릴 높이({mm:+.0f} mm)에 닿지 않습니다: {exc}') from None
    new = min((q for q, _ in found), key=lambda q: max(abs(a - b) for a, b in zip(q, old)))
    return {**pose, 'command': [*new, pose['command'][-1]],
            'measured': [*(m + b - a for m, a, b in zip(pose['measured'], old, new)), pose['measured'][-1]]}


def plan_upper(poses, taught, clear, start, limits, max_step, cfg, speed=None) -> tuple[dict, list]:
    """(poses, legs) for the cube on top of the one that poses would take: plan_pick higher up, and straight up first."""
    poses = {n: raised(poses[n], CUBE_MM + cfg['pick']['stacked_extra_mm']) for n in PHASES}
    legs = plan_pick(poses, taught, clear, start, limits, max_step, cfg, speed)
    return poses, straight_up(legs, poses, STRAIGHT_UP_MM, taught, limits, max_step, cfg, speed)


# ---------------------------------------------------------------- more than one cube

class Mat:
    """Height (mm, of the commands) a finger tip is sent to at the mat, by where the hand is.

    The lowest finger point beside or on the cube at each taught spot, a plane through them, kept inside the taught
    range. It rises outwards because the arm sags more. The real tip was at the mat or higher there."""

    def __init__(self, spots):
        at = np.array([[*arm_ik.fk(s['grasp']['command'])['tcp_mm'][:2], 1.0] for s in spots])
        low = np.array([sk.pose_metrics([s[n]['command'] for n in ('at_cube', 'grasp')])['finger_low_mm'].min() for s in spots])
        self.plane, self.range = np.linalg.lstsq(at, low, rcond=None)[0], (low.min(), low.max())

    def __call__(self, xy) -> np.ndarray:
        return np.clip(np.atleast_2d(xy) @ self.plane[:2] + self.plane[2], *self.range)


def beside_mm(legs, poses, other_xy, mat, high=CUBE_MM, last='above_cup', up=0.0) -> tuple[float, str]:
    """(mm, leg): how close the hand, or the cube in it, comes sideways to another cube while it is not over it.

    Everything is in the frame of the commands, as the fit is: other_xy is where the hand would be sent to grasp
    the other cube, mat a Mat. A cube ends CUBE_MM over the mat; the one in the hand starts at the mat. poses None:
    a leg with nothing in the hand. high: of what stands there. last: the leg the cube is held to. up: the cube in
    the hand was taken this much over the mat."""
    def points(qs, frame, pts):
        return (arm_ik.model.frames(arm_ik._BASE_T, qs)[:, frame] @ pts.T).transpose(0, 2, 1)[..., :3] * 1000.0

    held, names = None, [p.cmd for p in legs]
    if poses is not None:
        g = [*poses['grasp']['command'][:sk.ARM_N], 0.0]
        x, y, _ = arm_ik.fk(g)['tcp_mm']
        bottom = float(mat((x, y))[0]) + up
        r = CUBE_MM / math.sqrt(2.0)
        ring = np.array([(x + r * math.cos(a), y + r * math.sin(a), z, 1000.0) for a in np.arange(8) * math.pi / 4
                         for z in (bottom, bottom + CUBE_MM)]) / 1000.0
        held = ring @ np.linalg.inv(arm_ik.model.frames(arm_ik._BASE_T, [g])[0, 5]).T
    keep = [i for i, n in enumerate(arm_ik._ARM.names) if n in ('upper_arm', 'forearm', 'wrist', 'gripper')]
    along, radii = np.linspace(0.0, 1.0, 9)[None, None, :, None], arm_ik._ARM.radii[keep][None, :, None] * 1000.0
    best = (math.inf, '')
    for i, p in enumerate(legs):
        qs = sk.path_samples(p.start, p.target, 0.02)
        tcp = points(qs, 5, np.array([[*arm_ik.TCP_IN_LINK5, 1.0]]))[:, 0, :2]
        top = mat(tcp)[:, None] + high + OVER_MM
        parts = [(points(qs, 6, _FINGER), 0.0), (points(qs, 7, _FINGER * (1, -1, 1, 1)), 0.0), (points(qs, 5, _WRIST_CAMERA), 0.0)]
        if held is not None and names.index('grasp') < i <= names.index(last):
            parts.append((points(qs, 5, held), 0.0))
        a, b = arm_ik._ARM.segments(qs)
        parts.append(((a[:, keep, None] * (1.0 - along) + b[:, keep, None] * along) * 1000.0, radii))
        for at, r in parts:
            away = np.hypot(*np.moveaxis(np.maximum(np.abs(at[..., :2] - other_xy) - CUBE_MM / 2, 0.0), -1, 0)) - r
            near = float(np.where(at[..., 2] - r < (top if at.ndim == 3 else top[..., None]), away, np.inf).min())
            best = min(best, (max(near, 0.0), p.cmd))
    return best


class Several:
    """Which of several cubes can be taken without touching the others, and with the hand turned how (cube['turn']).
    plan(poses, turn) -> the legs for one cube."""

    def __init__(self, spots, cup_xy, plan, turns=(0,)):
        self.spots, self.cup_xy, self.plan, self.turns, self.known, self.pairs = spots, np.array(cup_xy), plan, turns, {}, {}
        self.fit, self.mat = Fit(spots, choose_fit(spots)[0]), Mat(spots)

    def xy(self, uv) -> np.ndarray:
        """Base frame mm (of the commands) of a point of the picture."""
        return basis(uv, self.fit.quadratic)[0] @ self.fit.phase['grasp']['xy']

    def one(self, cube):
        """{'poses', 'legs'}, or the error that says why this cube cannot be taken even alone."""
        key = (cube['u'], cube['v'], cube['angle'], cube.get('turn', 0))
        if key not in self.known:
            try:
                poses = locate(cube, self.spots, lambda _: None, self.fit)
                self.known[key] = {'poses': poses, 'legs': self.plan(poses, key[3])}
            except sk.SkillError as exc:
                self.known[key] = exc
        return self.known[key]

    def ways(self, cube) -> list[dict]:
        """The cube with every turn with which it can be taken alone."""
        return [c for c in ({**cube, 'turn': t} for t in self.turns) if not isinstance(self.one(c), sk.SkillError)]

    def close(self, cube, other) -> tuple[float, str]:
        """beside_mm of taking cube with other still there. cube can be taken alone."""
        key = (cube['u'], cube['v'], cube['angle'], cube.get('turn', 0)), (other['u'], other['v'])
        if key not in self.pairs:
            a = self.one(cube)
            self.pairs[key] = beside_mm(a['legs'], a['poses'], self.xy((other['u'], other['v'])), self.mat)
        return self.pairs[key]

    def order(self, cubes, room=BESIDE_MM) -> tuple[list[dict], list[dict]]:
        """(cubes in the order to take, each with its turn, cubes left that cannot be taken).

        Every time the one with the most room to the rest, then the nearest to the cup. The taught way first: a turned
        hand only when no cube has room enough without. Taking one never blocks another, so when this gets stuck
        every order does."""
        left, out = list(cubes), []
        if not all(self.ways(c) for c in left):
            return out, left
        while left:
            safe = []
            for turns in (self.turns[:1], self.turns[1:]):
                for i, c in enumerate(left):
                    for way in self.ways(c):
                        if way['turn'] in turns:
                            mm = min((self.close(way, o)[0] for o in left if o is not c), default=math.inf)
                            if mm >= room:
                                safe.append((mm, -float(np.hypot(*(self.xy((c['u'], c['v'])) - self.cup_xy))), -i, way))
                if safe:
                    break
            if not safe:
                break
            _, _, i, way = max(safe, key=lambda s: s[:3])
            out.append(way)
            del left[-i]
        return out, left

    def moved(self, cube, right, down) -> dict:
        """The cube so many cm to the right and down in the picture."""
        uv = np.array([cube['u'], cube['v']])
        px = [10.0 / float(np.hypot(*(self.xy(uv + step) - self.xy(uv)))) for step in ((1, 0), (0, 1))]
        return {**cube, 'u': float(uv[0] + right * px[0]), 'v': float(uv[1] + down * px[1])}

    def advice(self, cubes) -> str | None:
        """Whole cm to move cubes so that all can be taken with some mm to spare, the least found by placing one after
        the other. The first of an order stays if it can be taken."""
        t0, span = time.monotonic(), range(-MOVE_CM, MOVE_CM + 1)
        steps = sorted(((r, d) for r in span for d in span), key=lambda s: math.hypot(*s))
        hull, best = hull_of(self.spots).reshape(-1, 1, 2), None

        def way(c, right, down):
            parts = [f'{a if n > 0 else b} {abs(n)} cm' for n, a, b in ((right, '오른쪽', '왼쪽'), (down, '아래(팔에서 먼 쪽)', '위(팔 쪽)')) if n]
            return f'({c["u"]:.0f}, {c["v"]:.0f}) 큐브를 {", ".join(parts)}'
        if len(cubes) > 3:              # too many ways to place them all again: one of them elsewhere
            for right, down in steps[1:]:
                for i, c in enumerate(cubes):
                    if time.monotonic() - t0 > ADVICE_S:
                        return None
                    new = self.moved(c, right, down)
                    if cv2.pointPolygonTest(hull, (new['u'], new['v']), True) >= 0.0 and not self.order([*cubes[:i], new, *cubes[i + 1:]], BESIDE_MM + 4.0)[1]:
                        return way(c, right, down)
            return None
        for order in itertools.permutations(cubes):
            if best is not None and time.monotonic() - t0 > ADVICE_S:
                break
            placed, words, total = [], [], 0.0
            for c in order:
                for right, down in steps:
                    new = self.moved(c, right, down) if right or down else c
                    if cv2.pointPolygonTest(hull, (new['u'], new['v']), True) >= -HULL_MARGIN_PX and not self.order([*placed, new], BESIDE_MM + 4.0)[1]:
                        break
                else:
                    break
                placed.append(new)
                total += math.hypot(right, down)
                if right or down:
                    words.append(way(c, right, down))
            if len(placed) == len(cubes) and (best is None or total < best[0]):
                best = total, '; '.join(words)
        return best and best[1]

    def check(self, cubes, say) -> list[dict]:
        """The order, or CubeError with what to move. Nothing has been sent for these cubes yet."""
        for c in cubes:
            if abs(turn(c['angle'], mean_turn([s['cube']['angle'] for s in self.spots]))) > ANGLE_PICK_DEG:
                raise self.one({**c, 'turn': self.turns[0]})
        order, left = self.order(cubes)
        if not left:
            say('  순서: ' + ' → '.join(f'({c["u"]:.0f}, {c["v"]:.0f})' + (f' 집게 {c["turn"]:+d}°' if c['turn'] else '') for c in order))
            return order
        why = []
        for c in left:
            ways = self.ways(c)
            if not ways:
                why.append(f'({c["u"]:.0f}, {c["v"]:.0f}): {self.one({**c, "turn": self.turns[0]}).detail}')
                continue
            near = [min((*self.close(way, o), o['u'], o['v']) for o in left if o is not c) for way in ways if len(left) > 1]
            if near and max(near)[0] < BESIDE_MM:
                mm, leg, u, v = max(near)
                o = {'u': u, 'v': v}
                why.append(f'({c["u"]:.0f}, {c["v"]:.0f}) 을 집으면 {leg} 에서 옆 큐브 ({o["u"]:.0f}, {o["v"]:.0f}) 와 {mm:.0f} mm 까지 가까워짐(필요 {BESIDE_MM:.0f} mm)')
        say('  옮길 자리를 찾는 중입니다(움직이지 않음)...')
        advice = self.advice(cubes)
        raise CubeError(f'안전하게 집을 순서가 없습니다. {"; ".join(why)}. ' + (
            f'사진 기준으로 {advice} 옮기세요' if advice else f'지금 가르친 범위 안에서는 큐브 {len(cubes)}개를 놓을 자리를 찾지 못했습니다. 개수를 줄이거나 docs/cube-layout.md 의 자리대로 놓으세요'))


class Piles(Several):
    """Several piles of one or two cubes: piles as cubes of find_cubes with the place on the mat (under) and 'high'."""

    def __init__(self, spots, cup_xy, single, upper):
        super().__init__(spots, cup_xy, single)
        self.upper, self.tops = upper, {}

    def top(self, pile):
        """{'poses', 'legs'} for the cube on top, or the error that says why it cannot be taken even alone."""
        if pile['high'] == 1:
            return self.one(pile)
        key = (pile['u'], pile['v'], pile['angle'])
        if key not in self.tops:
            low = self.one(pile)
            try:
                self.tops[key] = low if isinstance(low, sk.SkillError) else dict(zip(('poses', 'legs'), self.upper(low['poses'])))
            except sk.SkillError as exc:
                self.tops[key] = exc
        return self.tops[key]

    def room(self, pile, other) -> tuple[float, str]:
        """beside_mm of taking the top of pile with other standing there."""
        key = tuple((c['u'], c['v'], c['angle'], c['high']) for c in (pile, other))
        if key not in self.pairs:
            a = self.top(pile)
            self.pairs[key] = beside_mm(a['legs'], a['poses'], self.xy((other['u'], other['v'])), self.mat,
                                        CUBE_MM * other['high'], up=CUBE_MM * (pile['high'] - 1))
        return self.pairs[key]

    def best(self, piles) -> tuple[float, list[int]]:
        """(mm, piles by number in the order to take from) with the most room at its tightest cube: all orders are
        compared, pile by pile and upper cubes first among them. Equal ones: stay at a pile, then nearest to the cup."""
        far = [float(np.hypot(*(self.xy((p['u'], p['v'])) - self.cup_xy))) for p in piles]
        known: dict = {}

        def go(high, n, last):
            if n == 0:
                return (math.inf, 0, 0.0), []
            if (high, n, last) not in known:
                options = []
                for i, h in enumerate(high):
                    if h:
                        now = [{**p, 'high': k} for p, k in zip(piles, high)]
                        mm = min([self.room(now[i], o)[0] for j, o in enumerate(now) if j != i and o['high']], default=math.inf)
                        (rest, turns, way), order = go((*high[:i], h - 1, *high[i + 1:]), n - 1, i)
                        options.append(((min(mm, rest), turns - (last is not None and i != last), way - far[i] * n), [i, *order]))
                known[high, n, last] = max(options, key=lambda o: o[0])
            return known[high, n, last]
        high = tuple(p['high'] for p in piles)
        (mm, *_), order = go(high, sum(high), None)
        return mm, order

    def plan_order(self, piles, say) -> list[int]:
        """The order for all cubes, or CubeError, also when only some are taken now: the rest is for the next time."""
        for p in piles:
            for high in range(p['high'], 0, -1):
                got = self.top({**p, 'high': high})
                if isinstance(got, sk.SkillError):
                    raise CubeError(f'더미 ({p["u"]:.0f}, {p["v"]:.0f}) 의 {high}단째를 집을 수 없습니다: {got.detail}')
        mm, order = self.best(piles)
        if mm < BESIDE_MM:
            now, why = [dict(p) for p in piles], ''
            for i in order:
                near = [(*self.room(now[i], o), o) for o in now if o is not now[i] and o['high']]
                if near and min(near, key=lambda n: n[0])[0] < BESIDE_MM:
                    room, leg, o = min(near, key=lambda n: n[0])
                    why = f'({now[i]["u"]:.0f}, {now[i]["v"]:.0f}) 을 집으면 {leg} 에서 옆 더미 ({o["u"]:.0f}, {o["v"]:.0f}) 와 {room:.0f} mm 까지 가까워짐'
                    break
                now[i]['high'] -= 1
            raise CubeError(f'안전하게 집을 순서가 없습니다(필요 {BESIDE_MM:.0f} mm). {why}. docs/cube-layout.md 의 더미 자리대로 놓으세요')
        say('  순서: ' + ' → '.join(f'({piles[i]["u"]:.0f}, {piles[i]["v"]:.0f})' for i in order)
            + f'. 옆 더미와 가장 가까운 거리 {"충분" if math.isinf(mm) else f"{mm:.0f} mm"}')
        return order


class Known:
    """What stands on the mat, piles or scattered cubes (piles of one): 'piles' with the place on the mat and 'high', None until the first photo."""

    def __init__(self, count, high, piles=None, scattered=False):
        self.count, self.high, self.piles, self.scattered = count, high, piles, scattered

    @property
    def left(self) -> int:
        return self.count * self.high if self.piles is None else sum(p['high'] for p in self.piles)

    def see(self, image, cup, xy, taken=None) -> list[dict]:
        """The piles as they stand in this photo. CubeError when they are not as many as known, or not where they were.
        taken: the number of the pile a cube was just taken from (already counted down)."""
        cubes = expect_cubes(image, cup, self.count if self.piles is None else len(self.piles), taken is not None)
        if self.piles is None:
            new = [{**(under(c) if self.high == 2 else c), 'seen': [c['u'], c['v']], 'high': self.high} for c in cubes]
            self.piles = sorted(new, key=lambda c: c['v'])
            return self.piles
        out = []
        for i, p in enumerate(self.piles):
            here = [{**(under(c) if p['high'] == 2 else c), 'seen': [c['u'], c['v']], 'high': p['high']} for c in cubes]
            far = [float(np.hypot(*(xy((c['u'], c['v'])) - xy((p['u'], p['v']))))) for c in here]
            k = int(np.argmin(far))
            if far[k] > (TAKEN_MOVED_MM if i == taken else PILE_MOVED_MM):
                raise CubeError(f'{"큐브" if self.scattered else "더미"} ({p["u"]:.0f}, {p["v"]:.0f}) 가 있던 자리에서 {far[k]:.0f} mm 벗어나 보입니다. 밀렸거나 무너졌는지 보세요')
            out.append({**here[k], 'from_mm': round(far[k], 1)})
            cubes.pop(k)
        self.piles = out
        return out

    def took(self, i) -> int | None:
        """One cube less on pile i. Its number, None when it is gone."""
        self.piles = [{**p, 'high': p['high'] - (k == i)} for k, p in enumerate(self.piles)]
        if self.piles[i]['high']:
            return i
        del self.piles[i]
        return -1


class Result:
    """<set>.pick_result.json, for whoever called ./omx cube pick: written at the start, after every cube, at the end."""

    def __init__(self, folder, set_name, keep):
        self.path, self.keep = os.path.join(folder, f'{set_name}.pick_result.json'), keep
        self.data = {'state': 'running', 'ok': False, 'exit': None, 'set': set_name, 'started': time.strftime('%Y-%m-%d %H:%M:%S'),
                     'asked': None, 'placed': 0, 'unsure': 0, 'left': None, 'scattered': False, 'piles': [], 'resumable': False, 'moved': False,
                     'warnings': [], 'error': None}

    def last(self, scattered=False) -> dict:
        """What the last run left, if it can be gone on with in the same way (scattered: --count, else --piles)."""
        start = f'매트에 놓인 대로 {"--count <큐브 수>" if scattered else "--piles <더미 수>"} 로 시작하세요'
        try:
            with open(self.path, encoding='utf-8') as f:
                old = json.load(f)
            piles = [{**{k: float(p[k]) for k in ('u', 'v')}, 'high': p['high']} for p in old['piles']]
            if piles and not old['resumable'] or not piles and old['state'] != 'done' or any(p['high'] not in (1, 2) for p in piles):
                raise CubeError(f'앞 실행이 중간에 멈춰 남은 큐브의 기록을 믿을 수 없습니다. {start}')
            if bool(old.get('scattered')) != scattered:
                self.stands(Known(0, 0, piles, not scattered))     # still true for the other command
                raise CubeError(f'앞 실행은 {"--piles" if scattered else "--count"} 였습니다. {start}')
        except FileNotFoundError:
            raise CubeError(f'앞 실행의 기록이 없습니다. {start}') from None
        except (OSError, ValueError, KeyError, TypeError) as exc:
            raise CubeError(f'{self.path} 를 읽지 못했습니다({exc}). {start}') from None
        if not piles:
            raise CubeError(f'앞 실행이 남긴 {"큐브가" if scattered else "더미가"} 없습니다. {start}')
        return {**old, 'piles': piles}

    def write(self, **new):
        self.data.update(new)
        if self.keep:
            os.makedirs(os.path.dirname(self.path), exist_ok=True)
            with open(self.path + '.tmp', 'w', encoding='utf-8') as f:
                json.dump(self.data, f, ensure_ascii=False)
            os.replace(self.path + '.tmp', self.path)

    def stands(self, known):
        if known is not None and known.piles is not None:
            self.write(left=known.left, resumable=True, scattered=known.scattered, piles=[{**{k: round(p[k], 1) for k in ('u', 'v')}, 'high': p['high']} for p in known.piles])


def expect_cubes(image, cup, want, after=False) -> list[dict]:
    cubes = cup.outside(image, find_cubes(image))
    if len(cubes) != want:
        where = ', '.join(f'({c["u"]:.0f}, {c["v"]:.0f})' for c in cubes) or '없음'
        raise CubeError(f'컵 밖에 큐브가 {want}개 있어야 하는데 {len(cubes)}개 보입니다: {where}. '
                        + ('방금 옮긴 큐브가 컵에 들어갔는지, 다른 큐브가 움직였는지 보세요' if after else '매트의 개수(--count, --piles)가 맞는지, 팔이나 손이 가리지 않는지 보세요'))
    return cubes


def path_problems(store, taught, limits, max_step, cfg) -> dict[int | str, str]:
    """{spot or 'folded': why} for what pick would refuse on the way, with every spot as taught.
    {} also before ./omx teach saved the cup poses: nothing can be said yet."""
    if store.clear is None or any(n not in taught for n in ('lift', 'above_cup', 'release')):
        return {}
    out: dict[int | str, str] = {}
    clear = tr.replay_command(store.clear['command'], limits)
    try:
        one_leg('대기 자세', tr.FOLDED, store.clear, tr.FOLDED[-1], cup_of(taught, limits, cfg), limits, max_step, cfg, None)
    except sk.SkillError as exc:
        out['folded'] = str(exc)
    for n in sorted(store.spots):
        try:
            plan_pick({k: store.spots[n][k] for k in PHASES}, taught, store.clear, clear, limits, max_step, cfg)
        except sk.SkillError as exc:
            out[n] = str(exc)
    return out


def say_paths(problems, say) -> None:
    for n, why in problems.items():
        say(f'  !! {"접은 자리에서 대기 자세로 가는 길" if n == "folded" else f"자리 {n} 에서 집어 컵까지 가는 길"}이 거부됩니다: {why}')
    if len(problems) > 1:
        say('  여러 곳이면 대기 자세 탓일 수 있습니다. 컵에서 떨어지고 컵보다 높은 대기 자세로 ./omx cube teach 1 을 다시 하세요')


def run_pick_legs(link, legs, held, cfg, state_dir, set_name, say, ref) -> list[dict]:
    """tr.run_legs, stopping when the fingers closed on nothing or the cube was lost on the way up.

    held: {'grasp', 'lift': gripper value measured with the cube when taught}, judged by tr.empty_below."""
    done: list[dict] = []
    names = [p.cmd for p in legs]
    cuts = [0, names.index('grasp') + 1, names.index('lift') + 1, len(legs)]
    for a, b in zip(cuts, cuts[1:]):
        try:
            done += tr.run_legs(link, legs[a:b], cfg, state_dir, set_name, say, ref)
        except sk.SkillError as exc:
            exc.extra['done'] = done + exc.extra.get('done', [])
            raise
        ref = sk.limit_creep(legs[a:b], cfg, ref)
        last = legs[b - 1]
        if b < len(legs) and done[-1]['final_q'][-1] < tr.empty_below(held[last.cmd], last.target[-1]):
            raise CubeError('집게가 비어 있습니다. 큐브를 쥐지 못했거나 놓쳤습니다', {'failed_step': names[b - 1], 'done': done})
    return done


def pick(args, link, store, limits, max_step, cfg, say, out, result) -> None:
    known, scattered = None, args.piles is None
    given = args.count if scattered else args.piles
    if not args.stacked and (given != 1 or args.take is not None or not scattered):
        # Kept in the file until something is sent: a refusal does not lose what the last run left.
        known = Known(0, 0, result.last(scattered)['piles'], scattered) if given == 'rest' else Known(given, 1 if scattered else args.high, None, scattered)
        result.stands(known)
        count = known.left if args.take is None else args.take
        if count > known.left:
            raise CubeError(f'{count}개를 넣으라고 했는데 {"매트" if scattered else "더미"}에는 {known.left}개뿐입니다')
        out['on_mat' if scattered else 'piles'] = known.left if scattered else args.piles
    else:
        count = args.stacked or 1
    result.write(asked=count)
    one = count == 1 and known is None
    if one:
        entries = [out]
    else:
        out.update(count=count, placed=0, picks=[], **({'stacked': True} if args.stacked else {}))
        entries = out['picks']
    try:
        for i in range(count):
            if i:
                say(f'\n===== 큐브 {i + 1}/{count} =====')
            if not one:
                entries.append({'cube_no': i + 1, 'ok': False, 'time': time.strftime('%Y-%m-%d %H:%M:%S')})
            entry = entries[-1]
            pick_one(args, link, store, limits, max_step, cfg, say, entry, result,
                     1 if args.stacked else None, bool(args.stacked) and i == 0, known, count)
            if args.dry_run:
                return
            entry['ok'] = True
            result.write(placed=i + 1)
            result.stands(known)
            if not one:
                out['placed'] = i + 1
        if not one:
            say(f'큐브 {count}개를 모두 넣었습니다.' + (f' {"매트" if scattered else "더미"}에 {known.left}개 남았습니다.' if known and known.left else ''))
    except (sk.SkillError, KeyboardInterrupt) as exc:
        if not args.dry_run:
            entry = entries[-1] if entries else {}
            if entry.get('in_cup'):                     # what went wrong came after it
                result.write(placed=result.data['placed'] + 1)
                if not one:
                    out['placed'] += 1
            elif entry.get('sent'):
                extra = getattr(exc, 'extra', {})
                steps = [d['step'] for d in entry.get('done') or extra.get('done', [])] + [extra.get('failed_step')]
                result.write(unsure=int(isinstance(exc, KeyboardInterrupt) or 'release' in steps))
            if entry.get('sent'):
                result.write(resumable=False)
            if not one:
                say(f'큐브 {count}개 중 {out["placed"]}개를 넣고(사진으로 확인) 멈춥니다. 재시도하지 않습니다.')
        raise


def pick_one(args, link, store, limits, max_step, cfg, say, out, result, left=None, upper=False, known=None, count=1) -> None:
    """One cube into the cup. left: 1 for a stack, which must be alone outside the cup. Neither left nor known: one cube, those in the cup are not told apart.
    upper: the one cube seen is a stack of two; its upper cube is taken, and both picks are checked before.
    known: piles or scattered cubes (Known), of which the best one is taken; count: how many a dry run goes through."""
    spots = usable_spots(store)
    taught = tr.load_poses(args.dir, store.set)
    missing = [n for n in ('lift', 'above_cup', 'release') if n not in taught]
    if missing:
        raise sk.SkillError('not_taught', f'{", ".join(missing)}. ./omx teach 로 먼저 저장하세요')
    if store.clear is None:
        raise sk.SkillError('not_taught', '대기 자세. ./omx cube teach 1 로 저장하세요')
    speed = cfg['replay']['speed'] if args.speed is None else args.speed
    if args.dry_run:
        measured = sk.wait_inputs(link, cfg)
        ready = sk.gate_problem(link.gate_state()) is None
    else:
        measured, ready = sk.preflight(link, cfg), True
    cup, limit = Cup(store, spots, taught), cfg['pick']['cup_moved_px']      # the picture is of the taught place
    if (known or left is not None) and cup.ring is None:
        raise CubeError(f'기준 사진 {cup.name} 에서 컵을 찾지 못해 컵 안의 큐브를 가려낼 수 없습니다. --count, --stacked, --piles 없이 하나씩 하세요')
    taught = move_above_cup(taught, limits, cfg, say, out)

    def several(at):
        def plan(poses, turned=0):
            if turned:
                return plan_turned(poses, taught, store.clear, at, limits, max_step, cfg, args.speed)
            if upper:
                plan_upper(poses, taught, store.clear, at, limits, max_step, cfg, args.speed)
            return plan_pick(poses, taught, store.clear, at, limits, max_step, cfg, args.speed)
        cup_xy = arm_ik.fk(taught['above_cup']['command'])['tcp_mm'][:2]
        if known and known.scattered:
            return Several(spots, cup_xy, plan, TURNS if args.turn is None else (args.turn,))
        if known:
            return Piles(spots, cup_xy, plan, lambda poses: plan_upper(poses, taught, store.clear, at, limits, max_step, cfg, args.speed))
        return Several(spots, cup_xy, plan)
    start, ref = None, None
    if ready:
        saved = sk.read_saved(args.state_dir, store.set)
        start, arm_from = sk.choose_start(measured, saved, cfg['arrive']['tolerance_rad'] / 2, tr.START_FROM_COMMAND_RAD)
        start, gripper_from = sk.keep_gripper(start, measured, saved, cfg['arrive']['gripper_tolerance_rad'])
        ref = sk.saved_overlap_ref(saved, arm_from, gripper_from)
        away = max(abs(a - b) for a, b in zip(measured[:sk.ARM_N], store.clear['measured']))
        if away > AT_CLEAR_RAD:
            image = photo(link, args.camera)            # before anything moves; the arm may hide the cup here
            check_camera(store, image, say)
            cup.check(image, limit, say, last=False)
            cubes = None if left is None else expect_cubes(image, cup, left)
            at_cup = cup_of(taught, limits, cfg)
            first = [one_leg('대기 자세', start, store.clear, sk.kept_gripper(start, limits, cfg), at_cup, limits, max_step, cfg, speed)]
            wide = tr.replay_command(store.clear['command'], limits)[-1]
            if wide > first[0].target[-1]:              # here, not over the cube, where opening fingers dip: as after every cube
                first.append(one_leg('집게 벌리기', first[0].target, store.clear, wide, at_cup, limits, max_step, cfg, speed))
            next_ref = sk.limit_creep(first, cfg, ref)
            if known or cubes is not None:
                them = several(first[-1].target)
                if known:
                    cubes = known.see(image, cup, them.xy)
                    (them.check if known.scattered else them.plan_order)(cubes, lambda _: None)
                else:
                    cubes = [under(c) for c in cubes] if upper else cubes
                    them.check(cubes, lambda _: None)
                for c in cubes:
                    mm, _ = beside_mm(first, None, them.xy((c['u'], c['v'])), them.mat, CUBE_MM * c.get('high', 2 if upper else 1))
                    if mm < BESIDE_MM:
                        raise CubeError(f'대기 자세로 비키는 길이 큐브 ({c["u"]:.0f}, {c["v"]:.0f}) 를 낮게 지납니다. 그 큐브를 치우고 하세요')
            if args.dry_run:
                say(f'  통과: 대기 자세로 먼저 비킴 {sum(p.duration for p in first):.1f} s')
            else:
                result.write(moved=True)
                tr.run_legs(link, first, cfg, args.state_dir, store.set, say, ref)
            start, ref = first[-1].target, next_ref
    image = photo(link, args.camera)
    name = f'pick_{time.strftime("%Y%m%d-%H%M%S")}.jpg'
    out['picture'] = store.picture(name, draw(image, find_cubes(image), hull_of(spots)))
    say(f'  사진: taught/{store.set}.cube/{name}')
    check_camera(store, image, say)
    before = cup.check(image, limit, say)
    out['cup'] = {'reference': cup.name, 'before_px': before}
    if known:
        if before is None:
            raise CubeError('사진에서 컵을 찾지 못했습니다. 여러 개를 넣을 때는 컵이 제자리에 보여야 합니다')
        them = several(start)
        piles = known.see(image, cup, them.xy)
        out['cubes' if known.scattered else 'piles'] = piles
    if known and known.scattered:
        way = them.check(piles, say)
        order = [next(i for i, p in enumerate(piles) if (p['u'], p['v']) == (c['u'], c['v'])) for c in way]
        out['cube'] = way[0]
        for i, c in enumerate(way[:-1]):
            mm, leg = min(them.close(c, o) for o in way[i + 1:])
            say(f'  ({c["u"]:.0f}, {c["v"]:.0f}) 을 집게 {c["turn"]:+d}° 로 집을 때 남은 큐브와 가장 가까운 거리: ' + ('낮게 지나지 않음' if math.isinf(mm) else f'{mm:.0f} mm({leg})'))
            if i == 0:
                out['beside_mm'] = None if math.isinf(mm) else round(mm, 1)
    elif known:
        say('  더미: ' + ', '.join(f'({p["u"]:.0f}, {p["v"]:.0f}) {p["high"]}단' for p in piles) + ' (높이를 감안한 매트 자리)')
        order = them.plan_order(piles, say)
        out['cube'], out['high'] = piles[order[0]], piles[order[0]]['high']
        others = [them.room(piles[order[0]], o)[0] for i, o in enumerate(piles) if i != order[0]]
        out['beside_mm'] = round(min(others), 1) if others and math.isfinite(min(others)) else None
    elif left is None:
        out['cube'] = {**one_cube(image), 'turn': args.turn or 0}
    else:
        if before is None:
            raise CubeError('사진에서 컵을 찾지 못했습니다. 여러 개를 넣을 때는 컵이 제자리에 보여야 합니다')
        them = several(start)
        cubes = expect_cubes(image, cup, left)
        out['seen'], cubes = cubes[0], [under(cubes[0])]
        say(f'  쌓인 더미: 사진 ({out["seen"]["u"]:.0f}, {out["seen"]["v"]:.0f}), 높이를 감안한 매트 자리 ({cubes[0]["u"]:.0f}, {cubes[0]["v"]:.0f})')
        order = them.check(cubes, say)
        out['cube'] = order[0]
    if known and known.scattered:
        todo = way[:count if args.dry_run else 1]
    elif known:
        todo, high = [], [p['high'] for p in piles]
        for i in order[:count if args.dry_run else 1]:
            todo.append({**piles[i], 'high': high[i]})
            high[i] -= 1
    else:
        todo = [out['cube']] if left is None or not args.dry_run else order * 2
    for i, cube in enumerate(todo):
        poses = locate(cube, spots, say)
        if cube.get('high') == 2 or upper and i == 0:
            poses, legs = plan_upper(poses, taught, store.clear, start, limits, max_step, cfg, args.speed)
        else:
            legs = (plan_turned if cube.get('turn') else plan_pick)(poses, taught, store.clear, start, limits, max_step, cfg, args.speed)
        sk.limit_creep(legs, cfg, ref)
        if i == 0:
            out['legs'] = [tr.leg_summary(p) for p in legs]
        if args.dry_run:
            for p in legs:
                say(f'  통과: {p.cmd:<18} {p.duration:5.1f} s, 손가락 최저 {p.path["min_finger_mm"]:.0f} mm(모델)')
    if args.dry_run:
        if start is None:
            say('  리더 없이 켠 상태가 아니라 큐브 위 자세부터의 경로만 검사했습니다.')
        say('검사 통과. 아무것도 보내지 않았습니다.')
        return
    out['sent'], out['turn_deg'] = True, out['cube'].get('turn', 0)
    result.write(moved=True, resumable=False)
    out['done'] = run_pick_legs(link, legs, {'grasp': poses['grasp']['measured'][-1], 'lift': taught['lift']['measured'][-1]}, cfg, args.state_dir, store.set, say, ref)
    old, image = image, None
    try:
        image = photo(link, args.camera)
        store.picture(name.replace('.jpg', '_after.jpg'), image)
        after = cup.shift(image)
    except sk.SkillError as exc:            # the cube is in the cup: no picture is no failure of the pick
        after = None
        say(f'  끝난 뒤 사진을 찍지 못했습니다: {exc}')
    out['cup']['after_px'] = after
    if after is None:
        say('  주의: 끝난 뒤 컵 자리를 재지 못했습니다. 컵이 밀렸는지 눈으로 보세요.')
    else:
        if before is not None:
            moved = out['cup']['moved_px'] = [a - b for a, b in zip(after, before)]
            say(f'  컵이 이번에 밀린 거리: {cup.way(*moved)}')
        if math.hypot(*after) > limit:
            say(f'  다음 집기 전에 컵을 사진 기준 {cup.way(-after[0], -after[1])} 옮기세요')
    changed = out['cup']['changed_px'] = None if image is None else cup.changed(old, image)
    if changed is not None and changed <= CUP_SAME:
        raise CubeError(f'컵 안이 놓기 전과 똑같습니다(달라진 점 {changed}개, 큐브가 들어가면 {CUP_CHANGED} 이상). 큐브가 컵 밖으로 떨어졌는지, 집게에 남았는지 보세요')
    if changed is None or changed < CUP_CHANGED:
        words = '컵 안을 비교하지 못했습니다' if changed is None else f'컵 안이 달라졌는지 확실하지 않습니다(달라진 점 {changed}개, 큐브가 들어가면 {CUP_CHANGED} 이상)'
        say(f'  주의: {words}. 큐브가 들어갔는지 눈으로 보세요.')
        result.write(warnings=[*result.data['warnings'], words])
    else:
        say(f'  컵 안이 달라졌습니다(달라진 점 {changed}개). 큐브가 들어간 것으로 봅니다.')
    if known:
        i = known.took(order[0])
        if image is None:
            raise CubeError('끝난 뒤 사진이 없어 남은 더미를 확인하지 못했습니다')
        expect_cubes(image, cup, len(known.piles), after=True)
        out['in_cup'] = True
        known.see(image, cup, them.xy, taken=i)
        out['after'] = known.piles
        if known.piles:
            say(f'  남은 {"큐브" if known.scattered else "더미"}: ' + ', '.join(f'({p["u"]:.0f}, {p["v"]:.0f}) ' + ('' if known.scattered else f'{p["high"]}단, ') + f'자리 차이 {p["from_mm"]:.0f} mm' for p in known.piles))
    if left is not None and image is not None:
        rest = expect_cubes(image, cup, 1 if upper else left - 1, after=True)       # more: this one did not get into the cup
        if upper:
            out['lower_moved_mm'] = round(float(np.hypot(*(them.xy((rest[0]['u'], rest[0]['v'])) - them.xy((cube['u'], cube['v']))))), 1)
            say(f'  아래 큐브: ({rest[0]["u"]:.0f}, {rest[0]["v"]:.0f}). 어림한 처음 자리와 {out["lower_moved_mm"]:.0f} mm 차이(어림 오차 2 mm쯤 포함)')
    say('끝. 팔은 대기 자세에서 힘을 준 채 멈춰 있습니다.' + (' 큐브를 다시 놓고 ./omx cube pick' if left is None and not known else ''))


# ---------------------------------------------------------------- one cube on the other

SAME_WAY_DEG = 8.0       # the upper cube may be turned this much from the lower one before joint 5 is used
# Going up the arm hangs lower than on the way down (picks of 2026-12-26, lift: joint2 0.05, joint3 0.05 rad in all).
# Only for judging the arrival there; the command is not raised for it.
RISE_LAG = np.array([0.0, 0.015, 0.025, 0.0, 0.0])
CAMERA_MM = (500.0, 1000.0)  # height of the camera over the mat: not measured (see CAMERA_ABOVE_MM)
STACK_PX = 18.0          # after a stack the one cube seen lies this close to where the lower one was (parallax 3 to 10)


class Stack:
    """The legs that put cube a on cube b.

    Goals are MEASURED joints (encoders), not commands as in pick: when the fingers were closed on the mat the arm
    hung 10 to 17 mm below its command, in the air on the way down only 3 to 7. The command is the goal less the
    sag beside a cube, and for the last mm less the sag read just above b (hover). The hand keeps the pitch and
    joint 5 it had when it closed on a, so a stays level."""

    def __init__(self, a, b, spots, cup, clear, limits, max_step, cfg, speed=None):
        self.a, self.b, self.cup, self.clear = a, b, cup, clear
        self.limits, self.max_step, self.cfg, self.own = limits, max_step, cfg, cfg['stack']
        self.speed = cfg['replay']['speed'] if speed is None else speed
        self.slow = min(self.speed, self.own['speed'])
        self.fit = Fit(spots, choose_fit(spots)[0])
        self.mat = Mat(spots)
        self.uv = [(c['u'], c['v']) for c in (a, b)]
        self.poses, there = (locate(c, spots, lambda _: None) for c in (a, b))
        self.at_a, self.at_b = (np.array(p['grasp']['measured'][:sk.ARM_N]) for p in (self.poses, there))
        self.sag = [basis(uv)[0] @ self.fit.phase['at_cube']['sag'] for uv in self.uv]
        self.shut = tr.replay_command(self.poses['grasp']['command'], limits)[-1]
        self.held = self.poses['grasp']['measured'][-1]
        # How the lower cube lies against the hand that would grasp it, from the picture to the base frame.
        off, per_px = math.radians(turn(b['angle'], mean_turn([s['cube']['angle'] for s in spots]))), self.fit.phase['grasp']['xy'][1:3]
        x, y = np.array([math.cos(off), math.sin(off)]) @ per_px
        self.b_yaw = hand_yaw(self.at_b) + math.degrees(math.atan2(y, x) - math.atan2(per_px[0][1], per_px[0][0]))
        self.expected = self.expected_mm(spots)

    def expected_mm(self, spots) -> dict:
        """Standard error on b, along the fingers' axis and across it, from what is left over at the taught spots.

        The fingers centre a, so along their axis only the map at b counts. Across it a stays where it was in the
        hand: the map at b against that at a. worst: the largest error with a spot left out."""
        line = basis([(s['cube']['u'], s['cube']['v']) for s in spots])
        hands = np.array([arm_ik.fk(s['grasp']['measured'])['tcp_mm'] for s in spots])
        hat = line @ np.linalg.pinv(line)
        left = hands - hat @ hands
        yaw = math.radians(hand_yaw(self.at_b))
        axes = np.array([[math.cos(yaw), math.sin(yaw), 0], [-math.sin(yaw), math.cos(yaw), 0], [0, 0, 1]])
        sd = np.sqrt(((left @ axes.T) ** 2).sum(axis=0) / (len(spots) - line.shape[1]))
        inv, (a, b) = np.linalg.inv(line.T @ line), (basis(uv)[0] for uv in self.uv)
        along, across = sd[0] * math.sqrt(b @ inv @ b), sd[1] * math.sqrt((b - a) @ inv @ (b - a))
        out = left / (1.0 - np.diag(hat))[:, None]
        return {'mm': round(math.hypot(along, across), 1), 'along_mm': round(along, 1), 'across_mm': round(across, 1),
                'height_mm': round(sd[2] * math.sqrt((b - a) @ inv @ (b - a)), 1),
                'worst_mm': round(float(np.hypot(*out[:, :2].T).max()), 1)}

    def pose(self, xyz, pitch, roll, near, sag) -> dict:
        try:
            found = arm_ik._arm_solutions(*(np.asarray(xyz) / 1000.0), pitch, roll)
        except arm_ik.IKError as exc:
            raise CubeError(str(exc)) from None
        q = min((np.array(q) for q, _ in found), key=lambda q: np.abs(q - near).max())
        return {'command': [*(q - sag), self.shut], 'measured': [*q, self.held]}

    def over_b(self, held, up, sag) -> dict:
        """The hand with the bottom of a `up` mm over the top of b. held: the measured joints that hold a on the mat."""
        d = np.subtract(arm_ik.fk(held)['tcp_mm'], arm_ik.fk(self.at_a)['tcp_mm'])
        yaw = math.radians(hand_yaw(self.at_a))
        axis = np.array([math.cos(yaw), math.sin(yaw), 0.0])
        d -= axis * (d @ axis)          # the fingers take the cube along on their axis, not across it
        goal, pitch, roll = np.array(arm_ik.fk(self.at_b)['tcp_mm']) + d + (0, 0, CUBE_MM + up), sum(held[1:4]), held[4]
        near = np.array([self.at_b[0], *held[1:]])
        q = self.pose(goal, pitch, roll, near, sag)
        self.turned = turn(hand_yaw(q['measured']), self.b_yaw)
        if abs(self.turned) > SAME_WAY_DEG:
            roll += math.radians(self.turned - math.copysign(SAME_WAY_DEG, self.turned))        # the hand points down: joint 5 turns it back
            q = self.pose(goal, pitch, roll, near, sag)
            self.turned = turn(hand_yaw(q['measured']), self.b_yaw)
        return q

    @staticmethod
    def rising(pose) -> dict:
        return {**pose, 'measured': [*(np.array(pose['measured'][:sk.ARM_N]) + RISE_LAG), pose['measured'][-1]]}

    def line(self, label, at, make, ups, speed, gripper=None):
        """Legs through make(up) for every height of ups: short ones, so that the hand goes straight."""
        legs = []
        for i, up in enumerate(ups):
            name = label if i == len(ups) - 1 else f'{label} {i + 1}'
            legs.append(self.leg(name, legs[-1].target if legs else at, make(up), self.shut if gripper is None else gripper, speed))
        return legs

    def leg(self, label, at, pose, gripper, speed, judged=None, cfg=None):
        return one_leg(label, at, pose, gripper, self.cup, self.limits, self.max_step, cfg or self.cfg, speed, judged)

    def ups(self, a, b):
        n = max(1, math.ceil(abs(b - a) / self.own['step_mm'] - 1e-9))
        return [a + (b - a) * (i + 1) / n for i in range(n)]

    def take(self, start) -> list:
        """To a and closed on it, as pick does."""
        # plan_replay looks for the cup by a pose; the cup checks are made here instead, with or without a cup.
        legs = tr.plan_replay(self.poses, start, self.limits, self.max_step, self.cfg, self.speed, last='grasp')
        for p in legs:
            if self.cup is not None:
                samples = sk.path_samples(p.start, p.target, self.cfg['move']['path_step_rad'])
                if tr.cup_low(samples, self.cup[0], self.cfg['replay']['cup_radius_mm']).min() < self.cup[1]:
                    raise sk.SkillError('path', f'{p.cmd}: 컵 자리 위를 낮게 지나 컵을 칠 수 있습니다')
        return legs

    def carry(self, at, held) -> list:
        """Straight up, over b, straight down to just above it."""
        xyz, high = np.array(arm_ik.fk(held)['tcp_mm']), self.own['carry_mm']
        legs = self.line('들기', at, lambda up: self.rising(self.pose(xyz + (0, 0, up), sum(held[1:4]), held[4], np.array(held), self.sag[0])),
                         self.ups(0.0, CUBE_MM + high), self.speed)
        legs.append(self.leg('받칠 큐브 위', legs[-1].target, self.rising(self.over_b(held, high, self.sag[1])), self.shut, self.speed))
        hover = self.own['clearance_mm'] + self.own['hover_mm']
        return legs + self.line('내리기', legs[-1].target, lambda up: self.over_b(held, up, self.sag[1]), self.ups(high, hover), self.slow)

    def put(self, at, held, sag) -> list:
        """The last mm, let go, straight up, back to the clear pose. sag: measured less command just above b."""
        low, high = self.own['clearance_mm'], self.own['carry_mm']
        legs = self.line('놓는 자리', at, lambda up: self.over_b(held, up, sag), [low], self.slow)
        opened = self.held + self.cfg['pick']['open_by_rad']
        near = {**self.cfg, 'arrive': {**self.cfg['arrive'], 'gripper_tolerance_rad':
                                       min(self.cfg['arrive']['gripper_tolerance_rad'], self.cfg['pick']['open_by_rad'] / 2)}}
        legs.append(self.leg('release', legs[-1].target, self.over_b(held, low, sag), opened, self.slow, opened, near))
        legs += self.line('올라오기', legs[-1].target, lambda up: self.rising(self.over_b(held, up, sag)), self.ups(low, CUBE_MM + high), self.slow, opened)
        legs.append(self.leg('대기 자세(돌아오기)', legs[-1].target, self.clear, opened, self.speed))
        wide = tr.replay_command(self.clear['command'], self.limits)[-1]
        if wide > opened:
            legs.append(self.leg('집게 벌리기', legs[-1].target, self.clear, wide, self.speed))
        return legs

    def room(self, legs, poses, last='grasp', high=CUBE_MM):
        """Refuses legs on which the hand, or a in it, comes close to b (or to the two on each other) on its side."""
        other = basis(self.uv[1], self.fit.quadratic)[0] @ self.fit.phase['grasp']['xy']
        mm, name = beside_mm(legs, poses, other, self.mat, high, last)
        if mm < BESIDE_MM:
            raise CubeError(f'{name} 에서 받칠 큐브와 {mm:.0f} mm 까지 가까워집니다(필요 {BESIDE_MM:.0f} mm)', {'near_mm': round(mm, 1)})
        return mm

    def check(self, start) -> list:
        """All legs with the poses expected, checked. The later ones are made again from what is measured."""
        take = self.take(start)
        self.near = self.room(take, None)
        held = self.at_a
        carry = self.carry(take[-1].target, held)
        self.check_carry(take[-1], carry, held)
        put = self.put(carry[-1].target, held, self.sag[1])
        self.check_put(put)
        return take + carry + put

    def check_carry(self, grasp, carry, held):
        over = [p.cmd for p in carry].index('받칠 큐브 위') + 1
        self.near = min(self.near, self.room([grasp, *carry[:over]], {'grasp': {'command': [*(np.array(held[:sk.ARM_N]) - self.sag[0]), self.shut]}},
                                             '받칠 큐브 위'))

    def check_put(self, put):
        self.room([p for p in put if p.cmd in ('대기 자세(돌아오기)', '집게 벌리기')], None, high=2 * CUBE_MM)


def choose_stack(cubes, start, make, say) -> tuple['Stack', list]:
    """(Stack, legs) of the better way round: both are planned, the one with the smaller expected error is taken."""
    good, why = [], []
    for a, b in (cubes, cubes[::-1]):
        words = f'({a["u"]:.0f}, {a["v"]:.0f}) 을 ({b["u"]:.0f}, {b["v"]:.0f}) 위에'
        try:
            s = make(a, b)
            good.append((s, s.check(start)))
            say(f'  {words}: 통과, 예상 어긋남 {s.expected["mm"]:.1f} mm(표준오차), 옆 여유 '
                + ('충분' if math.isinf(s.near) else f'{s.near:.0f} mm'))
        except sk.SkillError as exc:
            why.append(f'{words}: {exc.detail}')
            say(f'  {why[-1]}')
    if not good:
        raise CubeError('두 방향 모두 안전하지 않습니다. ' + '; '.join(why) + '. 파란 선 안에서 두 큐브를 팔에서 멀어지는 방향(사진의 위아래)으로 가운데끼리 5 cm 떼어 놓으세요')
    return min(good, key=lambda g: g[0].expected['mm'])


def stacked(image, b, cup) -> dict:
    """What the picture says after a stack. CubeError when it does not show one cube where b was."""
    cubes = cup.outside(image, find_cubes(image)) if cup.shift(image) else find_cubes(image)
    where = ', '.join(f'({c["u"]:.0f}, {c["v"]:.0f})' for c in cubes) or '없음'
    if len(cubes) != 1:
        raise CubeError(f'사진에 큐브가 하나로 보여야 하는데 {len(cubes)}개입니다: {where}. '
                        + ('위 큐브가 떨어진 것 같습니다' if cubes else '쌓였는지 눈으로 보세요'))
    c = cubes[0]
    moved = np.array([c['u'] - b['u'], c['v'] - b['v']])
    if math.hypot(*moved) > STACK_PX:
        raise CubeError(f'큐브가 받칠 큐브 자리가 아닌 {where} 에 보입니다. 쌓이지 않은 것 같습니다')
    # The upper cube is CUBE_MM nearer to the camera: seen further out from the point below it.
    away = np.subtract((b['u'], b['v']), CAMERA_FOOT_PX)
    off = [moved - away * CUBE_MM / (h - 2 * CUBE_MM) for h in CAMERA_MM]
    mm = [float(math.hypot(*o)) * CUBE_MM / b['side'] for o in off]
    return {'seen': {k: c[k] for k in ('u', 'v', 'angle', 'side')}, 'moved_px': [round(float(m), 1) for m in moved],
            'off_px': [[round(float(v), 1) for v in o] for o in off], 'off_mm_rough': [round(min(mm), 1), round(max(mm), 1)]}


def stack(args, link, store, limits, max_step, cfg, say, out) -> None:
    """One of the two cubes on the mat onto the other. The first failure stops it."""
    spots, taught = usable_spots(store), tr.load_poses(args.dir, store.set)
    if 'above_cup' not in taught or store.clear is None:
        raise sk.SkillError('not_taught', 'above_cup(./omx teach) 과 대기 자세(./omx cube teach 1)가 필요합니다')
    speed = cfg['replay']['speed'] if args.speed is None else args.speed
    if args.dry_run:
        measured = sk.wait_inputs(link, cfg)
        ready = sk.gate_problem(link.gate_state()) is None
    else:
        measured, ready = sk.preflight(link, cfg), True
    ring, limit = Cup(store, spots, taught), cfg['pick']['cup_moved_px']
    at_cup = cup_of(move_above_cup(taught, limits, cfg, lambda _: None, {}), limits, cfg)

    def two(image) -> tuple[list[dict], object]:
        """The two cubes and the cup to keep clear of, None without one in the picture."""
        check_camera(store, image, say)
        seen = ring.check(image, limit, say, last=False) is not None
        cubes = ring.outside(image, find_cubes(image)) if seen else find_cubes(image)
        if len(cubes) != 2:
            where = ', '.join(f'({c["u"]:.0f}, {c["v"]:.0f})' for c in cubes) or '없음'
            raise CubeError(f'매트에 큐브가 2개 있어야 하는데 {len(cubes)}개 보입니다: {where}. 팔이나 손이 가리지 않는지 보세요')
        return cubes, at_cup if seen else None

    def maker(cup):
        return lambda a, b: Stack(a, b, spots, cup, store.clear, limits, max_step, cfg, args.speed)
    start, ref = tr.replay_command(store.clear['command'], limits), None
    if ready:
        saved = sk.read_saved(args.state_dir, store.set)
        start, arm_from = sk.choose_start(measured, saved, cfg['arrive']['tolerance_rad'] / 2, tr.START_FROM_COMMAND_RAD)
        start, gripper_from = sk.keep_gripper(start, measured, saved, cfg['arrive']['gripper_tolerance_rad'])
        ref = sk.saved_overlap_ref(saved, arm_from, gripper_from)
        if max(abs(a - b) for a, b in zip(measured[:sk.ARM_N], store.clear['measured'])) > AT_CLEAR_RAD:
            cubes, _ = two(photo(link, args.camera))        # before anything moves
            # The arm may hide the cup here: this leg keeps clear of its taught place anyway.
            first = one_leg('대기 자세', start, store.clear, sk.kept_gripper(start, limits, cfg), at_cup, limits, max_step, cfg, speed)
            next_ref = sk.limit_creep([first], cfg, ref)
            choose_stack(cubes, first.target, maker(at_cup), lambda _: None)
            mat, fit = Mat(spots), Fit(spots, choose_fit(spots)[0])
            for c in cubes:
                if beside_mm([first], None, basis((c['u'], c['v']), fit.quadratic)[0] @ fit.phase['grasp']['xy'], mat)[0] < BESIDE_MM:
                    raise CubeError(f'대기 자세로 비키는 길이 큐브 ({c["u"]:.0f}, {c["v"]:.0f}) 를 낮게 지납니다. 그 큐브를 치우고 하세요')
            if args.dry_run:
                say(f'  통과: 대기 자세로 먼저 비킴 {first.duration:.1f} s')
            else:
                tr.run_legs(link, [first], cfg, args.state_dir, store.set, say, ref)
            start, ref = first.target, next_ref
    image = photo(link, args.camera)
    name = f'stack_{time.strftime("%Y%m%d-%H%M%S")}.jpg'
    out['picture'] = store.picture(name, draw(image, find_cubes(image), hull_of(spots)))
    say(f'  사진: taught/{store.set}.cube/{name}')
    cubes, cup = two(image)
    out['cup_seen'] = cup is not None
    if cup is None:
        say('  주의: 사진에 컵이 없어 컵과 부딪히는 검사를 하지 않습니다. 실제로 컵이 있으면 치우세요.')
    s, legs = choose_stack(cubes, start, maker(cup), say)
    sk.limit_creep(legs, cfg, ref)
    out.update(a=s.a, b=s.b, expected=s.expected, turned_deg=round(s.turned, 1), beside_mm=None if math.isinf(s.near) else round(s.near, 1),
               legs=[tr.leg_summary(p) for p in legs])
    say(f'  집을 큐브 ({s.a["u"]:.0f}, {s.a["v"]:.0f}) → 받칠 큐브 ({s.b["u"]:.0f}, {s.b["v"]:.0f}). 예상 어긋남 {s.expected["mm"]:.1f} mm'
        f'(표준오차, 큐브 반 폭 {CUBE_MM / 2:.1f}), 높이 {s.expected["height_mm"]:.1f} mm, 두 큐브 방향 차이 {s.turned:+.0f}°')
    if args.dry_run:
        for p in legs:
            say(f'  통과: {p.cmd:<18} {p.duration:5.1f} s, 손가락 최저 {p.path["min_finger_mm"]:.0f} mm(모델)')
        say('검사 통과. 아무것도 보내지 않았습니다.' + ('' if ready else ' 리더 없이 켠 상태가 아니라 대기 자세부터 검사했습니다.'))
        return
    out['done'] = done = []

    def go(part):
        """Run legs; the cube must still be between the fingers at the end when they were shut."""
        nonlocal ref
        next_ref = sk.limit_creep(part, cfg, ref)
        try:
            done.extend(tr.run_legs(link, part, cfg, args.state_dir, store.set, say, ref))
        except sk.SkillError as exc:
            exc.extra['done'] = done + exc.extra.get('done', [])
            raise
        ref = next_ref
        q = done[-1]['final_q']
        if part[-1].target[-1] == s.shut and q[-1] < tr.empty_below(s.held, s.shut):
            raise CubeError('집게가 비어 있습니다. 큐브를 쥐지 못했거나 놓쳤습니다', {'failed_step': part[-1].cmd, 'done': done})
        return np.array(q[:sk.ARM_N])

    def again(plan):
        """A later part made from what was measured. A refusal leaves the arm holding the cube where it is."""
        try:
            return plan()
        except sk.SkillError as exc:
            exc.extra.update(failed_step=done[-1]['step'], done=done)
            raise
    n = [p.cmd for p in legs].index('grasp') + 1
    held = go(legs[:n])

    def carry_again():
        part = s.carry(legs[n - 1].target, held)
        s.check_carry(legs[n - 1], part, held)
        return part
    carry = again(carry_again)
    lift = [p.cmd for p in carry].index('들기') + 1
    go(carry[:lift])
    hover = go(carry[lift:])
    sag = hover - np.array(carry[-1].target[:sk.ARM_N])

    def put_again():
        part = s.put(carry[-1].target, held, sag)
        s.check_put(part)
        return part
    put = again(put_again)
    go(put)
    low = next(d for d in done if d['step'] == '놓는 자리')
    goal = s.over_b(held, cfg['stack']['clearance_mm'], sag)['measured']
    miss = np.subtract(arm_ik.fk(low['final_q'])['tcp_mm'], arm_ik.fk(goal)['tcp_mm'])
    out.update(hover_sag_rad=sk._r(sag), put_miss_mm=[round(float(v), 1) for v in miss])
    say(f'  놓은 자리와 목표의 차이(관절 값) x {miss[0]:+.1f}, y {miss[1]:+.1f}, z {miss[2]:+.1f} mm' + (
        '. 목표보다 높이 멈춘 것은 아래 큐브에 먼저 닿았다는 뜻일 수 있습니다' if miss[2] > 2.0 else ''))
    image = photo(link, args.camera)
    store.picture(name.replace('.jpg', '_after.jpg'), image)
    out['after'] = after = stacked(image, s.b, ring)
    say(f'  사진: 받칠 큐브 자리에 하나로 보입니다. 어긋남 약 {after["off_mm_rough"][0]:.0f}~{after["off_mm_rough"][1]:.0f} mm'
        '(어림. 카메라 높이를 몰라 시차를 범위로 뺌). 쌓였는지 눈으로도 보고 자로 재세요.')
    say('끝. 팔은 대기 자세에서 힘을 준 채 멈춰 있습니다.')


def records(out) -> list[dict]:
    """The lines of <set>.pick.jsonl: one per cube. What stopped the run belongs to its last cube."""
    if not out.get('picks'):
        return [out]
    whole = {k: v for k, v in out.items() if k != 'picks'}
    done = {k: whole[k] for k in ('cmd', 'set', 'count', 'stacked', 'piles', 'on_mat') if k in whole}
    *before, last = out['picks']
    return [{**done, **p} for p in before] + [{**whole, **last, 'ok': out['ok']}]


# ---------------------------------------------------------------- command line

def parse_args(argv):
    p = argparse.ArgumentParser(prog='./omx cube')
    sub = p.add_subparsers(dest='cmd', required=True)
    tmp = os.path.join(tempfile.gettempdir(), 'omx')
    for name in ('teach', 'fit', 'pick', 'stack'):
        s = sub.add_parser(name)
        s.add_argument('--set', help='configs/sets.yaml 의 세트 이름(기본: 하나뿐인 세트)')
        s.add_argument('--config')
        s.add_argument('--gate-config')
        s.add_argument('--sets-file', default=sk.SETS_FILE)
        s.add_argument('--dir', default=os.path.join(tmp, 'taught'))
        s.add_argument('--state-dir', default=tmp)
        s.add_argument('--camera', default='top')
        if name == 'teach':
            s.add_argument('spot', nargs='?', type=int, help='이 자리만 (다시) 가르친다')
            s.add_argument('--spots', type=int, default=SPOTS, help=f'가르칠 자리 수(기본 {SPOTS})')
            s.add_argument('--delete', metavar='N', help='자리 하나를 지운다. all = 전부(카메라가 움직였을 때)')
        elif name in ('pick', 'stack'):
            s.add_argument('--dry-run', action='store_true', help='사진과 계산, 검사만 하고 보내지 않는다')
            s.add_argument('--speed', type=float, help='팔 관절 속도 rad/s (기본 replay.speed)')
        if name == 'pick':
            s.add_argument('--count', type=lambda v: v if v == 'rest' else int(v), choices=(*range(1, MAX_COUNT + 1), 'rest'),
                           help='매트 위 큐브 수(기본 1). 하나씩 모두 넣는다. rest = 앞 실행이 남긴 큐브에서 이어서')
            s.add_argument('--turn', type=int, choices=TURNS, help='집게를 이만큼 돌려서만 집는다(--piles, --stacked 에는 없음). 없으면 --count 는 스스로 고르고 하나일 때는 0')
            s.add_argument('--stacked', type=int, choices=(2,), help='위로 쌓인 큐브 두 개를 위부터 넣는다(--count 와 함께 쓰지 않는다)')
            s.add_argument('--piles', type=lambda v: v if v == 'rest' else int(v), choices=(*range(1, MAX_PILES + 1), 'rest'),
                           help='더미 수. rest = 앞 실행이 남긴 더미에서 이어서')
            s.add_argument('--high', type=int, choices=(1, 2), help='새 더미의 단수(기본 2, 모든 더미가 같아야 한다)')
            s.add_argument('--take', type=int, metavar='N', help='그 가운데 N개만 넣는다(기본 전부)')
            s.add_argument('--json', action='store_true', help='마지막 줄에 결과를 JSON 한 줄로 쓴다')
    args = p.parse_args(argv)
    if args.cmd == 'pick':
        if sum(v is not None for v in (args.stacked, args.count, args.piles)) > 1:
            p.error('--stacked, --count, --piles 는 함께 쓰지 않습니다')
        if args.piles is None and args.high is not None:
            p.error('--high 는 --piles 와 함께 씁니다')
        if args.piles is None and args.count is None and args.take is not None:
            p.error('--take 는 --count 나 --piles 와 함께 씁니다')
        if args.turn is not None and (args.piles or args.stacked):
            p.error('--turn 은 --piles, --stacked 와 함께 쓰지 않습니다')
        if args.piles == 'rest' and args.high is not None:
            p.error('--piles rest 의 단수는 앞 실행의 기록을 씁니다. --high 를 빼세요')
        if args.take is not None and args.take < 1:
            p.error('--take 는 1부터입니다')
        args.count, args.high = args.count or 1, args.high or 2
    if args.cmd == 'teach' and args.spot is not None and args.spot < 1:
        p.error('자리 번호는 1부터입니다')
    return args


def make_link(set_name, motion, camera):  # pragma: no cover - needs ROS
    class Link(sk.RosLink):
        name = 'cube_map'
    try:
        return Link(set_name, (camera,), motion=motion)
    except ImportError as exc:
        raise sk.SkillError('ros', f'{exc}. ./omx 로 실행하세요') from None


def run(argv, term, link_factory=make_link) -> tuple[int, dict]:
    args = parse_args(argv)
    out: dict = {'cmd': args.cmd, 'ok': False, 'time': time.strftime('%Y-%m-%d %H:%M:%S')}
    link = result = code = None         # code stays None in a crash: the result file then stays at running
    moving = args.cmd in ('pick', 'stack') and not args.dry_run
    try:
        set_name, cameras = sk.set_cameras(args.set, args.sets_file)
        out['set'] = set_name
        if args.cmd == 'pick':
            result = Result(args.dir, set_name, not args.dry_run)
            if 'rest' in (args.piles, args.count):
                scattered = args.piles is None
                result.stands(Known(0, 0, result.last(scattered)['piles'], scattered))
        store = Store(args.dir, set_name)
        cfg = sk.load_config(set_name, args.config)
        limits, max_step, _ = sk.load_gate_values(set_name, args.gate_config)
        if args.cmd == 'fit':
            report_fit(store, tr.load_poses(args.dir, set_name), limits, max_step, cfg, term.say, out)
        elif args.cmd == 'teach' and args.delete is not None:
            gone = sorted(store.spots) if args.delete == 'all' else [n for n in store.spots if str(n) == args.delete]
            if not gone:
                raise CubeError(f'지울 자리 {args.delete} 이 없습니다. 있는 자리: {", ".join(map(str, sorted(store.spots))) or "없음"}')
            for n in gone:
                store.backup(n)
                del store.spots[n]
            if not store.spots:
                store.clear = None
            store.write()
            term.say(f'지운 자리: {", ".join(map(str, gone))} (자세는 백업). 남은 자리 {len(store.spots)}곳')
        else:
            if args.camera not in cameras:
                raise sk.SkillError('config', f'configs/sets.yaml 에 카메라 {args.camera!r} 가 없습니다')
            link = link_factory(set_name, moving, args.camera)
            if args.cmd == 'pick':
                pick(args, link, store, limits, max_step, cfg, term.say, out, result)
            elif args.cmd == 'stack':
                stack(args, link, store, limits, max_step, cfg, term.say, out)
            elif not teach(args, link, term, store, limits, max_step, cfg):
                return sk.EXIT_REFUSED, out
        out['ok'], code = True, sk.EXIT_OK
        return code, out
    except sk.SkillError as exc:
        out.update(exc.extra)
        code = exc.exit_code
        out['error'] = {'code': exc.code, 'detail': exc.detail}
        term.say(f'멈춤: {exc}')
        if 'failed_step' in exc.extra:
            term.say(f'  {exc.extra["failed_step"]} 에서 멈췄고 더 보내지 않습니다. 팔은 그 자리에 힘을 준 채 있습니다. '
                     f'다시 하려면 큐브를 놓고 ./omx cube {args.cmd}, 끄려면 손으로 받치고 ./omx stop')
        elif moving:
            term.say('  더 보내지 않습니다. 팔은 지금 자리에 힘을 준 채 있습니다.')
        return code, out
    except KeyboardInterrupt:
        code = 130
        out['error'] = {'code': 'interrupted'}
        term.say('\n그만둡니다.' + (' 더 보내지 않습니다. 팔은 그 자리에 힘을 준 채 있습니다.' if moving else ''))
        return 130, out
    finally:
        if args.cmd == 'pick' and code is not None:
            result = result or Result(args.dir, out.get('set', args.set or 'unknown'), False)
            try:
                result.write(state='done' if code == 0 else 'stopped', ok=code == 0, exit=code, error=out.get('error'))
            except OSError as exc:
                term.say(f'결과를 쓰지 못했습니다: {exc}')
            out['result'] = result.data
        if link is not None:
            try:
                link.close()
            except Exception as exc:  # noqa: BLE001 - the result stands; Zenoh may time out closing
                print(f'cube_map: ROS close: {exc}', file=sys.stderr)


def main(argv=None) -> int:
    argv = sys.argv[1:] if argv is None else argv
    args = parse_args(argv)
    # As teach_replay: ROS and Zenoh log to standard output, which goes to standard error here.
    sys.stdout.flush()
    term = tr.Terminal(os.fdopen(os.dup(1), 'w', encoding='utf-8'))
    os.dup2(2, 1)
    code, out = run(argv, term)
    out['exit'], result = code, out.pop('result', None)
    if args.cmd in ('pick', 'stack') and not args.dry_run:
        try:
            os.makedirs(args.dir, exist_ok=True)
            with open(os.path.join(args.dir, f'{out.get("set", "unknown")}.{args.cmd}.jsonl'), 'a', encoding='utf-8') as f:
                f.writelines(json.dumps(line, ensure_ascii=False) + '\n' for line in records(out))
        except OSError as exc:
            term.say(f'기록을 쓰지 못했습니다: {exc}')
    if getattr(args, 'json', False):
        term.say(json.dumps(result, ensure_ascii=False))
    return code


if __name__ == '__main__':
    sys.exit(main())
