#!/usr/bin/env python3
"""파이프라인 시험용 omx_dual LeRobot 데이터셋을 만든다(실제 시연이 아니다).

PLAN.md 3.5절 배치(팔로워 1번 관절 축 간격 300 mm, 수건 300 x 200 mm, 가까운 변이 축에서 150 mm 앞)에서
두 팔이 먼 변을 당겨 반 접기(T1)를 하고, T2면 한 팔씩 3단 접기를 이어서 하는 궤적을 만든다.
관절 값은 간단한 평면 역기구학으로 만든 값이라 실제 OMX 관절과 맞지 않는다. 실제 팔로 보내지 않는다.
수건 자리를 에피소드마다 흩뜨려, 정책이 영상을 봐야 맞출 수 있게 한다.

    learning/.venv/bin/python learning/make_synthetic_dataset.py --root <출력 폴더> --episodes 40 --task T1

한 팔(--task ICE): 한 팔(omx_<세트>, 6관절)이 작업대 위 얼음 모형을 집어 고정된 컵에 넣는다.
카메라는 sets.yaml의 cameras(예: top, wrist)다. 세트 이름은 --set, 없으면 sets.yaml에 하나뿐인 세트.
얼음 자리를 에피소드마다 약 10 x 10 cm(기획 D3 제안) 안에서 흩뜨린다.

    learning/.venv/bin/python learning/make_synthetic_dataset.py --root <출력 폴더> --episodes 20 --task ICE
"""

from __future__ import annotations

import argparse
import math
import os
import shutil
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from omx_lerobot import (  # noqa: E402
    ACTION_KEY,
    IMAGE_KEYS,
    JOINTS,
    SINGLE_ARM_TASKS,
    STATE_KEY,
    TASKS,
    dual_feature_names,
    load_sets,
    single_layout,
)

FPS = 15
H, W = 240, 320
BASES = {'left': (-150.0, 0.0), 'right': (150.0, 0.0)}  # mm, 작업대 좌표. +Y가 조작자에게서 먼 쪽
TOWEL = (300.0, 200.0)
NEAR_Y = 150.0
L1_H, L2, L3, L4 = 77.0, 130.0, 124.0, 126.0  # 어깨 높이, 링크 길이(근사)
HOME = {'left': (-150.0, 120.0, 80.0), 'right': (150.0, 120.0, 80.0)}
OPEN, CLOSED = 1.0, 0.0


def ik(arm: str, x: float, y: float, z: float, grip: float) -> list[float]:
    """손끝 (x, y, z) mm를 근사 관절 값(rad)으로 바꾼다. 그리퍼는 닿는 한 가장 아래를 향하게 한다."""
    return ik_from(BASES[arm], x, y, z, grip, arm)


def ik_from(base: tuple[float, float], x: float, y: float, z: float, grip: float, label: str = 'arm') -> list[float]:
    """1번 관절 축이 base (x, y) mm에 있는 팔의 근사 역기구학."""
    bx, by = base
    dx, dy = x - bx, y - by
    q1 = math.atan2(-dx, dy)  # 1번 관절 0 = +Y(작업 방향), 반시계가 +
    r = math.hypot(dx, dy)
    reach = 0.97 * (L2 + L3)
    for deg in range(90, -31, -1):  # 아래로 90°부터 위로 30°까지
        phi = math.radians(deg)
        wr, wz = r - L4 * math.cos(phi), z + L4 * math.sin(phi) - L1_H
        d = math.hypot(wr, wz)
        if d <= reach:
            break
    else:
        raise ValueError(f'{label} 팔이 닿지 않는 점입니다: ({x:.0f}, {y:.0f}, {z:.0f})')
    c3 = (d * d - L2 * L2 - L3 * L3) / (2 * L2 * L3)
    q3e = math.acos(max(-1.0, min(1.0, c3)))
    a2 = math.atan2(wz, wr) + math.atan2(L3 * math.sin(q3e), L2 + L3 * math.cos(q3e))
    q2 = math.pi / 2 - a2           # 수직에서 앞으로 기운 각
    q3 = q3e - math.pi / 2          # 팔꿈치
    q4 = phi - (a2 - q3e)           # 손목: 그리퍼 아래 방향 각 맞추기
    return [q1, q2, q3, q4, 0.0, grip]


def smooth(t: float) -> float:
    t = min(1.0, max(0.0, t))
    return t * t * (3 - 2 * t)


def keyframes(task: str, cx: float, cy: float) -> list[tuple[float, dict[str, tuple[float, float, float, float]], str]]:
    """(지속 초, 팔별 (x, y, z, 그리퍼), 구간 이름) 목록. cx, cy는 수건 중심의 흩뜨림."""
    w, h = TOWEL
    near, far = NEAR_Y + cy, NEAR_Y + h + cy
    lx, rx = -w / 2 + cx, w / 2 + cx
    home = {a: (*HOME[a], OPEN) for a in HOME}
    k = [(0.6, home, 'start')]

    def both(lp, rp, dur, name):
        k.append((dur, {'left': lp, 'right': rp}, name))

    both((lx + 15, far - 10, 40, OPEN), (rx - 15, far - 10, 40, OPEN), 2.0, 'reach_far')
    both((lx + 15, far - 10, 0, OPEN), (rx - 15, far - 10, 0, OPEN), 0.7, 'descend')
    both((lx + 15, far - 10, 0, CLOSED), (rx - 15, far - 10, 0, CLOSED), 0.5, 'grasp')
    mid = (near + far) / 2
    both((lx + 15, mid + 20, 70, CLOSED), (rx - 15, mid + 20, 70, CLOSED), 1.2, 'lift_carry')
    both((lx + 15, near + 8, 10, CLOSED), (rx - 15, near + 8, 10, CLOSED), 1.2, 'lay_down')
    both((lx + 15, near + 8, 10, OPEN), (rx - 15, near + 8, 10, OPEN), 0.5, 'release')
    both((lx + 15, near + 8, 50, OPEN), (rx - 15, near + 8, 50, OPEN), 0.5, 'retreat')
    if task == 'T2':
        fy = (near + mid) / 2
        third = w / 3
        L, R = home['left'], home['right']
        r_wait = (rx - 15, near + 8, 50, OPEN)
        k.append((1.5, {'left': (lx + 10, fy, 40, OPEN), 'right': R}, 'left_reach'))
        k.append((0.6, {'left': (lx + 10, fy, 0, OPEN), 'right': R}, 'left_descend'))
        k.append((0.5, {'left': (lx + 10, fy, 0, CLOSED), 'right': R}, 'left_grasp'))
        k.append((1.0, {'left': (lx + third, fy, 70, CLOSED), 'right': R}, 'left_carry'))
        k.append((1.0, {'left': (lx + 2 * third - 10, fy, 10, CLOSED), 'right': R}, 'left_lay'))
        k.append((0.5, {'left': (lx + 2 * third - 10, fy, 10, OPEN), 'right': R}, 'left_release'))
        k.append((1.2, {'left': L, 'right': R}, 'left_home'))
        k.append((1.5, {'left': L, 'right': (rx - 10, fy, 40, OPEN)}, 'right_reach'))
        k.append((0.6, {'left': L, 'right': (rx - 10, fy, 0, OPEN)}, 'right_descend'))
        k.append((0.5, {'left': L, 'right': (rx - 10, fy, 0, CLOSED)}, 'right_grasp'))
        k.append((1.0, {'left': L, 'right': (rx - third, fy, 70, CLOSED)}, 'right_carry'))
        k.append((1.0, {'left': L, 'right': (rx - 2 * third + 10, fy, 18, CLOSED)}, 'right_lay'))
        k.append((0.5, {'left': L, 'right': (rx - 2 * third + 10, fy, 18, OPEN)}, 'right_release'))
        del r_wait
    k.append((1.5, home, 'home'))
    return k


def rollout(task: str, rng: np.random.Generator) -> tuple[list[dict[str, tuple]], dict[str, float]]:
    """프레임마다 팔별 손끝 (x, y, z, 그리퍼)와 수건 초기 자리를 돌려준다."""
    cx, cy = rng.uniform(-20, 20), rng.uniform(-15, 15)
    ks = keyframes(task, cx, cy)
    frames: list[dict[str, tuple]] = []
    prev = ks[0][1]
    for dur, target, _ in ks:
        dur *= rng.uniform(0.85, 1.2)  # 시연마다 빠르기가 다르다
        n = max(1, round(dur * FPS))
        for i in range(1, n + 1):
            s = smooth(i / n)
            frames.append({a: tuple(p + (q - p) * s for p, q in zip(prev[a], target[a])) for a in prev})
        prev = target
    return frames, {'cx': cx, 'cy': cy}


class Towel:
    """잡힌 변이 손끝을 따라가는 단순한 수건 상태(위에서 본 사각형 + 접힌 덮개)."""

    def __init__(self, cx: float, cy: float):
        w, h = TOWEL
        self.near, self.far0 = NEAR_Y + cy, NEAR_Y + h + cy
        self.far = self.far0
        self.left0, self.right0 = -w / 2 + cx, w / 2 + cx
        self.left, self.right = self.left0, self.right0
        self.held = {'left': None, 'right': None}

    def step(self, tips: dict[str, tuple]) -> None:
        for arm, (x, y, z, g) in tips.items():
            if g < 0.5 and z < 12 and self.held[arm] is None:
                if abs(y - self.far) < 25:
                    self.held[arm] = 'far'
                elif arm == 'left' and abs(x - self.left) < 25:
                    self.held[arm] = 'left'
                elif arm == 'right' and abs(x - self.right) < 25:
                    self.held[arm] = 'right'
            elif g >= 0.5:
                self.held[arm] = None
        ys = [tips[a][1] for a in tips if self.held[a] == 'far']
        if ys:
            self.far = float(np.mean(ys))
        if self.held['left'] == 'left':
            self.left = tips['left'][0]
        if self.held['right'] == 'right':
            self.right = tips['right'][0]


def _px(x: float, y: float) -> tuple[int, int]:
    return int(H - 1 - (y + 50) / 500 * H), int((x + 250) / 500 * W)


def _rect(img, x0, x1, y0, y1, color):
    r1, c0 = _px(min(x0, x1), max(y0, y1))
    r0, c1 = _px(max(x0, x1), min(y0, y1))
    img[max(r1, 0):max(r0, 0) + 1, max(c0, 0):max(c1, 0) + 1] = color


def _dot(img, r, c, rad, color):
    rr, cc = np.ogrid[:img.shape[0], :img.shape[1]]
    img[(rr - r) ** 2 + (cc - c) ** 2 <= rad * rad] = color


GRIP_COLOR = {'left': (220, 60, 60), 'right': (60, 90, 220)}


def render_top(t: Towel, tips) -> np.ndarray:
    img = np.full((H, W, 3), (40, 45, 50), np.uint8)
    mid = (t.near + t.far0) / 2
    lo, hi = min(t.left0, t.right0), max(t.left0, t.right0)
    left_fold, right_fold = lo + (hi - lo) / 3, hi - (hi - lo) / 3
    bottom_hi = max(min(t.far0, max(t.far, mid)), mid) if t.far < t.far0 else t.far0
    x0 = left_fold if t.left > left_fold + 5 else lo
    x1 = right_fold if t.right < right_fold - 5 else hi
    _rect(img, x0, x1, t.near, bottom_hi, (225, 215, 190))
    if t.far < t.far0 - 2:  # 반 접기 덮개
        _rect(img, x0, x1, min(t.far, mid), mid, (190, 175, 145))
    if t.left > lo + 2:  # 왼쪽 자락
        _rect(img, left_fold, t.left, t.near, mid, (170, 150, 120))
    if t.right < hi - 2:
        _rect(img, t.right, right_fold, t.near, mid, (150, 130, 105))
    for arm, (x, y, z, g) in tips.items():
        r, c = _px(x, y)
        _dot(img, r, c, 4 + int(z / 20), GRIP_COLOR[arm])
        if g > 0.5:
            _dot(img, r, c, 2, (255, 255, 255))
    return img


def render_side(t: Towel, tips) -> np.ndarray:
    """옆 카메라: 가로 = 작업대 Y, 세로 = 높이."""
    img = np.full((H, W, 3), (35, 35, 40), np.uint8)
    floor = H - 30
    img[floor:, :] = (60, 60, 65)

    def col(y):
        return int((y + 50) / 500 * W)

    top_y = max(t.far, (t.near + t.far0) / 2)
    img[floor - 3:floor, col(t.near):col(top_y)] = (225, 215, 190)
    for arm, (x, y, z, g) in tips.items():
        _dot(img, floor - int(z * 1.2) - 6, col(y) + (4 if arm == 'right' else -4), 5, GRIP_COLOR[arm])
    return img


# ---- 한 팔: 얼음 모형을 컵에 넣기 (--task ICE) ----
# 작업대 좌표: 팔로워 1번 관절 축이 (0, 0), +Y가 작업 방향(조작자에게서 먼 쪽), mm.
ICE_CENTER = (-70.0, 170.0)   # 얼음을 흩뜨리는 사각형의 가운데
ICE_SPREAD = 50.0             # 가운데에서 ±50 mm = 10 x 10 cm
ICE_SIZE = 20.0               # 한 변
CUP = (90.0, 170.0)           # 컵 가운데(고정)
CUP_RADIUS = 40.0
CUP_RIM_Z = 90.0
SINGLE_HOME = (0.0, 120.0, 90.0)
SINGLE_BASE = (0.0, 0.0)


def ice_keyframes(ix: float, iy: float) -> list[tuple[float, tuple[float, float, float, float], str]]:
    """(지속 초, 손끝 (x, y, z, 그리퍼), 구간 이름). ix, iy는 얼음 자리."""
    home = (*SINGLE_HOME, OPEN)
    cx, cy = CUP
    above_cup = CUP_RIM_Z + 30
    return [
        (0.6, home, 'start'),
        (1.6, (ix, iy, 50, OPEN), 'reach_ice'),
        (0.7, (ix, iy, 8, OPEN), 'descend'),
        (0.5, (ix, iy, 8, CLOSED), 'grasp'),
        (0.8, (ix, iy, 80, CLOSED), 'lift'),
        (1.5, (cx, cy, above_cup, CLOSED), 'carry'),
        (0.5, (cx, cy, above_cup, OPEN), 'release'),
        (1.5, home, 'home'),
    ]


def ice_rollout(rng: np.random.Generator) -> tuple[list[tuple], dict[str, float]]:
    """프레임마다 손끝 (x, y, z, 그리퍼)와 얼음 처음 자리를 돌려준다."""
    ix = ICE_CENTER[0] + rng.uniform(-ICE_SPREAD, ICE_SPREAD)
    iy = ICE_CENTER[1] + rng.uniform(-ICE_SPREAD, ICE_SPREAD)
    ks = ice_keyframes(ix, iy)
    frames: list[tuple] = []
    prev = ks[0][1]
    for dur, target, _ in ks:
        dur *= rng.uniform(0.85, 1.2)
        n = max(1, round(dur * FPS))
        for i in range(1, n + 1):
            s = smooth(i / n)
            frames.append(tuple(p + (q - p) * s for p, q in zip(prev, target)))
        prev = target
    return frames, {'ix': ix, 'iy': iy}


class Ice:
    """잡히면 손끝을 따라가고, 컵 위에서 놓이면 컵 안에 들어가는 얼음."""

    def __init__(self, x: float, y: float):
        self.x, self.y, self.z = x, y, 0.0
        self.held = False
        self.in_cup = False

    def step(self, tip: tuple) -> None:
        x, y, z, g = tip
        if not self.held and not self.in_cup and g < 0.5 and z < 15 and math.hypot(x - self.x, y - self.y) < 15:
            self.held = True
        if self.held:
            self.x, self.y, self.z = x, y, max(0.0, z - 8)
            if g >= 0.5:
                self.held = False
                if math.hypot(x - CUP[0], y - CUP[1]) < CUP_RADIUS - ICE_SIZE / 2:
                    self.in_cup = True
                    self.x, self.y, self.z = CUP[0], CUP[1], 0.0
                else:
                    self.z = 0.0


def render_ice_top(ice: Ice, tip: tuple) -> np.ndarray:
    """위 카메라: 작업대를 내려다본 그림. 컵은 고리, 얼음은 흰 사각형, 손끝은 빨간 점."""
    img = np.full((H, W, 3), (40, 45, 50), np.uint8)
    r, c = _px(*CUP)
    rad = int(CUP_RADIUS / 500 * W)
    _dot(img, r, c, rad, (150, 180, 200))
    _dot(img, r, c, rad - 4, (60, 70, 80))
    half = ICE_SIZE / 2
    _rect(img, ice.x - half, ice.x + half, ice.y - half, ice.y + half, (240, 240, 240))
    x, y, z, g = tip
    r, c = _px(x, y)
    _dot(img, r, c, 4 + int(z / 25), GRIP_COLOR['left'])
    if g > 0.5:
        _dot(img, r, c, 2, (255, 255, 255))
    return img


def render_ice_wrist(ice: Ice, tip: tuple) -> np.ndarray:
    """손목 카메라: 손끝 아래를 본 그림. 얼음·컵이 손끝과의 상대 위치로 보이고, 가까울수록 크다."""
    img = np.full((H, W, 3), (70, 65, 60), np.uint8)
    x, y, z, g = tip
    scale = 2.0 * 120.0 / (z + 40.0)  # 높을수록 작게

    def at(px: float, py: float) -> tuple[int, int]:
        return int(H / 2 - (py - y) * scale), int(W / 2 + (px - x) * scale)

    r, c = at(*CUP)
    _dot(img, r, c, max(2, int(CUP_RADIUS * scale)), (150, 180, 200))
    _dot(img, r, c, max(1, int((CUP_RADIUS - 4) * scale)), (90, 95, 100))
    if not ice.held:
        r, c = at(ice.x, ice.y)
        half = max(1, int(ICE_SIZE / 2 * scale))
        img[max(r - half, 0):max(r + half, 0), max(c - half, 0):max(c + half, 0)] = (240, 240, 240)
    # 그리퍼 손가락: 열림이면 벌어지고 닫힘이면 붙는다. 잡은 얼음은 손가락 사이에 보인다.
    gap = int(10 + 40 * g)
    img[H - 60:H, W // 2 - gap - 12:W // 2 - gap] = (30, 30, 30)
    img[H - 60:H, W // 2 + gap:W // 2 + gap + 12] = (30, 30, 30)
    if ice.held:
        img[H - 50:H - 20, W // 2 - 10:W // 2 + 10] = (240, 240, 240)
    return img


def resolve_set(set_name: str | None, sets_file: str | None = None) -> tuple[str, tuple[str, ...]]:
    """한 팔 세트 이름과 카메라 이름. --set이 없으면 sets.yaml에 하나뿐인 세트."""
    sets = load_sets(sets_file)
    if set_name is None:
        if len(sets.sets) != 1:
            raise SystemExit(f'{sets.path}에 세트가 {len(sets.sets)}개입니다. --set으로 고르세요({", ".join(sets.sets)}).')
        set_name = sets.sets[0]
    elif set_name not in sets.sets:
        raise SystemExit(f'세트 {set_name}이(가) {sets.path}에 없습니다({", ".join(sets.sets)}).')
    if not sets.cameras:
        raise SystemExit(f'{sets.path}에 cameras가 없습니다.')
    return set_name, sets.cameras


def build_single(root: str, episodes: int, task: str, seed: int, overwrite: bool,
                 set_name: str, cameras: tuple[str, ...]) -> None:
    from lerobot.datasets.lerobot_dataset import LeRobotDataset

    if os.path.exists(root):
        if not overwrite:
            raise SystemExit(f'{root}가 이미 있습니다. --overwrite로 지우고 다시 만든다.')
        shutil.rmtree(root)
    layout = single_layout(set_name, cameras)
    # Cyclo 한 팔 변환 결과처럼 접두어 없는 관절 이름(scripts/config_tool.py cyclo_config의 joint_names).
    names = list(JOINTS)
    features = {
        STATE_KEY: {'dtype': 'float32', 'shape': (len(names),), 'names': names},
        ACTION_KEY: {'dtype': 'float32', 'shape': (len(names),), 'names': names},
    }
    keys = layout.image_keys()
    for key in keys.values():
        features[key] = {'dtype': 'video', 'shape': (H, W, 3), 'names': ['height', 'width', 'channels']}
    renderers = {'top': render_ice_top, 'wrist': render_ice_wrist}
    unknown = [c for c in cameras if c not in renderers]
    if unknown:
        raise SystemExit(f'시험용 그림을 만들 줄 모르는 카메라: {", ".join(unknown)} (top, wrist만)')
    ds = LeRobotDataset.create(repo_id=f'local/{layout.robot_type}_synthetic', fps=FPS, root=root,
                               robot_type=layout.robot_type, features=features, use_videos=True,
                               image_writer_threads=4)
    rng = np.random.default_rng(seed)
    in_cup = 0
    for ep in range(episodes):
        frames, info = ice_rollout(rng)
        ice = Ice(info['ix'], info['iy'])
        cmds = [np.array(ik_from(SINGLE_BASE, *f, label=set_name), np.float32) for f in frames]
        for i, tip in enumerate(frames):
            ice.step(tip)
            state = cmds[max(0, i - 2)] + rng.normal(0, 0.002, len(names)).astype(np.float32)
            action = cmds[min(i + 1, len(cmds) - 1)]
            frame = {STATE_KEY: state, ACTION_KEY: action, 'task': TASKS[task]}
            for cam, key in keys.items():
                frame[key] = renderers[cam](ice, tip)
            ds.add_frame(frame)
        ds.save_episode()
        in_cup += ice.in_cup
        print(f'에피소드 {ep + 1}/{episodes}: {len(frames)}프레임, 얼음 ({info["ix"]:+.0f}, {info["iy"]:+.0f}) mm, '
              f'컵 안 {"예" if ice.in_cup else "아니오"}', flush=True)
    ds.finalize()
    print(f'완료: {root} ({layout.robot_type}, 카메라 {", ".join(cameras)}, 컵 안 {in_cup}/{episodes})')


def build(root: str, episodes: int, task: str, seed: int, overwrite: bool) -> None:
    from lerobot.datasets.lerobot_dataset import LeRobotDataset

    if os.path.exists(root):
        if not overwrite:
            raise SystemExit(f'{root}가 이미 있습니다. --overwrite로 지우고 다시 만든다.')
        shutil.rmtree(root)
    names = dual_feature_names()
    features = {
        STATE_KEY: {'dtype': 'float32', 'shape': (len(names),), 'names': names},
        ACTION_KEY: {'dtype': 'float32', 'shape': (len(names),), 'names': names},
    }
    for key in IMAGE_KEYS.values():
        features[key] = {'dtype': 'video', 'shape': (H, W, 3), 'names': ['height', 'width', 'channels']}
    ds = LeRobotDataset.create(repo_id='local/omx_dual_synthetic', fps=FPS, root=root, robot_type='omx_dual',
                               features=features, use_videos=True, image_writer_threads=4)
    rng = np.random.default_rng(seed)
    for ep in range(episodes):
        frames, info = rollout(task, rng)
        towel = Towel(info['cx'], info['cy'])
        cmds = [np.array(ik('left', *f['left']) + ik('right', *f['right']), np.float32) for f in frames]
        for i, tips in enumerate(frames):
            towel.step(tips)
            # 팔로워는 리더 명령을 두 프레임 늦게 따라간다. 행동 = 다음 프레임의 리더 명령.
            state = cmds[max(0, i - 2)] + rng.normal(0, 0.002, 12).astype(np.float32)
            action = cmds[min(i + 1, len(cmds) - 1)]
            ds.add_frame({
                STATE_KEY: state, ACTION_KEY: action,
                IMAGE_KEYS['top']: render_top(towel, tips), IMAGE_KEYS['side']: render_side(towel, tips),
                'task': TASKS[task],
            })
        ds.save_episode()
        print(f'에피소드 {ep + 1}/{episodes}: {len(frames)}프레임, 수건 흩뜨림 ({info["cx"]:+.0f}, {info["cy"]:+.0f}) mm',
              flush=True)
    ds.finalize()
    print(f'완료: {root}')


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--root', required=True, help='데이터셋을 만들 폴더(저장소 밖)')
    ap.add_argument('--episodes', type=int, default=40)
    ap.add_argument('--task', choices=sorted(TASKS), default='T1')
    ap.add_argument('--seed', type=int, default=0)
    ap.add_argument('--overwrite', action='store_true')
    ap.add_argument('--set', help='한 팔 과제(ICE)의 세트 이름. 없으면 sets.yaml에 하나뿐인 세트')
    ap.add_argument('--sets-file', help='sets.yaml 경로(기본 configs/sets.yaml, 없으면 sets.example.yaml)')
    a = ap.parse_args(argv)
    if a.task in SINGLE_ARM_TASKS:
        set_name, cameras = resolve_set(a.set, a.sets_file)
        build_single(a.root, a.episodes, a.task, a.seed, a.overwrite, set_name, cameras)
    else:
        if a.set:
            raise SystemExit(f'--set은 한 팔 과제({", ".join(sorted(SINGLE_ARM_TASKS))})에만 씁니다.')
        build(a.root, a.episodes, a.task, a.seed, a.overwrite)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
