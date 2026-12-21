#!/usr/bin/env python3
"""Inverse kinematics of one OMX-F follower: grip point (x, y, z) mm -> joint1..joint5 rad.

Frame (the arm's base frame, one per set): origin where the joint 1 axis meets the
surface the arm stands on (model.py base_transform with base (0, 0, 0) and yaw 0),
x forward when joint1 reads 0, z up, y to the left. Millimetres.

Grip point (TCP): upstream end_effector_link, a point fixed to model.py frame 5
(link5) at TCP_IN_LINK5 = (0.09193, -0.0016, 0) m. It lies between the fingers,
near their tips. Approach direction: +x of link5.

Gripper direction: pitch_deg is the angle of the approach direction below the
horizontal; 90 (default) is straight down. In the model it is joint2 + joint3 + joint4.
Joint 5 rolls the gripper about the approach direction (roll, rad). For a straight
down grip, yaw_deg may be given instead of roll: the direction of the finger
opening axis (link5 y) in the base frame, counter-clockwise from x, modulo 180.

Only the forward branch is solved: the grip point lies in front of joint 1 and the
arm never reaches back over its base. Of the two elbows, up is preferred.

Joint limits are the policy gate's (configs/dual_arm.yaml, or its example when the
PC has none). Forward kinematics is model.py; this file only inverts it.

Usage (no robot, no ROS):
  arm_ik.py solve X Y Z [--pitch DEG] [--roll RAD | --yaw DEG] [--table-z MM] [--set NAME]
  arm_ik.py fk Q1 Q2 Q3 Q4 Q5
  arm_ik.py map --out FILE.png [--table-z MM ...] [--grip-height MM]
One line of JSON on stdout for solve and fk. solve exits 1 when it refuses a target.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys
from dataclasses import dataclass, field

import numpy as np

HERE = os.path.dirname(os.path.realpath(__file__))
REPO = os.path.dirname(HERE)
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(REPO, 'omx_collision_guard'))
from omx_collision_guard import model  # noqa: E402

CONFIG = os.path.join(REPO, 'configs', 'dual_arm.yaml')
EXAMPLE_CONFIG = os.path.join(REPO, 'configs', 'dual_arm.example.yaml')
SETS_FILE = os.path.join(REPO, 'configs', 'sets.yaml')

# Upstream open_manipulator_description urdf/omx_f/omx_f.urdf.xacro end_effector_joint:
# parent link5, origin xyz="0.09193 -0.0016 0".
TCP_IN_LINK5 = (0.09193, -0.0016, 0.0)
_TCP_A, _TCP_B = TCP_IN_LINK5[0], TCP_IN_LINK5[1]

# Planar chain in the link1 frame (metres), read from model._FRAMES.
_SHOULDER_Z = model.JOINT1_ORIGIN[2] + model._FRAMES[1][1][2]        # joint 2 axis height
_UPPER = (model._FRAMES[2][1][0], model._FRAMES[2][1][2])            # link2 -> link3 (0.0415, 0.11315)
_L_UPPER = math.hypot(*_UPPER)
_UPPER_ANGLE = math.atan2(_UPPER[1], _UPPER[0])                      # CCW from x in the (r, z) plane
_L_FORE = model._FRAMES[3][1][0]                                     # link3 -> link4 0.162
_L_WRIST = model._FRAMES[4][1][0]                                    # link4 -> link5 0.0287
_BASE_T = model.base_transform((0.0, 0.0, 0.0), 0.0)

# Capsules checked against the work surface: everything that moves except the fingers,
# which are what touches the object (their capsules are loose envelopes).
# The shoulder is left out: it only turns about z, so its height never changes.
_SURFACE_SHAPES = ('upper_arm', 'forearm', 'wrist', 'gripper')
_ARM = model.Arm('ik', (0.0, 0.0, 0.0), 0.0)
_SURFACE_MASK = np.array([n in _SURFACE_SHAPES for n in _ARM.names])
# Self contact: the hand (wrist, gripper, fingers) against the base, shoulder and upper arm.
_HAND = [i for i, n in enumerate(_ARM.names) if n in ('wrist', 'gripper', 'finger')]
_BODY = [i for i, n in enumerate(_ARM.names) if n in ('base', 'shoulder', 'upper_arm')]
_PAIRS = np.array([(h, b) for h in _HAND for b in _BODY])

REASONS = {
    'invalid': '입력 값이 숫자가 아니거나 형식이 틀렸습니다',
    'unreachable': '팔이 닿지 않는 점입니다',
    'joint_limit': '관절 한계를 넘습니다',
    'surface': '팔이 작업대 면 아래로 내려갑니다',
    'self': '손이 팔 몸통에 닿습니다',
}


class IKError(ValueError):
    """A refused target. code is a key of REASONS; detail says which value."""

    def __init__(self, code: str, detail: str) -> None:
        super().__init__(f'{REASONS[code]}: {detail}')
        self.code = code
        self.detail = detail


@dataclass
class Solution:
    q: list[float]                       # joint1..joint5 rad
    tcp_mm: list[float]                  # grip point by forward kinematics
    pitch_deg: float
    elbow: str                           # 'up' or 'down'
    others: list[list[float]] = field(default_factory=list)


# ---------------------------------------------------------------- limits

def load_limits(set_name: str | None = None, path: str | None = None) -> dict[str, tuple[float, float]]:
    """{joint: (low, high)} rad from the policy gate config of one set.

    path defaults to configs/dual_arm.yaml, or configs/dual_arm.example.yaml when the PC
    has no dual_arm.yaml. Read through policy_gate.normalize_joint_limits, so the values
    and their checks are the gate's own.
    """
    import yaml

    from policy_gate import normalize_joint_limits

    if path is None:
        path = CONFIG if os.path.isfile(CONFIG) else EXAMPLE_CONFIG
    with open(path, encoding='utf-8') as f:
        data = yaml.safe_load(f)
    if not isinstance(data, dict) or 'limits' not in data:
        raise ValueError(f'{os.path.basename(path)} 에 limits 가 없습니다.')
    arm = set_name or 'arm'
    bounds = normalize_joint_limits(data['limits'], (arm,))[arm]
    return dict(zip(model.JOINTS, bounds))


def set_names(path: str = SETS_FILE) -> list[str]:
    """Set names of configs/sets.yaml, in file order."""
    import yaml

    with open(path, encoding='utf-8') as f:
        data = yaml.safe_load(f) or {}
    return list((data.get('sets') or {}).keys())


# ---------------------------------------------------------------- forward

def fk(q) -> dict:
    """Grip point (mm), approach direction, finger axis and pitch of joint1..joint5 rad (model.py)."""
    q6 = np.zeros(6)
    q6[:5] = np.asarray(q, float)[:5]
    t = model.frames(_BASE_T, q6)[0, 5]
    tcp = t @ np.append(np.asarray(TCP_IN_LINK5), 1.0)
    approach = t[:3, 0]
    return {
        'tcp_mm': (tcp[:3] * 1000.0).tolist(),
        'approach': approach.tolist(),
        'finger_axis': t[:3, 1].tolist(),
        'pitch_deg': math.degrees(math.asin(max(-1.0, min(1.0, -approach[2])))),
    }


def lowest_surface_point_mm(q) -> float:
    """Lowest z (mm) of the arm capsules that must stay above the work surface."""
    q6 = np.zeros((1, 6))
    q6[0, :5] = np.asarray(q, float)[:5]
    a, b = _ARM.segments(q6)
    low = np.minimum(a[0, :, 2], b[0, :, 2]) - _ARM.radii
    return float(low[_SURFACE_MASK].min() * 1000.0)


def self_contact_mm(q) -> tuple[float, str]:
    """Smallest gap (mm, negative = overlap) between hand and body capsules, and the pair."""
    from omx_collision_guard.distance import segment_distance

    q6 = np.zeros((1, 6))
    q6[0, :5] = np.asarray(q, float)[:5]
    a, b = _ARM.segments(q6)
    h, k = _PAIRS[:, 0], _PAIRS[:, 1]
    gap = segment_distance(a[0, h], b[0, h], a[0, k], b[0, k]) - _ARM.radii[h] - _ARM.radii[k]
    i = int(np.argmin(gap))
    return float(gap[i] * 1000.0), f'{_ARM.names[h[i]]}-{_ARM.names[k[i]]}'


# ---------------------------------------------------------------- inverse

def _wrap(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def _finite(values, label):
    try:
        out = [float(v) for v in values]
    except (TypeError, ValueError):
        raise IKError('invalid', f'{label} {values!r}') from None
    if not all(math.isfinite(v) for v in out):
        raise IKError('invalid', f'{label} {values!r}')
    return out


def _arm_solutions(x: float, y: float, z: float, phi: float, q5: float) -> list[tuple[list[float], str]]:
    """Every (q, elbow) reaching the grip point (metres) with pitch phi and roll q5. No limit check."""
    lateral = _TCP_B * math.cos(q5)                       # offset across the arm plane
    rho2 = x * x + y * y
    if rho2 < lateral * lateral + 1e-12:
        raise IKError('unreachable', '1번 관절 축 위의 점입니다')
    r = math.sqrt(rho2 - lateral * lateral)               # distance along the arm plane
    q1 = math.atan2(y, x) - math.atan2(lateral, r)
    # Grip point offset from link4 in the arm plane (r forward, z up).
    w = _TCP_B * math.sin(q5)
    off_r = (_L_WRIST + _TCP_A) * math.cos(phi) + w * math.sin(phi)
    off_z = -(_L_WRIST + _TCP_A) * math.sin(phi) + w * math.cos(phi)
    dr, dz = r - off_r, z - off_z - _SHOULDER_Z           # link4 from the joint 2 axis
    d2 = dr * dr + dz * dz
    c = (d2 - _L_UPPER ** 2 - _L_FORE ** 2) / (2 * _L_UPPER * _L_FORE)
    if c > 1.0 + 1e-12 or c < -1.0 - 1e-12:
        raise IKError('unreachable', f'손목이 어깨에서 {math.sqrt(d2) * 1000:.1f} mm, '
                      f'닿는 거리 {(_L_UPPER + _L_FORE) * 1000:.1f} mm '
                      f'(최소 {abs(_L_UPPER - _L_FORE) * 1000:.1f} mm)')
    c = max(-1.0, min(1.0, c))
    out = []
    for elbow, delta in (('up', -math.acos(c)), ('down', math.acos(c))):
        # CCW angles in the (r, z) plane: upper arm theta_a, forearm theta_b = theta_a + delta.
        theta_a = math.atan2(dz, dr) - math.atan2(_L_FORE * math.sin(delta), _L_UPPER + _L_FORE * math.cos(delta))
        theta_b = theta_a + delta
        q2 = _wrap(_UPPER_ANGLE - theta_a)                # model rotations about +y are clockwise here
        q3 = _wrap(-theta_b - q2)
        q4 = _wrap(phi - q2 - q3)
        out.append(([_wrap(q1), q2, q3, q4, _wrap(q5)], elbow))
        if delta == 0.0:
            break
    return out


def _limit_problems(q, limits) -> list[str]:
    problems = []
    for name, value in zip(model.ARM_JOINTS, q):
        low, high = limits[name]
        if not low <= value <= high:
            problems.append(f'{name} {value:+.3f} rad (한계 {low:+.3f}~{high:+.3f})')
    return problems


def _roll_for_yaw(q1: float, yaw: float) -> float:
    """Joint 5 that puts the finger axis of a straight-down gripper at yaw (mod pi)."""
    return _wrap(2 * (q1 + math.pi / 2 - yaw)) / 2      # in [-pi/2, pi/2]


def solve(x_mm: float, y_mm: float, z_mm: float, pitch_deg: float = 90.0, roll: float = 0.0,
          yaw_deg: float | None = None, limits: dict | None = None,
          surface_z_mm: float | None = None, surface_margin_mm: float = 0.0,
          self_check: bool = True) -> Solution:
    """Joint values for a grip point and gripper direction, or IKError.

    surface_z_mm: height of the work surface in the base frame. When given, a solution
    whose arm (fingers aside) goes below surface_z_mm + surface_margin_mm is refused, and
    so is a grip point below the surface. self_check refuses a solution whose hand capsules
    overlap the base, shoulder or upper arm capsules (model.py envelopes, so conservative).
    """
    x_mm, y_mm, z_mm, pitch_deg, roll = _finite((x_mm, y_mm, z_mm, pitch_deg, roll), '목표')
    if not -90.0 <= pitch_deg <= 90.0:
        raise IKError('invalid', f'pitch {pitch_deg} 도는 -90~90 이어야 합니다')
    if yaw_deg is not None:
        (yaw_deg,) = _finite((yaw_deg,), 'yaw')
        if abs(pitch_deg - 90.0) > 1e-9:
            raise IKError('invalid', 'yaw 는 수직 집기(pitch 90)에서만 씁니다')
    if limits is None:
        limits = load_limits()
    if surface_z_mm is not None:
        (surface_z_mm,) = _finite((surface_z_mm,), '작업대 면 높이')
        if z_mm < surface_z_mm:
            raise IKError('surface', f'집는 점 z {z_mm:.1f} mm < 작업대 면 {surface_z_mm:.1f} mm')
    x, y, z, phi = x_mm / 1000.0, y_mm / 1000.0, z_mm / 1000.0, math.radians(pitch_deg)

    if yaw_deg is None:
        candidates = _arm_solutions(x, y, z, phi, roll)
    else:
        yaw = math.radians(yaw_deg)
        q5 = 0.0
        for _ in range(50):                               # q1 moves a little with q5 (1.6 mm offset)
            first = _arm_solutions(x, y, z, phi, q5)[0][0]
            new = _roll_for_yaw(first[0], yaw)
            if abs(new - q5) < 1e-13:
                break
            q5 = new
        candidates = _arm_solutions(x, y, z, phi, q5)

    refused = []
    good = []
    for q, elbow in candidates:
        problems = _limit_problems(q, limits)
        if problems:
            refused.append(('joint_limit', f'팔꿈치 {elbow}: ' + ', '.join(problems)))
            continue
        if surface_z_mm is not None:
            low = lowest_surface_point_mm(q)
            if low < surface_z_mm + surface_margin_mm:
                refused.append(('surface', f'팔꿈치 {elbow}: 팔 최저점 {low:.1f} mm < '
                                f'{surface_z_mm + surface_margin_mm:.1f} mm'))
                continue
        if self_check:
            gap, pair = self_contact_mm(q)
            if gap < 0.0:
                refused.append(('self', f'팔꿈치 {elbow}: {pair} 겹침 {-gap:.1f} mm'))
                continue
        good.append((q, elbow))
    if not good:
        order = ('self', 'surface', 'joint_limit')
        code = min((c for c, _ in refused), key=order.index)
        raise IKError(code, '; '.join(d for _, d in refused))
    q, elbow = good[0]
    return Solution(q=q, tcp_mm=fk(q)['tcp_mm'], pitch_deg=pitch_deg, elbow=elbow,
                    others=[o for o, _ in good[1:]])


# ---------------------------------------------------------------- workspace map

def reach_grid(surface_z_mm: float, grip_height_mm: float, pitch_deg: float = 90.0,
               limits: dict | None = None, step_mm: float = 5.0, extent_mm: float = 400.0):
    """(xs, ys, ok) for grip points grip_height_mm above a surface at surface_z_mm."""
    if limits is None:
        limits = load_limits()
    xs = np.arange(-extent_mm, extent_mm + step_mm / 2, step_mm)
    ys = np.arange(-extent_mm, extent_mm + step_mm / 2, step_mm)
    ok = np.zeros((len(ys), len(xs)), bool)
    for j, yv in enumerate(ys):
        for i, xv in enumerate(xs):
            try:
                solve(xv, yv, surface_z_mm + grip_height_mm, pitch_deg=pitch_deg, limits=limits,
                      surface_z_mm=surface_z_mm)
                ok[j, i] = True
            except IKError:
                pass
    return xs, ys, ok


def draw_map(out: str, surface_heights, grip_height_mm: float, step_mm: float = 5.0,
             tilted_pitch_deg: float = 45.0) -> dict:
    """PNG of where a straight-down grip (and a tilted one) works, one panel per surface height."""
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.colors import ListedColormap

    limits = load_limits()
    n = len(surface_heights)
    fig, axes = plt.subplots(1, n, figsize=(4.2 * n, 4.6), squeeze=False)
    summary = {}
    cmap = ListedColormap(['#ffffff', '#c9d8ef', '#2b6cb0'])
    for ax, h in zip(axes[0], surface_heights):
        xs, ys, down = reach_grid(h, grip_height_mm, 90.0, limits, step_mm)
        _, _, tilt = reach_grid(h, grip_height_mm, tilted_pitch_deg, limits, step_mm)
        level = np.where(down, 2, np.where(tilt, 1, 0))
        ax.imshow(level, origin='lower', cmap=cmap, vmin=0, vmax=2,
                  extent=(xs[0] - step_mm / 2, xs[-1] + step_mm / 2, ys[0] - step_mm / 2, ys[-1] + step_mm / 2))
        ax.plot([0], [0], 'k+', ms=10)
        ax.set_title(f'surface z = {h:+.0f} mm, grip {grip_height_mm:.0f} mm above')
        ax.set_xlabel('x (mm, forward)')
        ax.set_ylabel('y (mm, left)')
        ax.grid(True, color='#dddddd', lw=0.5)
        ax.set_aspect('equal')
        cell = step_mm * step_mm / 100.0
        radii = np.hypot(*np.meshgrid(xs, ys))[down]
        summary[h] = {
            'down_cm2': round(float(down.sum() * cell), 1),
            'tilted_only_cm2': round(float((tilt & ~down).sum() * cell), 1),
            'down_r_mm': [round(float(radii.min()), 1), round(float(radii.max()), 1)] if radii.size else None,
        }
    from matplotlib.patches import Patch
    fig.legend(handles=[Patch(color=cmap(2), label='straight down (pitch 90)'),
                        Patch(color=cmap(1), label=f'only tilted (pitch {tilted_pitch_deg:.0f})')],
               loc='lower center', ncol=2, frameon=False)
    fig.suptitle('OMX-F one arm, base frame (+ = joint 1 axis): where a grip point can be reached',
                 fontsize=10)
    fig.tight_layout(rect=(0, 0.06, 1, 1))
    fig.savefig(out, dpi=110)
    plt.close(fig)
    return summary


# ---------------------------------------------------------------- command line

def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description='OMX-F one arm inverse kinematics (no robot).')
    sub = parser.add_subparsers(dest='cmd', required=True)
    p = sub.add_parser('solve')
    p.add_argument('xyz', nargs=3, type=float, metavar='MM')
    p.add_argument('--pitch', type=float, default=90.0)
    g = p.add_mutually_exclusive_group()
    g.add_argument('--roll', type=float, default=0.0)
    g.add_argument('--yaw', type=float)
    p.add_argument('--table-z', type=float)
    p.add_argument('--set', help='limits of this set when dual_arm.yaml has per-set limits')
    p.add_argument('--config')
    p = sub.add_parser('fk')
    p.add_argument('q', nargs=5, type=float, metavar='RAD')
    p = sub.add_parser('map')
    p.add_argument('--out', required=True)
    p.add_argument('--table-z', type=float, nargs='+', default=[-30.0, 0.0, 30.0])
    p.add_argument('--grip-height', type=float, default=15.0)
    p.add_argument('--step', type=float, default=5.0)
    args = parser.parse_args(argv)

    if args.cmd == 'fk':
        print(json.dumps(fk(args.q)))
        return 0
    if args.cmd == 'map':
        print(json.dumps(draw_map(args.out, args.table_z, args.grip_height, args.step)))
        return 0
    try:
        limits = load_limits(args.set, args.config)
        sol = solve(*args.xyz, pitch_deg=args.pitch, roll=args.roll, yaw_deg=args.yaw,
                    limits=limits, surface_z_mm=args.table_z)
    except IKError as exc:
        print(json.dumps({'ok': False, 'reason': exc.code, 'detail': str(exc)}, ensure_ascii=False))
        return 1
    print(json.dumps({'ok': True, 'q': sol.q, 'tcp_mm': sol.tcp_mm, 'elbow': sol.elbow}))
    return 0


if __name__ == '__main__':
    sys.exit(main())
