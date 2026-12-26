#!/usr/bin/env python3
"""Low level skills of one OMX-F follower for a high level planner (RUA, docs/plan R2).

Every command prints one line of JSON and exits with a code (EXIT_*). The planner
(Claude) chooses what to do; this file only moves the arm within the safety values of
configs/skill.yaml (or its example) and refuses anything outside them.

Commands (one set of configs/sets.yaml, --set NAME, default: the only set):
  state                      joint values, grip point (arm_ik.fk), gripper, gate state
  move_to X Y Z [--pitch DEG] [--yaw DEG | --roll RAD]
                             grip point to (X, Y, Z) mm in the arm's base frame (arm_ik.py)
  move_by DX DY DZ           grip point by (DX, DY, DZ) mm from where it is, at most move.max_move_mm
  move_joints Q1 Q2 Q3 Q4 Q5 joint1..joint5 rad, gripper kept
  open | close | grip F      gripper; F in [0, 1], 0 = gripper.close, 1 = gripper.open
  home                       configs home_deg, gripper kept
  park                       before ./omx stop: close the gripper (park.close_gripper), lift the grip point to
                             park.lift_mm above the table, fold into park.q_rad (a pose that hardly moves
                             when the motors lose power). The park pose is exempt from the box; the
                             hand/body overlap of the folded pose is allowed as in check_fold.
  look                       latest image of every camera of sets.yaml saved to files (no motion)
Options: --dry-run (plan and check, send nothing), --speed RAD_S (at most move.joint_speed),
         --from Q1..Q6 (dry run without ROS: start pose in rad), --no-correct (no sag correction).

Sag correction (correct.*, move_to and move_by): after arrival the arm is held until it is still,
the grip point is computed from the measured joints (forward kinematics) and compared with
the goal. Above correct.threshold_mm the goal sent is shifted by the difference and the move
is sent again (at most correct.max_rounds times, each shift at most correct.max_step_mm).
A shifted goal goes through every check again (box, joint limits, path). This corrects the
joints stopping short under load; it cannot correct a model that differs from the arm.

What is enforced before anything is sent (refusal = EXIT_REFUSED, nothing moves):
  - the target grip point inside the box (x, y, z above the table, radius from joint 1),
  - the gate's joint limits (configs/dual_arm.yaml, as arm_ik.load_limits),
  - joint4 at most move.joint4_max_rad for every command that moves the arm (check_joint4),
  - every pose along the path (sampled every move.path_step_rad): joint limits, arm and
    finger envelopes above the table + clearance (the fingers, 70 mm from the gripper
    axis to the silicone tip, reach about 7.5 mm below the grip point), no hand/body overlap (model.py capsules). A start pose that
    already fails (the rest pose folds the hand onto the base) is allowed only while
    no failing value gets worse than at the start, and never again once the path is clear
    (the overlap alone may grow by start_overlap.slack_mm over the start, see overlap_slack),
  - joint speed: the trajectory is timed so that no joint is faster than move.joint_speed
    (gripper move.gripper_speed) nor faster than 90 % of the gate's max_step per message.
While moving (EXIT_MOVE_FAILED): the gate must keep sending what it gets, its state must
not show a stop, joint states must stay fresh, and the arm must arrive within
arrive.timeout_s after the trajectory. The gate must be running (./omx start <set>
--no-leader) and no other program may publish to the set's policy or command topic
(a leader, the leader recording relay, a running policy, ./omx pose): EXIT_NOT_READY.

Targets go to /<set>/policy/joint_trajectory, one immediate point per message as the
leader and Cyclo send them; the policy gate (policy_gate.py) checks them again and
forwards them to /<set>/leader/joint_trajectory. The last command is kept in
--state-dir (./omx start clears it). The arm joints of the next command start from it when the
arm is still where that command left it (within arrive.tolerance_rad of it: the arm sags short of
its command). The gripper always starts from its last command while it has not been moved since,
so an arm move never changes the gripper command: a held cube is not let go.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys
import tempfile
import time
from dataclasses import dataclass, field
from typing import Any

import numpy as np

HERE = os.path.dirname(os.path.realpath(__file__))
REPO = os.path.dirname(HERE)
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(REPO, 'omx_collision_guard'))

import arm_ik  # noqa: E402
from omx_collision_guard import model  # noqa: E402

SKILL_CONFIG = os.path.join(REPO, 'configs', 'skill.yaml')
SKILL_EXAMPLE = os.path.join(REPO, 'configs', 'skill.example.yaml')
SETS_FILE = os.path.join(REPO, 'configs', 'sets.yaml')
JOINTS = model.JOINTS                      # joint1..joint5, gripper_joint_1
ARM_N = len(model.ARM_JOINTS)

EXIT_OK = 0
EXIT_REFUSED = 1        # a safety check refused the command; nothing was sent
EXIT_USAGE = 2          # bad arguments or configuration
EXIT_NOT_READY = 3      # gate off or closed, no joint state, another command source; nothing moved
EXIT_MOVE_FAILED = 4    # targets were sent but the move did not finish (gate stop, no arrival)

REASONS = {
    'invalid': '입력 값이 숫자가 아니거나 형식이 틀렸습니다',
    'config': '설정 파일이 올바르지 않습니다',
    'box': '목표가 작업 공간 상자 밖입니다',
    'max_move': '한 번에 움직일 수 있는 거리를 넘습니다',
    'unreachable': arm_ik.REASONS['unreachable'],
    'joint_limit': arm_ik.REASONS['joint_limit'],
    'surface': arm_ik.REASONS['surface'],
    'self': arm_ik.REASONS['self'],
    'path': '이동 경로 중간 자세가 검사를 통과하지 못합니다',
    'no_state': '팔로워 관절 상태가 없습니다',
    'gate_off': '정책 명령 관문이 꺼져 있습니다',
    'gate_closed': '정책 명령 관문이 목표를 받지 않습니다',
    'other_source': '다른 프로그램이 같은 팔에 명령을 보내고 있습니다',
    'gate_rejected': '관문이 보낸 목표를 내보내지 않았습니다',
    'not_arrived': '시간 안에 도착하지 않았습니다',
    'moving': '팔이 움직이고 있습니다',
    'not_taught': '저장된 자세가 모자랍니다',
    'no_image': '카메라 영상을 받지 못했습니다',
    'park': 'park 자세로 가는 경로가 검사를 통과하지 못합니다',
    'joint4': 'joint4 명령이 상한(move.joint4_max_rad)을 넘습니다. 2026-12-26 첫 park에서 이 위로 보냈을 때 걸려 멈추고 전류가 뛰었습니다',
    'ros': 'ROS를 쓸 수 없습니다',
}
EXIT_FOR = {
    'invalid': EXIT_USAGE, 'config': EXIT_USAGE, 'not_taught': EXIT_USAGE, 'ros': EXIT_USAGE,
    'box': EXIT_REFUSED, 'max_move': EXIT_REFUSED, 'unreachable': EXIT_REFUSED,
    'joint_limit': EXIT_REFUSED, 'surface': EXIT_REFUSED, 'self': EXIT_REFUSED, 'path': EXIT_REFUSED,
    'park': EXIT_REFUSED, 'joint4': EXIT_REFUSED,
    'moving': EXIT_NOT_READY, 'no_state': EXIT_NOT_READY, 'gate_off': EXIT_NOT_READY, 'gate_closed': EXIT_NOT_READY,
    'other_source': EXIT_NOT_READY, 'no_image': EXIT_NOT_READY,
    'gate_rejected': EXIT_MOVE_FAILED, 'not_arrived': EXIT_MOVE_FAILED,
}
MOVE_COMMANDS = ('move_to', 'move_by', 'move_joints', 'open', 'close', 'grip', 'home', 'park')
COMMANDS = ('state', 'look') + MOVE_COMMANDS
GATE_NODE = 'policy_gate'


class SkillError(Exception):
    """A refused or failed command. code is a key of REASONS."""

    def __init__(self, code: str, detail: str, exit_code: int | None = None, extra: dict | None = None) -> None:
        super().__init__(f'{REASONS[code]}: {detail}')
        self.code = code
        self.detail = detail
        self.exit_code = EXIT_FOR[code] if exit_code is None else exit_code
        self.extra = extra or {}


# ---------------------------------------------------------------- configuration

_SECTIONS = {
    'table': ('z_mm', 'clearance_mm'),
    'box': ('x_mm', 'y_mm', 'z_mm', 'r_mm'),
    'move': ('max_move_mm', 'joint_speed', 'gripper_speed', 'min_duration_s', 'rate_hz', 'path_step_rad',
             'joint4_max_rad'),
    'arrive': ('tolerance_rad', 'gripper_tolerance_rad', 'timeout_s', 'still_rad', 'still_s'),
    'gripper': ('open', 'close'),
    'gate': ('wait_s', 'output_gap_s', 'state_max_age_s'),
    'look': ('wait_s',),
    'replay': ('speed', 'path_dip_mm', 'cup_radius_mm', 'cup_drop_mm', 'held_tolerance_rad'),
}
_RANGES = {'box'}
_SIGNED = {('table', 'z_mm'), ('gripper', 'open'), ('gripper', 'close')}


def _num(value, label: str, positive: bool = True) -> float:
    if isinstance(value, bool):
        raise SkillError('config', f'{label} {value!r}')
    try:
        out = float(value)
    except (TypeError, ValueError):
        raise SkillError('config', f'{label} {value!r}') from None
    if not math.isfinite(out) or (positive and out <= 0.0):
        raise SkillError('config', f'{label} {value!r}' + (' (0보다 커야 함)' if positive else ''))
    return out


def load_config(set_name: str | None = None, path: str | None = None) -> dict[str, Any]:
    """configs/skill.yaml (or its example), with the sets: <set_name>: overrides applied. All keys required."""
    import yaml

    if path is None:
        path = SKILL_CONFIG if os.path.isfile(SKILL_CONFIG) else SKILL_EXAMPLE
    try:
        with open(path, encoding='utf-8') as f:
            data = yaml.safe_load(f)
    except (OSError, yaml.YAMLError) as exc:
        raise SkillError('config', f'{path}: {exc}') from None
    if not isinstance(data, dict):
        raise SkillError('config', f'{os.path.basename(path)} 의 최상위는 매핑이어야 합니다')
    overrides = data.get('sets') or {}
    if not isinstance(overrides, dict):
        raise SkillError('config', 'sets: 는 세트 이름별 매핑이어야 합니다')
    if set_name is not None and set_name in overrides:
        for section, values in (overrides[set_name] or {}).items():
            if isinstance(values, dict) and isinstance(data.get(section), dict):
                data[section] = {**data[section], **values}
            else:
                data[section] = values
    unknown = [k for k in data if k not in _SECTIONS and k not in ('home_deg', 'sets', *_OTHER)]
    missing = [k for k in (*_SECTIONS, 'home_deg', *_OTHER) if k not in data]
    if unknown or missing:
        raise SkillError('config', f'{os.path.basename(path)}: 알 수 없는 항목 {unknown}, 빠진 항목 {missing}')
    cfg: dict[str, Any] = {'path': path}
    for section, keys in _SECTIONS.items():
        entry = data[section]
        if not isinstance(entry, dict) or set(entry) != set(keys):
            raise SkillError('config', f'{section} 에는 {", ".join(keys)} 만 적습니다: {entry!r}')
        out = {}
        for key in keys:
            label = f'{section}.{key}'
            if section in _RANGES:
                pair = entry[key]
                if not isinstance(pair, (list, tuple)) or len(pair) != 2:
                    raise SkillError('config', f'{label} 는 [최소, 최대] 입니다: {pair!r}')
                low, high = (_num(v, label, positive=False) for v in pair)
                if not low < high:
                    raise SkillError('config', f'{label} 최소가 최대보다 작아야 합니다: {pair!r}')
                out[key] = (low, high)
            else:
                out[key] = _num(entry[key], label, positive=(section, key) not in _SIGNED)
        cfg[section] = out
    home = data['home_deg']
    if not isinstance(home, (list, tuple)) or len(home) != ARM_N:
        raise SkillError('config', f'home_deg 는 관절 {ARM_N}개 값(도)입니다: {home!r}')
    cfg['home'] = [math.radians(_num(v, 'home_deg', positive=False)) for v in home]
    cfg['park'] = _park_config(data['park'])
    cfg['correct'] = _correct_config(data['correct'])
    cfg['start_overlap'] = _start_overlap_config(data['start_overlap'])
    cfg['pick'] = _pick_config(data['pick'])
    cfg['stack'] = _stack_config(data['stack'])
    if cfg['box']['z_mm'][0] < 0.0:
        raise SkillError('config', 'box.z_mm 최소는 작업대 면(0) 이상이어야 합니다')
    if not cfg['gripper']['close'] < cfg['gripper']['open']:
        raise SkillError('config', 'gripper.close 는 gripper.open 보다 작아야 합니다')
    return cfg


_OTHER = ('park', 'correct', 'start_overlap', 'pick', 'stack')
MAX_START_SLACK_MM = 1.0   # upper bound of start_overlap.slack_mm: the model may be off by this, no more
MAX_STACKED_EXTRA_MM = 5.0  # longest pick.stacked_extra_mm: higher, the fingers hold too little of the cube
MAX_CUP_OFFSET_MM = 30.0   # longest pick.above_cup_offset_mm
_PARK_KEYS = ('q_rad', 'close_gripper', 'lift_mm', 'floor_mm', 'max_self_overlap_mm', 'tolerance_rad')
_CORRECT_KEYS = ('enabled', 'threshold_mm', 'max_rounds', 'max_step_mm', 'settle_s')


def _keys(entry, section, keys):
    if not isinstance(entry, dict) or set(entry) != set(keys):
        raise SkillError('config', f'{section} 에는 {", ".join(keys)} 만 적습니다: {entry!r}')


def _flag(value, label) -> bool:
    if not isinstance(value, bool):
        raise SkillError('config', f'{label} 는 true 또는 false 입니다: {value!r}')
    return value


def _park_config(entry) -> dict[str, Any]:
    _keys(entry, 'park', _PARK_KEYS)
    q = entry['q_rad']
    if not isinstance(q, (list, tuple)) or len(q) != ARM_N:
        raise SkillError('config', f'park.q_rad 는 관절 {ARM_N}개 값(rad)입니다: {q!r}')
    return {
        'q_rad': [_num(v, 'park.q_rad', positive=False) for v in q],
        'close_gripper': _flag(entry['close_gripper'], 'park.close_gripper'),
        'lift_mm': _num(entry['lift_mm'], 'park.lift_mm'),
        'floor_mm': _num(entry['floor_mm'], 'park.floor_mm', positive=False),
        'max_self_overlap_mm': _num(entry['max_self_overlap_mm'], 'park.max_self_overlap_mm', positive=False),
        'tolerance_rad': _num(entry['tolerance_rad'], 'park.tolerance_rad'),
    }


def _start_overlap_config(entry) -> dict[str, float]:
    _keys(entry, 'start_overlap', ('slack_mm',))
    slack = _num(entry['slack_mm'], 'start_overlap.slack_mm', positive=False)
    if not 0.0 <= slack <= MAX_START_SLACK_MM:
        raise SkillError('config', f'start_overlap.slack_mm 는 0~{MAX_START_SLACK_MM:g} 입니다: {slack:g}')
    return {'slack_mm': slack}


def _pick_config(entry) -> dict[str, Any]:
    _keys(entry, 'pick', ('release', 'open_by_rad', 'cup_moved_px', 'above_cup_offset_mm', 'stacked_extra_mm'))
    if entry['release'] not in ('in_place', 'taught'):
        raise SkillError('config', f'pick.release 는 in_place 또는 taught 입니다: {entry["release"]!r}')
    offset = entry['above_cup_offset_mm']
    if not isinstance(offset, (list, tuple)) or len(offset) != 3:
        raise SkillError('config', f'pick.above_cup_offset_mm 는 [x, y, z] mm 입니다: {offset!r}')
    offset = [_num(v, 'pick.above_cup_offset_mm', positive=False) for v in offset]
    # Down is refused: it would also lower the height allowed over the cup.
    if offset[2] < 0.0 or math.hypot(*offset) > MAX_CUP_OFFSET_MM:
        raise SkillError('config', f'pick.above_cup_offset_mm 는 z 0 이상, 전체 {MAX_CUP_OFFSET_MM:g} mm 이하입니다: {offset}. '
                                   '더 옮기려면 above_cup 을 다시 가르치세요')
    extra = _num(entry['stacked_extra_mm'], 'pick.stacked_extra_mm', positive=False)
    if not 0.0 <= extra <= MAX_STACKED_EXTRA_MM:
        raise SkillError('config', f'pick.stacked_extra_mm 는 0~{MAX_STACKED_EXTRA_MM:g} 입니다: {extra:g}')
    return {'stacked_extra_mm': extra, 'above_cup_offset_mm': offset, 'release': entry['release'], 'open_by_rad': _num(entry['open_by_rad'], 'pick.open_by_rad'),
            'cup_moved_px': _num(entry['cup_moved_px'], 'pick.cup_moved_px')}


def _stack_config(entry) -> dict[str, float]:
    keys = ('clearance_mm', 'hover_mm', 'carry_mm', 'step_mm', 'speed')
    _keys(entry, 'stack', keys)
    out = {k: _num(entry[k], f'stack.{k}') for k in keys}
    if out['clearance_mm'] > 5.0:
        raise SkillError('config', f'stack.clearance_mm 는 5 이하입니다: {out["clearance_mm"]:g}')
    if out['carry_mm'] <= out['clearance_mm'] + out['hover_mm']:
        raise SkillError('config', 'stack.carry_mm 는 clearance_mm + hover_mm 보다 커야 합니다')
    return out


def _correct_config(entry) -> dict[str, Any]:
    _keys(entry, 'correct', _CORRECT_KEYS)
    rounds = entry['max_rounds']
    if isinstance(rounds, bool) or not isinstance(rounds, int) or rounds < 0:
        raise SkillError('config', f'correct.max_rounds 는 0 이상 정수입니다: {rounds!r}')
    return {
        'enabled': _flag(entry['enabled'], 'correct.enabled'),
        'threshold_mm': _num(entry['threshold_mm'], 'correct.threshold_mm'),
        'max_rounds': rounds,
        'max_step_mm': _num(entry['max_step_mm'], 'correct.max_step_mm'),
        'settle_s': _num(entry['settle_s'], 'correct.settle_s', positive=False),
    }


def load_gate_values(set_name: str, path: str | None = None) -> tuple[dict, list[float], str]:
    """({joint: (low, high)}, max_step per joint, file) of the policy gate config for one set.

    path defaults to configs/dual_arm.yaml, or its example on a PC without one (as arm_ik).
    """
    import yaml

    from policy_gate import normalize_max_step

    if path is None:
        path = arm_ik.CONFIG if os.path.isfile(arm_ik.CONFIG) else arm_ik.EXAMPLE_CONFIG
    try:
        limits = arm_ik.load_limits(set_name, path)
        with open(path, encoding='utf-8') as f:
            data = yaml.safe_load(f)
        max_step = normalize_max_step(data['max_step'], (set_name,))[set_name]
    except (OSError, KeyError, TypeError, ValueError, yaml.YAMLError) as exc:
        raise SkillError('config', f'{path}: {exc}') from None
    return limits, max_step, path


def set_cameras(set_name: str | None, sets_file: str = SETS_FILE) -> tuple[str, list[str]]:
    """(set name, camera names) from configs/sets.yaml. Without a name the file must have one set."""
    import yaml

    try:
        with open(sets_file, encoding='utf-8') as f:
            data = yaml.safe_load(f) or {}
    except (OSError, yaml.YAMLError) as exc:
        raise SkillError('config', f'{sets_file}: {exc}') from None
    sets = data.get('sets') if isinstance(data, dict) else None
    if not isinstance(sets, dict) or not sets:
        raise SkillError('config', f'{os.path.basename(sets_file)} 에 세트가 없습니다')
    if set_name is None:
        if len(sets) != 1:
            raise SkillError('invalid', f'세트가 여럿이라 --set 이 필요합니다: {", ".join(map(str, sets))}')
        set_name = str(next(iter(sets)))
    if set_name not in sets:
        raise SkillError('invalid', f'{os.path.basename(sets_file)} 에 세트 {set_name!r} 가 없습니다'
                                    f'(세트: {", ".join(map(str, sets))})')
    cameras = data.get('cameras') or {}
    return set_name, [str(c) for c in cameras] if isinstance(cameras, dict) else []


# ---------------------------------------------------------------- checks

def box_problem(tcp_mm, cfg) -> str | None:
    """Why a grip point is outside the work box, else None."""
    x, y, z = tcp_mm
    box, table_z = cfg['box'], cfg['table']['z_mm']
    r = math.hypot(x, y)
    zmin, zmax = (table_z + v for v in box['z_mm'])
    out = []
    if not box['x_mm'][0] <= x <= box['x_mm'][1]:
        out.append(f'x {x:.1f} mm (허용 {box["x_mm"][0]:.0f}~{box["x_mm"][1]:.0f})')
    if not box['y_mm'][0] <= y <= box['y_mm'][1]:
        out.append(f'y {y:.1f} mm (허용 {box["y_mm"][0]:.0f}~{box["y_mm"][1]:.0f})')
    if not zmin <= z <= zmax:
        out.append(f'z {z:.1f} mm (허용 {zmin:.0f}~{zmax:.0f}, 작업대 면 {table_z:.0f})')
    if not box['r_mm'][0] <= r <= box['r_mm'][1]:
        out.append(f'1번 관절 축에서 {r:.1f} mm (허용 {box["r_mm"][0]:.0f}~{box["r_mm"][1]:.0f})')
    return ', '.join(out) or None


_FINGER_MASK = np.array([n == 'finger' for n in arm_ik._ARM.names])
# Gripper axis (joint of link6, link7) to the end of the silicone tip of the real finger, measured
# 2026-12-26 (CAD 65, model.py capsule 68.9, grip point 62.4). Only the table height checks and the
# reported finger height use it: the grip point and the hand/body overlap stay those of the models.
FINGER_LENGTH_MM = 70.0
# Corners of the finger tip cross section (y, z mm in link6; y mirrored in link7), the last 10 mm of
# meshes follower_07_gripper_motorized.stl and follower_08_gripper_gear.stl. The capsule alone misses
# them when the finger is turned open.
_TIP_CORNERS_MM = tuple((y, z) for y in (-9.2, 1.1) for z in (-9.3, 9.3))
_TIP_POINTS = tuple((frame, np.array([[FINGER_LENGTH_MM, side * y, z, 1000.0] for y, z in _TIP_CORNERS_MM]) / 1000.0)
                    for frame, side in ((6, 1.0), (7, -1.0)))


def finger_tip_low_mm(qs) -> np.ndarray:
    """Lowest z (N,) of the ends of both fingers, silicone tips included, mm."""
    poses = arm_ik.model.frames(arm_ik._BASE_T, qs)
    return np.min([(poses[:, frame, 2, :] @ pts.T).min(axis=1) for frame, pts in _TIP_POINTS], axis=0) * 1000.0


def pose_metrics(qs) -> dict[str, np.ndarray]:
    """For poses (N, 6): lowest arm point (fingers aside), lowest finger point, smallest hand/body gap, mm."""
    qs = np.atleast_2d(np.asarray(qs, float))
    a, b = arm_ik._ARM.segments(qs)
    low = np.minimum(a[..., 2], b[..., 2]) - arm_ik._ARM.radii        # (N, S)
    from omx_collision_guard.distance import segment_distance

    h, k = arm_ik._PAIRS[:, 0], arm_ik._PAIRS[:, 1]
    gaps = np.stack([segment_distance(a[i, h], b[i, h], a[i, k], b[i, k]) for i in range(len(qs))])
    gaps = gaps - arm_ik._ARM.radii[h] - arm_ik._ARM.radii[k]
    return {
        'arm_low_mm': low[:, arm_ik._SURFACE_MASK].min(axis=1) * 1000.0,
        'finger_low_mm': np.minimum(low[:, _FINGER_MASK].min(axis=1) * 1000.0, finger_tip_low_mm(qs)),
        'self_gap_mm': gaps.min(axis=1) * 1000.0,
    }


def violations(qs, limits, cfg) -> np.ndarray:
    """(N, 4) amounts by which poses fail: joint limit (rad), arm below, fingers below (mm), overlap (mm). 0 = passes."""
    qs = np.atleast_2d(np.asarray(qs, float))
    lows = np.array([limits[j][0] for j in JOINTS])
    highs = np.array([limits[j][1] for j in JOINTS])
    over = np.maximum(np.maximum(lows - qs, qs - highs), 0.0).max(axis=1)
    m = pose_metrics(qs)
    floor = cfg['table']['z_mm'] + cfg['table']['clearance_mm']
    return np.stack([
        over,
        np.maximum(floor - m['arm_low_mm'], 0.0),
        np.maximum(floor - m['finger_low_mm'], 0.0),
        np.maximum(-m['self_gap_mm'], 0.0),
    ], axis=1)


_VIOLATION_NAMES = ('관절 한계', '팔이 작업대 면 가까이', '손가락이 작업대 면 가까이', '손과 몸통 겹침')
_TOL = 1e-6


def overlap_slack(v0, cfg) -> np.ndarray:
    """How much each value of violations() may grow over the start pose v0.

    0 for every value, except the hand/body overlap when the start already overlaps: the
    capsules are loose envelopes (the folded arm overlaps them by 40 to 65 mm without touching),
    and which pair is the deepest changes along a path, so closing the gripper there reads up to
    about 0.45 mm deeper. A start without overlap gets no slack."""
    allowed = np.full(4, _TOL)
    if v0[3] > _TOL:
        allowed[3] += cfg['start_overlap']['slack_mm']
    return allowed


def check_path(samples, limits, cfg) -> dict[str, Any]:
    """Check every sampled pose of a path; SkillError('path' or the end pose reason) when one fails.

    The last sample (the target) must pass. A start that already fails (the rest pose folds the
    hand onto the base capsules) is allowed only while no value gets worse than at the start
    (overlap_slack aside),
    and once a sample passes all later ones must pass.
    """
    samples = np.atleast_2d(np.asarray(samples, float))
    v = violations(samples, limits, cfg)
    end = v[-1]
    if (end > _TOL).any():
        i = int(np.argmax(end > _TOL))
        code = ('joint_limit', 'surface', 'surface', 'self')[i]
        raise SkillError(code, f'목표 자세: {_VIOLATION_NAMES[i]} {end[i]:.3f}')
    allowed = overlap_slack(v[0], cfg)
    clear = False
    for n in range(len(samples)):
        bad = v[n] > _TOL
        if not bad.any():
            clear = True
            continue
        i = int(np.argmax(bad))
        where = f'경로 {n}/{len(samples) - 1}번째 자세({n / max(1, len(samples) - 1) * 100:.0f}%)'
        if clear:
            raise SkillError('path', f'{where}: {_VIOLATION_NAMES[i]} {v[n][i]:.3f}')
        worse = v[n] > v[0] + allowed
        if worse.any():
            j = int(np.argmax(worse))
            raise SkillError('path', f'{where}: 시작 자세에서 벗어나는 동안 {_VIOLATION_NAMES[j]} 이 '
                                     f'시작 {v[0][j]:.3f} 보다 나빠집니다({v[n][j]:.3f})')
    return _path_summary(samples, v)


def check_hold(samples, limits, cfg) -> dict[str, Any]:
    """Path check of a gripper command: the arm stays where it is (or comes back inside the gate limits).

    In the resting pose the model already fails (hand/body overlap 59.6 mm, joint3 past its limit), so
    the target cannot pass check_path. Here no value may get worse than at the start (overlap_slack
    aside) anywhere along the path, the end included. From a start that passes everything this is check_path."""
    samples = np.atleast_2d(np.asarray(samples, float))
    v = violations(samples, limits, cfg)
    worse = v > v[0] + overlap_slack(v[0], cfg)
    if worse.any():
        n = int(np.argmax(worse.any(axis=1)))
        j = int(np.argmax(worse[n]))
        code = ('joint_limit', 'surface', 'surface', 'self')[j]
        where = '목표 자세' if n == len(samples) - 1 else f'경로 {n}/{len(samples) - 1}번째 자세'
        raise SkillError(code, f'{where}: {_VIOLATION_NAMES[j]} {v[n][j]:.3f}'
                               + (f' (시작 {v[0][j]:.3f} 보다 나빠짐)' if v[0][j] > _TOL else ''))
    return _path_summary(samples, v)


def _path_summary(samples, v) -> dict[str, Any]:
    m = pose_metrics(samples)
    start_bad = [f'{_VIOLATION_NAMES[i]} {v[0][i]:.3f}' for i in range(4) if v[0][i] > _TOL]
    return {
        'samples': len(samples),
        'min_arm_mm': round(float(m['arm_low_mm'].min()), 1),
        'min_finger_mm': round(float(m['finger_low_mm'].min()), 1),
        'min_self_gap_mm': round(float(m['self_gap_mm'].min()), 1),
        'start_violation': ', '.join(start_bad) or None,
        'start_overlap_mm': round(float(v[0][3]), 3),
        'max_overlap_mm': round(float(v[:, 3].max()), 3),
    }


def creep_ref(p, ref: float | None = None) -> float | None:
    """Smallest start overlap (mm) once step p has begun; None when it starts clear or folds to park."""
    first = p.path.get('start_overlap_mm', 0.0)
    if p.cmd == 'park_fold' or first <= 0.0:
        return None
    return first if ref is None else min(ref, first)


def limit_creep(steps, cfg, ref: float | None = None) -> float | None:
    """The slack of overlap_slack counts once, not once per command.

    ref is the smallest start overlap (mm) since the arm got into the overlap: a series of
    commands that each start from the command before may not go deeper than ref + slack.
    Returns the ref for the next command, None after a step that ends clear or folds to park
    (check_fold has its own bound). SkillError('self') when a step goes deeper."""
    for p in steps:
        ref = creep_ref(p, ref)
        if ref is None:
            continue
        deepest = p.path['max_overlap_mm']
        if deepest > ref + cfg['start_overlap']['slack_mm'] + 1e-3:
            raise SkillError('self', f'손과 몸통 겹침 {deepest:.3f} mm: 접힌 자리의 이전 명령들까지 합쳐 '
                                     f'{ref:.3f} mm 에서 {cfg["start_overlap"]["slack_mm"]:g} mm 넘게 깊어집니다')
        if violations([p.target], p.limits, cfg)[0][3] <= _TOL:
            ref = None
    return ref


# ---------------------------------------------------------------- trajectories

def min_jerk(s):
    s = np.clip(s, 0.0, 1.0)
    return s ** 3 * (10.0 - 15.0 * s + 6.0 * s * s)


MIN_JERK_PEAK = 1.875   # peak of d/ds min_jerk(s): peak speed = 1.875 * distance / duration


def joint_speeds(cfg, max_step, speed: float | None = None) -> tuple[np.ndarray, bool]:
    """Per joint speed limit (rad/s) and whether a requested speed was lowered to the limit."""
    move = cfg['move']
    arm = move['joint_speed']
    limited = False
    if speed is not None:
        if not (math.isfinite(speed) and speed > 0):
            raise SkillError('invalid', f'--speed {speed!r}')
        if speed > arm:
            limited = True
        arm = min(arm, speed)
    v = np.array([arm] * ARM_N + [move['gripper_speed']])
    gate_cap = 0.9 * np.asarray(max_step, float) * move['rate_hz']
    v = np.minimum(v, gate_cap)
    if speed is not None and speed > float(v[:ARM_N].min()) + 1e-12:
        limited = True
    return v, limited


def timed_trajectory(start, target, v_max, cfg) -> tuple[float, np.ndarray, np.ndarray]:
    """(duration s, times (N,), points (N, 6)): min-jerk from start to target sampled at move.rate_hz.

    No joint goes faster than v_max (per joint, rad/s). The first point is one period after start.
    """
    start, target = np.asarray(start, float), np.asarray(target, float)
    move = cfg['move']
    delta = np.abs(target - start)
    duration = max(move['min_duration_s'], float((MIN_JERK_PEAK * delta / v_max).max()))
    dt = 1.0 / move['rate_hz']
    n = max(1, math.ceil(duration / dt - 1e-9))
    duration = n * dt
    times = np.arange(1, n + 1) * dt
    points = start + (target - start) * min_jerk(times / duration)[:, None]
    points[-1] = target
    return duration, times, points


def path_samples(start, target, step_rad: float) -> np.ndarray:
    """Poses along the joint-space line from start to target, at most step_rad apart (both ends kept)."""
    start, target = np.asarray(start, float), np.asarray(target, float)
    n = max(1, math.ceil(float(np.abs(target - start).max()) / step_rad))
    return start + (target - start) * np.linspace(0.0, 1.0, n + 1)[:, None]


@dataclass
class Plan:
    cmd: str
    start: list[float]
    target: list[float]
    duration: float
    times: np.ndarray
    points: np.ndarray
    speed_limited: bool
    path: dict
    info: dict = field(default_factory=dict)
    gripper_moves: bool = False
    limits: dict = field(default_factory=dict)
    expect: Any = None      # callable(measured, gripper_still) -> (arrived, detail) instead of arrival()'s own check

    def summary(self, every_s: float = 0.1) -> dict[str, Any]:
        step = max(1, int(round(every_s / (self.times[1] - self.times[0])))) if len(self.times) > 1 else 1
        keep = list(range(0, len(self.times), step))
        if keep[-1] != len(self.times) - 1:
            keep.append(len(self.times) - 1)
        return {
            'start_q': _r(self.start), 'target_q': _r(self.target),
            'target_tcp_mm': _r(arm_ik.fk(self.target)['tcp_mm'], 1),
            'duration_s': round(self.duration, 3), 'points': len(self.times),
            'speed_limited': self.speed_limited,
            'max_speed_rad_s': _r(np.abs(np.diff(np.vstack([self.start, self.points]), axis=0)).max(axis=0)
                                  / (self.times[0] if len(self.times) else 1.0)),
            'path': self.path, **self.info,
            'trajectory': [[round(float(self.times[i]), 3), _r(self.points[i])] for i in keep],
        }


def _r(values, nd: int = 4):
    return [round(float(v), nd) for v in values]


START_OUTSIDE_MAX_RAD = 0.1   # a start further outside the gate limits is refused

# What a person does to each joint, power off, to bring its value (up, down).
_HAND_MOVES = {
    'joint1': ('팔 전체를 왼쪽(위에서 보아 반시계)으로 돌리기', '팔 전체를 오른쪽(위에서 보아 시계)으로 돌리기'),
    'joint2': ('위팔을 앞으로 세우기', '위팔을 뒤로 눕히기'),
    'joint3': ('팔꿈치에서 팔뚝 앞쪽을 내리기', '팔꿈치에서 팔뚝 앞쪽을 들기'),
    'joint4': ('손끝을 아래·몸통 쪽으로 접기', '손끝을 앞·위쪽으로 들기'),
    'joint5': ('손목 돌리기(값이 커지는 쪽)', '손목 돌리기(값이 작아지는 쪽)'),
    'gripper_joint_1': ('손가락 벌리기', '손가락 오므리기'),
}


def check_start(start, limits) -> None:
    """SkillError('joint_limit') when a joint starts more than START_OUTSIDE_MAX_RAD outside the gate
    limits, saying which joint a person has to move, which way and how far."""
    out = []
    for j, v in zip(JOINTS, start):
        low, high = limits[j]
        inside = min(max(float(v), low), high)
        need = inside - float(v)
        if abs(need) > START_OUTSIDE_MAX_RAD + 1e-9:
            out.append(f'{j} {float(v):+.3f} rad (한계 {low:g}~{high:g}): {_HAND_MOVES[j][0 if need > 0 else 1]}, '
                       f'{math.degrees(need):+.0f}° (적어도 {math.degrees(abs(need) - START_OUTSIDE_MAX_RAD):.0f}°)')
    if out:
        raise SkillError('joint_limit', f'지금 자세가 관절 한계 밖으로 {START_OUTSIDE_MAX_RAD} rad 넘게 나가 있습니다. '
                                        '팔을 끄고(./omx stop) 손으로 옮긴 뒤 다시 켜세요. ' + '; '.join(out))


def kept_gripper(start, limits, cfg) -> float:
    """Gripper value an arm move sends: the start value. A gripper pressed further shut than the gate
    allows (measured -0.153, limit -0.11) becomes the close command, which the gate forwards."""
    g = float(start[-1])
    return cfg['gripper']['close'] if g < limits[JOINTS[-1]][0] else g


def check_joint4(target, cfg) -> None:
    """SkillError('joint4') when a target puts joint 4 past move.joint4_max_rad. The path is a line in
    joint space, so between a start and a target below the limit it stays below; coming back down is allowed."""
    top = cfg['move']['joint4_max_rad']
    if float(target[3]) > top + 1e-9:
        raise SkillError('joint4', f'joint4 {float(target[3]):.3f} rad > {top:g} rad')


def make_plan(cmd: str, start, target, limits, max_step, cfg, speed=None, info=None, box_check=True,
              path_check=None) -> Plan:
    """Check the target and the path from start, then time the trajectory.

    path_check(samples, limits, cfg) -> dict replaces check_path (park's fold uses check_fold)."""
    start = [float(v) for v in start]
    target = [float(v) for v in target]
    if len(start) != len(JOINTS) or len(target) != len(JOINTS) \
            or not all(math.isfinite(v) for v in start + target):
        raise SkillError('invalid', f'자세는 유한한 값 {len(JOINTS)}개입니다')
    check_start(start, limits)
    if path_check is not check_hold:       # a gripper command does not move the arm
        check_joint4(target, cfg)
    if box_check:
        problem = box_problem(arm_ik.fk(target)['tcp_mm'], cfg)
        if problem:
            raise SkillError('box', problem)
    path = (path_check or check_path)(path_samples(start, target, cfg['move']['path_step_rad']), limits, cfg)
    # The gate drops any target outside its limits. A start just outside (the resting joint2
    # sits on its motor limit, 0.057 rad past the gate limit) begins at the nearest limit:
    # the gate then steps the follower there at its max_step per message.
    inside = [min(max(v, limits[j][0]), limits[j][1]) for j, v in zip(JOINTS, start)]
    clipped = {j: [round(a, 4), round(b, 4)] for j, a, b in zip(JOINTS, start, inside) if abs(a - b) > 1e-12}
    info = dict(info or {})
    if clipped:
        info['start_clipped'] = clipped
    v_max, limited = joint_speeds(cfg, max_step, speed)
    duration, times, points = timed_trajectory(inside, target, v_max, cfg)
    return Plan(cmd, inside, target, duration, times, points, limited, path, info,
                gripper_moves=abs(target[-1] - kept_gripper(start, limits, cfg)) > 1e-9, limits=limits)


def _ik(xyz, start, cfg, limits, pitch_deg, roll, yaw_deg):
    problem = box_problem(xyz, cfg)
    if problem:
        raise SkillError('box', problem)
    try:
        sol = arm_ik.solve(*xyz, pitch_deg=pitch_deg, roll=roll, yaw_deg=yaw_deg, limits=limits,
                           surface_z_mm=cfg['table']['z_mm'], surface_margin_mm=cfg['table']['clearance_mm'])
    except arm_ik.IKError as exc:
        raise SkillError(exc.code, exc.detail) from None
    return sol.q + [kept_gripper(start, limits, cfg)], sol


def plan_move_to(start, xyz, limits, max_step, cfg, pitch_deg=90.0, roll=None, yaw_deg=None, speed=None) -> Plan:
    """Grip point to xyz mm. Without roll or yaw joint 5 keeps its present value."""
    xyz = _finite3(xyz, '목표')
    if roll is not None and yaw_deg is not None:
        raise SkillError('invalid', '--roll 과 --yaw 는 함께 쓰지 않습니다')
    if roll is None and yaw_deg is None:
        roll = float(start[ARM_N - 1])
    target, sol = _ik(xyz, start, cfg, limits, pitch_deg, roll if roll is not None else 0.0, yaw_deg)
    return make_plan('move_to', start, target, limits, max_step, cfg, speed,
                     {'goal_mm': _r(xyz, 1), 'pitch_deg': round(sol.pitch_deg, 2), 'elbow': sol.elbow})


def plan_move_by(start, dxyz, limits, max_step, cfg, speed=None, from_goal=None) -> Plan:
    """Grip point moved by dxyz mm from where start puts it, keeping its pitch and joint 5.

    from_goal: the goal of the last command when start is that command. After a sag
    correction the command sits off the goal by the sag; the step is taken from the goal."""
    dxyz = _finite3(dxyz, '이동량')
    dist = math.sqrt(sum(d * d for d in dxyz))
    if dist > cfg['move']['max_move_mm'] + 1e-9:
        raise SkillError('max_move', f'{dist:.1f} mm > {cfg["move"]["max_move_mm"]:.0f} mm')
    now = arm_ik.fk(start[:ARM_N])
    pitch = max(-90.0, min(90.0, now['pitch_deg']))
    base = list(now['tcp_mm']) if from_goal is None else _finite3(from_goal, '지난 목표')
    goal = [c + d for c, d in zip(base, dxyz)]
    target, sol = _ik(goal, start, cfg, limits, pitch, float(start[ARM_N - 1]), None)
    return make_plan('move_by', start, target, limits, max_step, cfg, speed,
                     {'from_tcp_mm': _r(base, 1), 'goal_mm': _r(goal, 1),
                      'pitch_deg': round(pitch, 2), 'elbow': sol.elbow})


def plan_move_joints(start, q5, limits, max_step, cfg, speed=None, cmd='move_joints') -> Plan:
    q5 = [float(v) for v in q5]
    if len(q5) != ARM_N or not all(math.isfinite(v) for v in q5):
        raise SkillError('invalid', f'관절 값 {ARM_N}개(rad)가 필요합니다: {q5!r}')
    return make_plan(cmd, start, q5 + [kept_gripper(start, limits, cfg)], limits, max_step, cfg, speed)


def gripper_value(cmd: str, cfg, fraction=None) -> float:
    g = cfg['gripper']
    if cmd == 'open':
        return g['open']
    if cmd == 'close':
        return g['close']
    try:
        f = float(fraction)
    except (TypeError, ValueError):
        raise SkillError('invalid', f'grip 값 {fraction!r}') from None
    if not (math.isfinite(f) and 0.0 <= f <= 1.0):
        raise SkillError('invalid', f'grip 값은 0(닫힘)~1(열림)입니다: {fraction!r}')
    return g['close'] + (g['open'] - g['close']) * f


def plan_gripper(start, value, limits, max_step, cfg, cmd='grip') -> Plan:
    """Gripper to value (rad), the arm kept. The box is not checked: the arm does not move.

    Except from a pose just outside the gate limits (the resting pose: joint3 1.729 > 1.65): the gate
    drops a target outside its limits, so the arm joints are held at the nearest limit (at most
    START_OUTSIDE_MAX_RAD away, as make_plan allows for a start), reported as arm_clipped."""
    arm = [float(v) for v in start[:ARM_N]]
    held = [min(max(v, limits[j][0]), limits[j][1]) for j, v in zip(JOINTS, arm)]
    info = {'gripper_target': round(float(value), 4)}
    clipped = {j: [round(a, 4), round(b, 4)] for j, a, b in zip(JOINTS, arm, held) if abs(a - b) > 1e-12}
    if clipped and all(abs(a - b) <= START_OUTSIDE_MAX_RAD + 1e-9 for a, b in zip(arm, held)):
        arm = held
        info['arm_clipped'] = clipped
    plan = make_plan(cmd, start, arm + [float(value)], limits, max_step, cfg, None, info, box_check=False,
                     path_check=check_hold)
    plan.gripper_moves = abs(float(value) - float(start[-1])) > 1e-9    # also from past the closed limit
    return plan


def _finite3(values, label):
    try:
        out = [float(v) for v in values]
    except (TypeError, ValueError):
        raise SkillError('invalid', f'{label} {values!r}') from None
    if len(out) != 3 or not all(math.isfinite(v) for v in out):
        raise SkillError('invalid', f'{label} {values!r}')
    return out


def plan_corrected(start, command_goal, pitch_deg, roll, limits, max_step, cfg, speed=None) -> Plan:
    """A sag correction: the grip point goal shifted to command_goal, every check again (box, IK, path)."""
    target, sol = _ik(_finite3(command_goal, '보정 목표'), start, cfg, limits, pitch_deg, roll, None)
    return make_plan('correct', start, target, limits, max_step, cfg, speed,
                     {'command_goal_mm': _r(command_goal, 1), 'elbow': sol.elbow})


# ---------------------------------------------------------------- park

def park_target(cfg, gripper: float) -> list[float]:
    return [float(v) for v in cfg['park']['q_rad']] + [float(gripper)]


def park_status(q6, cfg) -> dict[str, Any]:
    """Whether the arm is folded at park: joints 2..4 (the ones that drop when the power goes)
    within park.tolerance_rad. Joint 1 (vertical axis) and joint 5 (roll) do not drop."""
    park = cfg['park']['q_rad']
    err = {JOINTS[i]: float(q6[i]) - park[i] for i in (1, 2, 3)}
    worst = max(err, key=lambda j: abs(err[j]))
    return {'at_park': all(abs(e) <= cfg['park']['tolerance_rad'] for e in err.values()),
            'park_error_rad': {j: round(e, 4) for j, e in err.items()},
            'park_worst': f'{worst} {err[worst]:+.3f} rad (허용 {cfg["park"]["tolerance_rad"]})'}


FOLD_DIP_MM = 5.0


def check_fold(samples, limits, cfg) -> dict[str, Any]:
    """Path check of the fold into park. Joint limits and the table (arm and fingers above
    table + clearance) as check_path, and every arm and finger point also above park.floor_mm in
    the base frame (the surface the arm stands on). The hand/body capsules overlap near the
    folded pose (the rest pose overlaps them by about 60 mm, model.py capsules are loose
    envelopes), so the overlap may only appear at the end of the path and only grow towards
    park, never past park.max_self_overlap_mm: the reverse of leaving the rest pose."""
    samples = np.atleast_2d(np.asarray(samples, float))
    v = violations(samples, limits, cfg)
    m = pose_metrics(samples)
    n_last = len(samples) - 1
    for n in range(len(samples)):
        where = f'경로 {n}/{n_last}번째 자세({n / max(1, n_last) * 100:.0f}%)'
        for i in (0, 1, 2):
            if v[n][i] > _TOL:
                raise SkillError('park', f'{where}: {_VIOLATION_NAMES[i]} {v[n][i]:.3f}')
        low = min(m['arm_low_mm'][n], m['finger_low_mm'][n])
        if low < cfg['park']['floor_mm'] - _TOL:
            raise SkillError('park', f'{where}: 팔·손가락 최저점 {low:.1f} mm < park.floor_mm {cfg["park"]["floor_mm"]:.0f} mm')
    overlap = v[:, 3]
    if overlap[-1] > cfg['park']['max_self_overlap_mm'] + _TOL:
        raise SkillError('park', f'park 자세의 손·몸통 겹침 {overlap[-1]:.1f} mm > park.max_self_overlap_mm '
                                 f'{cfg["park"]["max_self_overlap_mm"]:.0f}')
    # Once the overlap appears it may only grow towards park and never clears again. The
    # smallest distance switches between capsule pairs on the way, which dips it a little
    # (closed gripper 0.1 mm, open 1.0 rad up to 4.1 mm): FOLD_DIP_MM.
    peak = 0.0
    for n in range(1, len(samples)):
        if peak > _TOL and overlap[n] <= _TOL:
            raise SkillError('park', f'경로 {n}/{n_last}번째 자세: 손·몸통 겹침이 생겼다가 사라집니다(겹쳤다 빠졌다 다시 겹침)')
        if peak > _TOL and overlap[n] < peak - FOLD_DIP_MM:
            raise SkillError('park', f'경로 {n}/{n_last}번째 자세: 손·몸통 겹침이 park 쪽으로만 늘어야 하는데 '
                                     f'{peak:.1f} → {overlap[n]:.1f} mm 로 줄어듭니다(겹쳤다 빠졌다 다시 겹침)')
        peak = max(peak, overlap[n])
    if overlap[0] > _TOL:
        raise SkillError('park', f'출발 자세가 이미 손·몸통 겹침 {overlap[0]:.1f} mm 입니다. home 으로 먼저 옮기세요')
    return {
        'samples': len(samples),
        'min_arm_mm': round(float(m['arm_low_mm'].min()), 1),
        'min_finger_mm': round(float(m['finger_low_mm'].min()), 1),
        'end_self_overlap_mm': round(float(overlap[-1]), 1),
        'overlap_from_sample': int(np.argmax(overlap > _TOL)) if (overlap > _TOL).any() else None,
    }


def plan_park(start, limits, max_step, cfg, speed=None) -> list[Plan]:
    """Steps to park from start: close the gripper, lift, fold. Each step starts where the last ends.

    Lift: the grip point straight up to park.lift_mm above the table (pitch and joint 5 kept)
    when it is lower; if that is refused, home. Already at park (park_status, the rest pose
    included): no step, the gripper is left as it is (the arm does not drop from there)."""
    start = [float(v) for v in start]
    steps: list[Plan] = []
    park = cfg['park']
    if park_status(start, cfg)['at_park']:
        return steps
    check_start(start, limits)
    if park['close_gripper'] and abs(start[-1] - cfg['gripper']['close']) > 1e-9:
        steps.append(plan_gripper(start, cfg['gripper']['close'], limits, max_step, cfg, cmd='park_close'))
        start = steps[-1].target
    now = arm_ik.fk(start[:ARM_N])
    lift_z = cfg['table']['z_mm'] + park['lift_mm']
    lift = None
    if now['tcp_mm'][2] < lift_z - 1e-6 or (violations([start], limits, cfg)[0] > _TOL).any():
        goal = [now['tcp_mm'][0], now['tcp_mm'][1], lift_z]
        try:
            target, _ = _ik(goal, start, cfg, limits, max(-90.0, min(90.0, now['pitch_deg'])), float(start[ARM_N - 1]), None)
            lift = make_plan('park_lift', start, target, limits, max_step, cfg, speed, {'goal_mm': _r(goal, 1)})
        except SkillError as first:
            try:
                lift = plan_move_joints(start, cfg['home'], limits, max_step, cfg, speed, cmd='park_lift')
                lift.info['lift'] = f'home (위로 곧장 올리기 거부: {first.code} {first.detail})'
            except SkillError as exc:
                raise SkillError(exc.code, f'park 전 들어 올리기: {exc.detail} (위로 곧장: {first.detail})') from None
    if lift is not None:
        steps.append(lift)
        start = lift.target
    steps.append(make_plan('park_fold', start, park_target(cfg, start[-1]), limits, max_step, cfg, speed,
                           box_check=False, path_check=check_fold))
    return steps


# ---------------------------------------------------------------- gate, start pose, arrival

def gate_problem(text: str | None) -> tuple[str, str] | None:
    """(code, detail) when the gate state stops a command, else None. Active alone is fine:
    a trial of an earlier skill command stays open for idle_gap_s; other senders are checked apart."""
    if text is None:
        return 'gate_off', ('관문 상태(/policy_gate/state)가 오지 않습니다. 리더와 함께 켰거나(리더 모드에서는 관문이 꺼짐) '
                            '관문이 시작되지 않았습니다. ./omx stop 뒤 ./omx start <세트> --no-leader')
    try:
        state = json.loads(text)
    except ValueError:
        return 'gate_closed', f'관문 상태를 읽지 못했습니다: {text}'
    if not isinstance(state, dict):
        return 'gate_closed', f'관문 상태를 읽지 못했습니다: {text}'
    if state.get('blocked'):
        return 'gate_closed', f'정지가 확인되지 않아 막혀 있습니다: {state["blocked"]}'
    if state.get('stopping'):
        return 'gate_closed', '관문이 팔을 멈추는 중입니다'
    if state.get('pose_hold_off'):
        return 'gate_closed', './omx pose 가 팔을 옮기는 중입니다'
    return None


def other_sources(policy_publishers, command_publishers, me: str) -> list[str]:
    """Programs other than this one and the gate that send to the set's policy or command topic."""
    out = {f'{n} (정책 토픽)' for n in policy_publishers if n != me}
    out |= {f'{n} (명령 토픽)' for n in command_publishers if n not in (me, GATE_NODE)}
    return sorted(out)


def _saved_poses(saved) -> tuple[list[float], list[float]] | None:
    """(command, measured after it) of the saved last command, or None when it is missing or broken."""
    try:
        command = [float(v) for v in saved['command']]
        after = [float(v) for v in saved['measured']]
    except (TypeError, KeyError, ValueError):
        return None
    if len(command) != len(JOINTS) or len(after) != len(JOINTS) \
            or not all(math.isfinite(v) for v in command + after):
        return None
    return command, after


def choose_start(measured, saved: dict | None, still_tol: float, arm_tol: float | None = None) -> tuple[list[float], str]:
    """Start pose of the arm joints: the last command when the arm is still where it left it, else measured.

    saved = {'command': 6 values, 'measured': 6 values after it}. Two checks on joint1..joint5:
      - the arm has not moved since that command ended (measured within still_tol of 'measured'),
      - the command was reached: measured within arm_tol of it (default still_tol). The arm
        stops short of its command under its own weight (R3: 0.03 to 0.05 rad at 100 mm), so
        run() passes arrive.tolerance_rad: a command that arrived is within it by definition, a
        failed one usually is not. Starting from measured after a sag would first drop the arm
        by the sag (the gate steps from the last command to measured) and then sag again.
    The gripper value is decided by keep_gripper, not here."""
    measured = [float(v) for v in measured]
    poses = _saved_poses(saved)
    if poses is None:
        return measured, 'measured'
    command, after = poses
    arm_tol = still_tol if arm_tol is None else arm_tol
    if max(abs(m - a) for m, a in zip(measured[:ARM_N], after[:ARM_N])) <= still_tol \
            and max(abs(m - c) for m, c in zip(measured[:ARM_N], command[:ARM_N])) <= arm_tol:
        return command[:ARM_N] + measured[ARM_N:], 'last_command'
    return measured, 'measured'


def keep_gripper(start, measured, saved: dict | None, gripper_tol: float) -> tuple[list[float], str]:
    """The gripper starts from its last command (open, close, grip, or kept by an arm move) whatever
    the arm joints start from, while the gripper has not moved since (measured within gripper_tol of
    the value measured after that command). A gripper closed on a cube stops short of its command
    (-0.10 sent, 0.3 measured); sending the measured value with an arm move would loosen the grip.
    Without a saved command, or when someone moved the gripper since: the measured value."""
    start = [float(v) for v in start]
    poses = _saved_poses(saved)
    if poses is None:
        return start, 'measured'
    command, after = poses
    if abs(float(measured[-1]) - after[-1]) <= gripper_tol:
        return start[:ARM_N] + [command[-1]], 'last_command'
    return start[:ARM_N] + [float(measured[-1])], 'measured'


def arrival(measured, plan: Plan, cfg, gripper_still: bool) -> tuple[bool, dict]:
    """(arrived, detail). The arm joints must be within tolerance. A gripper command must reach its
    value, or (closing) stop on an object; an arm command does not check the gripper."""
    if plan.expect is not None:
        return plan.expect(measured, gripper_still)
    tol, gtol = cfg['arrive']['tolerance_rad'], cfg['arrive']['gripper_tolerance_rad']
    err = [m - t for m, t in zip(measured, plan.target)]
    arm_ok = all(abs(e) <= tol for e in err[:ARM_N])
    detail: dict[str, Any] = {'error_rad': _r(err)}
    if not plan.gripper_moves:
        return arm_ok, detail
    g_err = err[-1]
    if abs(g_err) <= gtol:
        return arm_ok, detail
    closing = plan.target[-1] < plan.start[-1]
    if closing and g_err > 0 and gripper_still:
        detail['gripper_blocked'] = True      # stopped before the closed value: something between the fingers
        return arm_ok, detail
    return False, detail


# ---------------------------------------------------------------- running a plan

class Link:
    """What run_plan needs from ROS. RosLink implements it; tests use a fake."""

    name = 'arm_skill'

    def now(self) -> float: ...
    def sleep(self, seconds: float) -> None: ...
    def joint_state(self) -> tuple[float, list[float]] | None: ...       # (receive time, 6 values)
    def gate_state(self) -> str | None: ...
    def gate_outputs(self) -> tuple[int, float | None, list[float] | None]: ...   # (count, last time, last values)
    def publishers(self) -> tuple[list[str], list[str]]: ...             # (policy topic, command topic)
    def publish(self, q6) -> None: ...


def wait_inputs(link: Link, cfg) -> list[float]:
    """Fresh joint values once the joint state and the gate state arrived; SkillError otherwise."""
    gate = cfg['gate']
    end = link.now() + gate['wait_s']
    while True:
        js = link.joint_state()
        fresh = js is not None and link.now() - js[0] <= gate['state_max_age_s']
        if fresh and link.gate_state() is not None:
            break
        if link.now() >= end:
            break
        link.sleep(0.05)
    js = link.joint_state()
    if js is None or link.now() - js[0] > gate['state_max_age_s']:
        raise SkillError('no_state', '팔로워가 켜져 있는지(./omx status) 보세요')
    return list(js[1])


def preflight(link: Link, cfg) -> list[float]:
    """Measured pose, after the checks that must pass before anything is sent."""
    measured = wait_inputs(link, cfg)
    problem = gate_problem(link.gate_state())
    if problem:
        raise SkillError(*problem)
    others = other_sources(*link.publishers(), link.name)
    if others:
        raise SkillError('other_source', ', '.join(others) + '. 리더가 켜져 있으면 ./omx stop 뒤 '
                                                           './omx start <세트> --no-leader, 추론 중이면 멈추세요')
    return measured


def run_plan(link: Link, plan: Plan, cfg, settle_s: float = 0.0) -> dict[str, Any]:
    """Send a checked plan through the gate and wait for arrival. Returns the result fields;
    SkillError when the gate does not take the targets or the arm does not arrive.

    1. The start pose is sent until the gate forwards it (a new gate trial drops its first
       target and waits for fresh inputs, up to gate.wait_s). Nothing moves before that.
    2. The trajectory, one point per period. The gate must forward within gate.output_gap_s
       and its state must not show a stop; joint states must stay fresh.
    3. The target is held until the arm arrives or arrive.timeout_s runs out. With settle_s > 0
       it is held after arrival until the arm joints are still (arrive.still_rad over
       arrive.still_s) or settle_s has passed, so that the reported pose has stopped sagging.
    On a failure nothing more is sent: the gate ends its trial after idle_gap_s and the
    follower stays at the last target the gate forwarded.
    """
    move, gate, arrive = cfg['move'], cfg['gate'], cfg['arrive']
    dt = 1.0 / move['rate_hz']
    sent = 0
    started = link.now()
    result: dict[str, Any] = {}

    def fail(code, detail, exit_code=None):
        count, _, last = link.gate_outputs()
        extra = {'sent': sent, 'gate_out': count - out0,
                 'gate_last_output': _r(last) if last is not None and count > out0 else None,
                 'elapsed_s': round(link.now() - started, 3)}
        js = link.joint_state()
        if js is not None:
            extra['final_q'] = _r(js[1])
        raise SkillError(code, detail, exit_code, extra)

    def watch(since_out: float | None):
        problem = gate_problem(link.gate_state())
        if problem:
            fail(problem[0], problem[1], EXIT_MOVE_FAILED)
        js = link.joint_state()
        if js is None or link.now() - js[0] > gate['state_max_age_s']:
            fail('no_state', '움직이는 중 관절 상태가 끊겼습니다', EXIT_MOVE_FAILED)
        count, last_t, _ = link.gate_outputs()
        if since_out is not None and count > out0:
            if link.now() - last_t > gate['output_gap_s']:
                fail('gate_rejected', f'{link.now() - last_t:.2f} s 동안 관문 출력 없음. 관문 기록(policy_gate.log)을 보세요')
        return js

    out0 = link.gate_outputs()[0]
    # 1. prime
    deadline = link.now() + gate['wait_s']
    while link.gate_outputs()[0] == out0:
        if link.now() >= deadline:
            fail('gate_closed', f'{gate["wait_s"]:.1f} s 안에 관문이 첫 목표를 내보내지 않았습니다(관문이 모터 상태·영상·관절 상태를 '
                                '받고 있는지 policy_gate.log 를 보세요). 팔은 움직이지 않았습니다', EXIT_NOT_READY)
        problem = gate_problem(link.gate_state())
        if problem:
            fail(problem[0], problem[1], EXIT_NOT_READY)
        link.publish(plan.start)
        sent += 1
        link.sleep(dt)
    result['primed_s'] = round(link.now() - started, 3)
    # 2. trajectory
    next_t = link.now()
    for q in plan.points:
        watch(0.0)
        link.publish(q)
        sent += 1
        next_t += dt
        link.sleep(max(0.0, next_t - link.now()))
    # 3. hold and wait for arrival
    deadline = link.now() + arrive['timeout_s']
    history: list[tuple[float, list[float]]] = []
    arrived_at = None
    while True:
        js = watch(0.0)
        t = link.now()
        history.append((t, list(js[1])))
        while history and t - history[0][0] > arrive['still_s']:
            history.pop(0)
        full = len(history) >= 2 and history[-1][0] - history[0][0] >= arrive['still_s'] * 0.9

        def spread(i):
            return max(h[1][i] for h in history) - min(h[1][i] for h in history)

        still = full and spread(len(JOINTS) - 1) <= arrive['still_rad']
        ok, detail = arrival(js[1], plan, cfg, still)
        if ok:
            if arrived_at is None:
                arrived_at = t
            arm_still = full and all(spread(i) <= arrive['still_rad'] for i in range(ARM_N))
            if settle_s <= 0.0 or arm_still or t - arrived_at >= settle_s:
                if settle_s > 0.0:
                    result['settled'] = bool(arm_still)
                    result['settle_s'] = round(t - arrived_at, 3)
                break
        if t >= deadline:
            worst = ', '.join(f'{j} {e:+.3f}' for j, e in zip(JOINTS, detail['error_rad'])
                              if abs(e) > (arrive['gripper_tolerance_rad'] if j == JOINTS[-1] else arrive['tolerance_rad']))
            fail('not_arrived', f'궤적 뒤 {arrive["timeout_s"]:.1f} s 안에 도착하지 않음({worst} rad)')
        link.publish(plan.target)
        sent += 1
        next_t = t + dt
        link.sleep(max(0.0, next_t - link.now()))
    count, _, last = link.gate_outputs()
    result.update(detail)
    tcp = arm_ik.fk(js[1])['tcp_mm']
    diff = [a - b for a, b in zip(tcp, arm_ik.fk(plan.target)['tcp_mm'])]
    result.update({
        'tcp_error_mm': round(math.sqrt(sum(d * d for d in diff)), 1),     # reported only; arrival is judged in rad
        'tcp_error_xyz_mm': _r(diff, 1),
        'arrived': True, 'sent': sent, 'gate_out': count - out0,
        'gate_last_output': _r(last) if last is not None else None,
        'gate_final_diff_rad': round(max(abs(a - b) for a, b in zip(last, plan.target)), 6) if last else None,
        'final_q': _r(js[1]), 'final_tcp_mm': _r(arm_ik.fk(js[1])['tcp_mm'], 1),
        'elapsed_s': round(link.now() - started, 3),
    })
    return result


def tcp_error(q6, goal) -> tuple[float, list[float]]:
    diff = [a - b for a, b in zip(arm_ik.fk(q6)['tcp_mm'], goal)]
    return math.sqrt(sum(d * d for d in diff)), diff


def run_corrected(link: Link, plan: Plan, goal, pitch_deg: float, roll: float, limits, max_step, cfg,
                  speed=None, enabled: bool | None = None) -> tuple[Plan, dict[str, Any], dict[str, Any]]:
    """run_plan, then shift the goal sent by the measured grip point error and send again.

    The joints stop short under load (R3: joint2 and joint3 0.03 to 0.05 rad, the grip point 8 to
    14 mm low at 100 mm height, the same every time). The goal sent becomes goal - error, then
    goal - error1 - error2, at most correct.max_rounds times. A shift larger than correct.max_step_mm
    is not sent (status too_large); a shifted goal refused by a check is not sent (status refused).
    Returns (last plan run, its result, correction record)."""
    c = cfg['correct']
    enabled = c['enabled'] if enabled is None else enabled
    settle = c['settle_s'] if enabled else 0.0
    result = run_plan(link, plan, cfg, settle)
    err, diff = tcp_error(result['final_q'], goal)
    info: dict[str, Any] = {'enabled': enabled, 'threshold_mm': c['threshold_mm'], 'rounds': 0,
                            'error_before_mm': round(err, 1), 'error_before_xyz_mm': _r(diff, 1)}
    if not enabled:
        info.update(error_after_mm=round(err, 1), status='off')
        return plan, result, info
    command_goal = list(goal)
    history = []
    status = 'ok'
    while err > c['threshold_mm']:
        if info['rounds'] >= c['max_rounds']:
            status = 'max_rounds'
            break
        if err > c['max_step_mm']:
            status = 'too_large'
            info['detail'] = f'오차 {err:.1f} mm > correct.max_step_mm {c["max_step_mm"]:.0f}: 보정하지 않음'
            break
        new_goal = [g - d for g, d in zip(command_goal, diff)]
        try:
            corrected = plan_corrected(plan.target, new_goal, pitch_deg, roll, limits, max_step, cfg, speed)
        except SkillError as exc:
            status = 'refused'
            info['refused'] = {'code': exc.code, 'reason': REASONS[exc.code], 'detail': exc.detail,
                               'command_goal_mm': _r(new_goal, 1)}
            break
        r = run_plan(link, corrected, cfg, settle)
        info['rounds'] += 1
        command_goal, plan, result = new_goal, corrected, r
        err, diff = tcp_error(r['final_q'], goal)
        history.append({'command_goal_mm': _r(new_goal, 1), 'target_q': _r(corrected.target),
                        'error_mm': round(err, 1), 'error_xyz_mm': _r(diff, 1),
                        'duration_s': round(corrected.duration, 3), 'sent': r['sent'], 'gate_out': r['gate_out']})
    info.update(status=status, error_after_mm=round(err, 1), error_after_xyz_mm=_r(diff, 1),
                command_goal_mm=_r(command_goal, 1), history=history)
    return plan, result, info


# ---------------------------------------------------------------- saved last command

def state_path(state_dir: str, set_name: str) -> str:
    return os.path.join(state_dir, f'skill_{set_name}.json')


def saved_overlap_ref(saved, start_from: str, gripper_from: str) -> float | None:
    """limit_creep's ref when this command starts from the last one. None when a hand moved the arm
    or the gripper since: what is measured then is where it is, not where commands pushed it."""
    if start_from != 'last_command' or gripper_from != 'last_command':
        return None
    ref = saved.get('overlap_ref_mm') if isinstance(saved, dict) else None
    ok = isinstance(ref, (int, float)) and not isinstance(ref, bool) and math.isfinite(ref)
    return float(ref) if ok else None


def read_saved(state_dir: str, set_name: str) -> dict | None:
    try:
        with open(state_path(state_dir, set_name), encoding='utf-8') as f:
            return json.load(f)
    except (OSError, ValueError):
        return None


def write_saved(state_dir: str, set_name: str, command, measured, goal_mm=None, overlap_ref=None) -> None:
    """goal_mm: the grip point goal of the command when a sag correction sent it elsewhere.
    overlap_ref: see limit_creep."""
    try:
        os.makedirs(state_dir, exist_ok=True)
        tmp = state_path(state_dir, set_name) + '.tmp'
        with open(tmp, 'w', encoding='utf-8') as f:
            json.dump({'command': list(command), 'measured': list(measured), 'time': time.time(),
                       'goal_mm': list(goal_mm) if goal_mm is not None else None,
                       'overlap_ref_mm': overlap_ref}, f)
        os.replace(tmp, state_path(state_dir, set_name))
    except OSError:
        pass


# ---------------------------------------------------------------- ROS

class RosLink(Link):  # pragma: no cover - needs ROS
    """Subscriptions and the policy publisher of one set, spun in a background thread."""

    def __init__(self, set_name: str, cameras=(), motion: bool = True) -> None:
        import threading

        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import CompressedImage, JointState
        from std_msgs.msg import String
        from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

        from policy_gate import GATE_STATE_TOPIC, _arm_joint_values, _order_values, command_topic, policy_topic

        self.set = set_name
        self.JointTrajectory, self.Point = JointTrajectory, JointTrajectoryPoint
        self._order = _order_values
        self.lock = threading.Lock()
        self._joint = None
        self._gate = None
        self._out = (0, None, None)
        self.frames: dict[str, tuple[float, str, bytes]] = {}
        rclpy.init(args=None)
        self.node = rclpy.create_node(self.name)
        self.policy_topic, self.command_topic = policy_topic(set_name), command_topic(set_name)
        self.pub = self.node.create_publisher(JointTrajectory, self.policy_topic, 10) if motion else None

        def on_joint(msg):
            values = _arm_joint_values(list(msg.name), list(msg.position))
            if values is not None:
                with self.lock:
                    self._joint = (time.monotonic(), [float(v) for v in values[1]])

        def on_gate(msg):
            with self.lock:
                self._gate = msg.data

        def on_out(msg):
            if len(msg.points) != 1:
                return
            try:
                values = self._order(self.set, list(msg.joint_names), list(msg.points[0].positions))
            except ValueError:
                return
            with self.lock:
                self._out = (self._out[0] + 1, time.monotonic(), [float(v) for v in values])

        def on_image(camera, msg):
            with self.lock:
                self.frames[camera] = (time.monotonic(), msg.format, bytes(msg.data))

        self.node.create_subscription(JointState, f'/{set_name}/joint_states', on_joint, 10)
        self.node.create_subscription(String, GATE_STATE_TOPIC, on_gate, 10)
        self.node.create_subscription(JointTrajectory, self.command_topic, on_out, 100)
        for camera in cameras:
            self.node.create_subscription(CompressedImage, f'/{camera}/image_raw/compressed',
                                          lambda m, c=camera: on_image(c, m), qos_profile_sensor_data)
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()

    def now(self):
        return time.monotonic()

    def sleep(self, seconds):
        time.sleep(seconds)

    def joint_state(self):
        with self.lock:
            return self._joint

    def gate_state(self):
        with self.lock:
            return self._gate

    def gate_outputs(self):
        with self.lock:
            return self._out

    def publishers(self):
        get = self.node.get_publishers_info_by_topic
        return ([i.node_name for i in get(self.policy_topic)], [i.node_name for i in get(self.command_topic)])

    def publish(self, q6):
        msg = self.JointTrajectory(joint_names=list(JOINTS))
        msg.points = [self.Point(positions=[float(v) for v in q6])]       # time_from_start 0: immediate, as the leader
        self.pub.publish(msg)

    def close(self):
        import rclpy
        try:
            self.executor.shutdown(timeout_sec=1.0)
            self.thread.join(timeout=2.0)
            self.node.destroy_node()
        finally:
            rclpy.try_shutdown()


def look(link, cameras, out_dir: str, wait_s: float, path_map: tuple[str, str] | None) -> dict[str, Any]:
    """Save the newest frame of every camera; SkillError('no_image') when one sent nothing in wait_s."""
    t0 = link.now()
    end = t0 + wait_s
    while link.now() < end:
        with link.lock:
            have = set(link.frames)
        if have >= set(cameras):
            break
        link.sleep(0.05)
    os.makedirs(out_dir, exist_ok=True)
    stamp = time.strftime('%Y%m%d-%H%M%S') + f'-{int(time.time() * 1000) % 1000:03d}'
    images, missing = {}, []
    for camera in cameras:
        with link.lock:
            frame = link.frames.get(camera)
        if frame is None:
            missing.append(camera)
            continue
        received, fmt, data = frame
        ext = '.png' if 'png' in (fmt or '').lower() else '.jpg'
        path = os.path.join(out_dir, f'{stamp}_{camera}{ext}')
        with open(path, 'wb') as f:
            f.write(data)
        entry = {'path': path, 'bytes': len(data), 'age_s': round(link.now() - received, 3)}
        if path_map and path.startswith(path_map[0]):
            entry['host_path'] = path_map[1] + path[len(path_map[0]):]
        images[camera] = entry
    if missing:
        raise SkillError('no_image', f'{", ".join(missing)}: {wait_s:.1f} s 동안 영상 없음 '
                                     '(./omx status 의 카메라 수를 보세요)', extra={'images': images})
    return {'images': images}


# ---------------------------------------------------------------- command line

def parse_args(argv):
    p = argparse.ArgumentParser(prog='arm_skill', description='OMX one arm low level skills (JSON out).')
    p.add_argument('cmd', choices=COMMANDS)
    p.add_argument('values', nargs='*', help='move_to X Y Z | move_by DX DY DZ | move_joints Q1..Q5 | grip F')
    p.add_argument('--set', help='set name in configs/sets.yaml (default: the only set)')
    p.add_argument('--pitch', type=float, default=90.0, help='move_to: degrees below horizontal, 90 = straight down')
    p.add_argument('--yaw', type=float, help='move_to straight down: finger opening axis, degrees')
    p.add_argument('--roll', type=float, help='move_to: joint 5 rad (default: kept)')
    p.add_argument('--speed', type=float, help='arm joint speed rad/s, at most move.joint_speed')
    p.add_argument('--dry-run', action='store_true', help='plan and check only, send nothing')
    p.add_argument('--no-correct', action='store_true', help='move_to, move_by: no sag correction (correct.enabled)')
    p.add_argument('--from', dest='start', type=float, nargs='+', metavar='Q',
                   help='with --dry-run: start pose joint1..joint5[, gripper] rad instead of the joint state')
    p.add_argument('--config', help='skill config (default configs/skill.yaml, or its example)')
    p.add_argument('--gate-config', help='policy gate config (default configs/dual_arm.yaml, or its example)')
    p.add_argument('--sets-file', default=SETS_FILE)
    p.add_argument('--state-dir', default=os.path.join(tempfile.gettempdir(), 'omx'),
                   help='where the last command of each set is kept')
    p.add_argument('--look-dir', default=os.path.join(tempfile.gettempdir(), 'omx_look'))
    p.add_argument('--path-map', help='IN=HOST: also report image paths with IN replaced by HOST')
    return p.parse_args(argv)


def build_plan(args, start, limits, max_step, cfg, from_goal=None) -> Plan:
    v = args.values
    need = {'move_to': 3, 'move_by': 3, 'move_joints': ARM_N, 'grip': 1}.get(args.cmd, 0)
    if len(v) != need:
        raise SkillError('invalid', f'{args.cmd} 는 값 {need}개를 받습니다: {v!r}')
    check_start(start, limits)
    if args.cmd == 'move_to':
        return plan_move_to(start, v, limits, max_step, cfg, args.pitch, args.roll, args.yaw, args.speed)
    if args.cmd == 'move_by':
        return plan_move_by(start, v, limits, max_step, cfg, args.speed, from_goal)
    if args.cmd == 'move_joints':
        return plan_move_joints(start, v, limits, max_step, cfg, args.speed)
    if args.cmd == 'home':
        return plan_move_joints(start, cfg['home'], limits, max_step, cfg, args.speed, cmd='home')
    value = gripper_value(args.cmd, cfg, v[0] if v else None)
    return plan_gripper(start, value, limits, max_step, cfg, cmd=args.cmd)


def height_report(q6, cfg) -> dict[str, Any]:
    """Heights a planner needs, all z in the base frame (the frame of move_to): the table (work surface),
    the box z range of grip point goals, and the lowest finger point of the pose (FINGER_LENGTH_MM)."""
    table_z = cfg['table']['z_mm']
    finger_low = float(pose_metrics([list(q6)])['finger_low_mm'][0])
    return {'table_z_mm': round(table_z, 1),
            'box_z_mm': [round(table_z + v, 1) for v in cfg['box']['z_mm']],
            'finger_low_mm': round(finger_low, 1),
            'finger_above_table_mm': round(finger_low - table_z, 1)}


def state_report(q6, cfg, gate_text, others, saved=None) -> dict[str, Any]:
    f = arm_ik.fk(q6[:ARM_N])
    g = cfg['gripper']
    poses = _saved_poses(saved)
    return {
        'q': _r(q6), 'q_deg': [round(math.degrees(v), 2) for v in q6],
        'tcp_mm': _r(f['tcp_mm'], 1), 'pitch_deg': round(f['pitch_deg'], 2),
        'gripper': round(q6[-1], 4),
        'gripper_fraction': round((q6[-1] - g['close']) / (g['open'] - g['close']), 3),
        'gripper_command': round(poses[0][-1], 4) if poses else None,   # last gripper command (kept by arm moves)
        'in_box': box_problem(f['tcp_mm'], cfg) is None,
        **height_report(q6, cfg),
        'gate': json.loads(gate_text) if gate_text and gate_text.startswith('{') else gate_text,
        'gate_problem': (gate_problem(gate_text) or (None, None))[1],
        'other_sources': others,
        **park_status(q6, cfg),
    }


PARK_NOTE = 'park는 고치는 중입니다. 팔로워를 손으로 받치고 ./omx stop 으로 끄세요'


def plan_park_args(args, start, limits, max_step, cfg) -> list[Plan]:
    if args.values:
        raise SkillError('invalid', f'park 는 값을 받지 않습니다: {args.values!r}')
    try:
        return plan_park(start, limits, max_step, cfg, args.speed)
    except SkillError as exc:
        if exc.code == 'joint4':
            exc.detail += '. ' + PARK_NOTE
        raise


def park_summary(start, steps: list[Plan], with_trajectory: bool = True) -> dict[str, Any]:
    out: dict[str, Any] = {'start_q': _r(start), 'park_q': _r(steps[-1].target) if steps else _r(start),
                           'steps': []}
    for p in steps:
        summary = p.summary()
        if not with_trajectory:
            del summary['trajectory']
        out['steps'].append({'step': p.cmd, **summary})
    out['duration_s'] = round(sum(p.duration for p in steps), 3)
    if not steps:
        out['already_parked'] = True
    return out


def run_park(args, link, start, limits, max_step, cfg, out, set_name, gate_file, overlap_ref=None) -> tuple[int, dict[str, Any]]:
    """park: its steps one after another through the gate, each checked before anything is sent."""
    steps = plan_park_args(args, start, limits, max_step, cfg)
    limit_creep(steps, cfg, overlap_ref)
    out.update(park_summary(start, steps, with_trajectory=bool(args.dry_run)))
    if args.dry_run:
        out['ok'] = True
        return EXIT_OK, out
    out['gate_file'] = os.path.basename(gate_file)
    final_q = None
    for i, p in enumerate(steps):
        try:
            result = run_plan(link, p, cfg)
        except SkillError as exc:
            last = exc.extra.get('gate_last_output')
            if last is not None and 'final_q' in exc.extra:
                write_saved(args.state_dir, set_name, last, exc.extra['final_q'],
                            overlap_ref=creep_ref(p, limit_creep(steps[:i], cfg, overlap_ref)))
            exc.extra['failed_step'] = p.cmd
            raise
        out['steps'][i].update({k: result[k] for k in ('arrived', 'sent', 'gate_out', 'final_q', 'final_tcp_mm',
                                                        'tcp_error_mm', 'error_rad', 'elapsed_s') if k in result})
        if result.get('gripper_blocked'):
            out['steps'][i]['gripper_blocked'] = True
        final_q = result['final_q']
        write_saved(args.state_dir, set_name, p.target, final_q, overlap_ref=limit_creep(steps[:i + 1], cfg, overlap_ref))
    if final_q is None:
        final_q = wait_inputs(link, cfg)
    out.update(final_q=_r(final_q), final_tcp_mm=_r(arm_ik.fk(final_q)['tcp_mm'], 1), **park_status(final_q, cfg))
    out['ok'] = True
    return EXIT_OK, out


def run(argv=None, link_factory=None) -> tuple[int, dict[str, Any]]:
    """link_factory(set_name, cameras, motion) -> Link: tests run the whole command on a fake arm."""
    out: dict[str, Any] = {'ok': False}
    link = None
    try:
        args = parse_args(argv)
        out.update(cmd=args.cmd, dry_run=bool(args.dry_run))
        set_name, cameras = set_cameras(args.set, args.sets_file)
        out['set'] = set_name
        cfg = load_config(set_name, args.config)
        limits, max_step, gate_file = load_gate_values(set_name, args.gate_config)
        if args.start is not None:
            if not args.dry_run:
                raise SkillError('invalid', '--from 은 --dry-run 과 함께만 씁니다')
            if len(args.start) not in (ARM_N, len(JOINTS)):
                raise SkillError('invalid', f'--from 은 관절 {ARM_N}개 또는 {len(JOINTS)}개입니다')
            start = list(args.start) + [0.0] * (len(JOINTS) - len(args.start))
            if args.cmd in ('state', 'look'):
                raise SkillError('invalid', f'{args.cmd} 는 --from 을 쓰지 않습니다')
            if args.cmd == 'park':
                steps = plan_park_args(args, start, limits, max_step, cfg)
                limit_creep(steps, cfg)
                out.update(ok=True, start_from='given', **park_summary(start, steps))
                return EXIT_OK, out
            plan = build_plan(args, start, limits, max_step, cfg)
            out.update(ok=True, start_from='given', **plan.summary())
            return EXIT_OK, out
        try:
            link = (link_factory or RosLink)(set_name, cameras if args.cmd == 'look' else (),
                                             motion=args.cmd in MOVE_COMMANDS and not args.dry_run)
        except ImportError as exc:
            raise SkillError('ros', f'{exc}. 로봇 컨테이너에서 ./omx skill 로 실행하세요(--dry-run 은 --from 과 함께 어디서나)')
        if args.cmd == 'look':
            path_map = tuple(args.path_map.split('=', 1)) if args.path_map and '=' in args.path_map else None
            out.update(look(link, cameras, args.look_dir, cfg['look']['wait_s'], path_map))
            out['ok'] = True
            return EXIT_OK, out
        if args.cmd == 'state':
            measured = wait_inputs(link, cfg)
            out.update(state_report(measured, cfg, link.gate_state(), other_sources(*link.publishers(), link.name),
                                    read_saved(args.state_dir, set_name)))
            out['ok'] = True
            return EXIT_OK, out
        if args.dry_run:
            measured = wait_inputs(link, cfg)
            problem = gate_problem(link.gate_state())
            out['gate_problem'] = problem[1] if problem else None
            out['other_sources'] = other_sources(*link.publishers(), link.name)
        else:
            measured = preflight(link, cfg)
        saved = read_saved(args.state_dir, set_name)
        start, start_from = choose_start(measured, saved, cfg['arrive']['tolerance_rad'] / 2,
                                         cfg['arrive']['tolerance_rad'])
        start, gripper_from = keep_gripper(start, measured, saved, cfg['arrive']['gripper_tolerance_rad'])
        saved_goal = saved.get('goal_mm') if start_from == 'last_command' and isinstance(saved, dict) else None
        out.update(start_from=start_from, gripper_from=gripper_from, measured_q=_r(measured))
        overlap_ref = saved_overlap_ref(saved, start_from, gripper_from)
        if args.cmd == 'park':
            return run_park(args, link, start, limits, max_step, cfg, out, set_name, gate_file, overlap_ref)
        plan = build_plan(args, start, limits, max_step, cfg, from_goal=saved_goal if args.cmd == 'move_by' else None)
        next_ref = limit_creep([plan], cfg, overlap_ref)
        out.update(plan.summary())
        if args.dry_run:
            out['ok'] = True
            return EXIT_OK, out
        del out['trajectory']
        out['gate_file'] = os.path.basename(gate_file)
        goal = None
        try:
            if args.cmd in ('move_to', 'move_by'):
                goal = plan.info['goal_mm']
                last_plan, result, corr = run_corrected(
                    link, plan, goal, plan.info['pitch_deg'], float(plan.target[ARM_N - 1]), limits, max_step, cfg,
                    args.speed, enabled=False if args.no_correct else None)
                out.update(result)
                out['correction'] = corr
                if last_plan is not plan:
                    out['sent_target_q'] = _r(last_plan.target)
                plan = last_plan
            else:
                out.update(run_plan(link, plan, cfg))
                if args.cmd in ('open', 'close', 'grip') and saved_goal is not None:
                    goal = saved_goal          # the arm did not move: its goal stays
        except SkillError as exc:
            last = exc.extra.get('gate_last_output')
            if last is not None and 'final_q' in exc.extra:
                write_saved(args.state_dir, set_name, last, exc.extra['final_q'],
                            overlap_ref=creep_ref(plan, overlap_ref))
            raise
        write_saved(args.state_dir, set_name, plan.target, out['final_q'], goal, next_ref)
        h = height_report(out['final_q'], cfg)
        out.update(table_z_mm=h['table_z_mm'], final_finger_low_mm=h['finger_low_mm'],
                   final_finger_above_table_mm=h['finger_above_table_mm'])
        out['ok'] = True
        return EXIT_OK, out
    except SkillError as exc:
        out.update(exc.extra)
        out['error'] = {'code': exc.code, 'reason': REASONS[exc.code], 'detail': exc.detail}
        return exc.exit_code, out
    except SystemExit as exc:          # argparse
        if exc.code == 0:              # --help
            raise
        out['error'] = {'code': 'invalid', 'reason': REASONS['invalid'], 'detail': f'인자 오류 (exit {exc.code})'}
        return EXIT_USAGE, out
    finally:
        if link is not None:
            try:
                link.close()
            except Exception as exc:  # noqa: BLE001 - the result stands; Zenoh may time out closing
                print(f'arm_skill: ROS close: {exc}', file=sys.stderr)


def main(argv=None) -> int:
    # Only the JSON line goes to standard output: ROS and Zenoh (which logs to standard
    # output) write to standard error while the command runs.
    sys.stdout.flush()
    json_out = os.fdopen(os.dup(1), 'w', encoding='utf-8')
    os.dup2(2, 1)
    try:
        code, out = run(argv)
    finally:
        sys.stdout.flush()
    out['exit'] = code
    json_out.write(json.dumps(out, ensure_ascii=False) + '\n')
    json_out.flush()
    return code


if __name__ == '__main__':
    sys.exit(main())
