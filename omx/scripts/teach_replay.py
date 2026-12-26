#!/usr/bin/env python3
"""Taught poses of one OMX-F follower: save them with the leader, send them again without it (docs/plan R4a).

    teach [NAME]            with the leader on (./omx start <set> --no-ui). Reads only: no publisher is made.
    replay [--dry-run] ...  without the leader (./omx start <set> --no-leader --no-ui), through the policy gate.

Every pose holds two joint vectors, joint1..joint5, gripper_joint_1:
  measured   /<set>/joint_states, what the follower reached,
  command    /<set>/leader/joint_trajectory, what it was sent then (the leader's command broadcaster; in
             a run with one set the follower's arm_controller listens to exactly this topic).
Replay sends the commands: the same command under the same load ends in the same place, sag included, so
no hand position is computed for a goal. Arrival is judged against the measured values. The computed
heights (forward kinematics) are used only to compare poses of one path with each other.

The leader's gripper command goes past the gate limits at both ends (no leader_gripper_map measured yet):
replay clips it to the gate limits. Arm joints are never clipped, a pose outside the limits is refused.

Files, one per set, in --dir (the omx-data folder shared with this PC, outside git: the values belong to
this arm, this board zero and where the cube and the cup stand): <set>.json, and every replaced pose is
appended to <set>.history.jsonl first.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import select
import sys
import tempfile
import time

import numpy as np

HERE = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, HERE)

import arm_ik  # noqa: E402
import arm_skill as sk  # noqa: E402

POSES = ('above_cube', 'at_cube', 'grasp', 'lift', 'above_cup', 'release')
HELD = ('grasp', 'lift', 'above_cup')          # the gripper is closed on the cube
GUIDE = {
    'above_cube': '큐브 바로 위, 집게 벌림',
    'at_cube': '큐브 양옆에 집게를 내림, 벌린 채. 바닥에 닿지 않게',
    'grasp': '그 자리에서 집게를 닫아 큐브를 쥔 채',
    'lift': '쥔 채 위로. 컵보다 높게 들면 컵에 걸리지 않는다',
    'above_cup': '쥔 채 컵 바로 위. 컵 테두리에 닿지 않게',
    'release': '컵 위 그 자리에서 집게를 벌려 큐브를 놓은 채',
}
WINDOW_S = 0.3          # the follower must be still this long to be saved
MOVED_RAD = 0.02
COMMAND_MAX_AGE_S = 0.5
GAP_SHOW_RAD = 0.05     # a command this far from the measured value is pointed out
JOINT4_NEAR_RAD = 0.1   # warn this far below move.joint4_max_rad while teaching
MAX_SWING_MM = 6.0      # the fingers may sink this much between open and closed (model), the arm standing still
ROUND_MM = 1e-3         # rounding of one path computed twice, not an allowance
START_FROM_COMMAND_RAD = 0.08   # as resume.arm_rad of the gate: the last command is kept as the start up to this sag
FOLDED = [0.0, *(math.radians(v) for v in (-100.0, 90.0, 90.0)), 0.0, -0.10]   # omx/README.md start pose, for --dry-run


# ---------------------------------------------------------------- the file

def pose_file(folder: str, set_name: str) -> str:
    return os.path.join(folder, f'{set_name}.json')


def load_poses(folder: str, set_name: str) -> dict:
    """{name: {'command': 6, 'measured': 6, 'time': str}}; {} without a file. SkillError when it is broken."""
    path = pose_file(folder, set_name)
    try:
        with open(path, encoding='utf-8') as f:
            data = json.load(f)
    except FileNotFoundError:
        return {}
    except (OSError, ValueError) as exc:
        raise sk.SkillError('config', f'{path}: {exc}') from None
    ok = isinstance(data, dict) and data.get('set') == set_name and data.get('joints') == list(sk.JOINTS) \
        and isinstance(data.get('poses'), dict) \
        and all(isinstance(p, dict) and sk._saved_poses(p) is not None for p in data['poses'].values())
    if not ok:
        raise sk.SkillError('config', f'{path}: 세트 {set_name} 의 자세 파일이 아니거나 값이 깨졌습니다')
    return data['poses']


def save_pose(folder: str, set_name: str, name: str, entry: dict) -> bool:
    """Write one pose; the one it replaces goes to the history file first. True when there was one."""
    os.makedirs(folder, exist_ok=True)
    poses = load_poses(folder, set_name)
    old = poses.get(name)
    if old is not None:
        with open(os.path.join(folder, f'{set_name}.history.jsonl'), 'a', encoding='utf-8') as f:
            f.write(json.dumps({'name': name, **old}, ensure_ascii=False) + '\n')
    poses[name] = entry
    path = pose_file(folder, set_name)
    with open(path + '.tmp', 'w', encoding='utf-8') as f:
        json.dump({'set': set_name, 'joints': list(sk.JOINTS), 'poses': poses}, f, ensure_ascii=False, indent=1)
    os.replace(path + '.tmp', path)
    return old is not None


# ---------------------------------------------------------------- teach

def capture(link, cfg) -> dict:
    """{'command', 'measured'}: medians over WINDOW_S. SkillError when an input is missing or the arm moves."""
    end = link.now() + cfg['gate']['wait_s']
    while True:
        js, (_, t_cmd, cmd) = link.joint_state(), link.gate_outputs()
        now = link.now()
        have_q = js is not None and now - js[0] <= cfg['gate']['state_max_age_s']
        have_c = cmd is not None and now - t_cmd <= COMMAND_MAX_AGE_S
        if have_q and have_c:
            break
        if now >= end:
            if not have_q:
                raise sk.SkillError('no_state', '팔로워가 켜져 있는지(./omx status) 보세요')
            raise sk.SkillError('no_state', '리더 명령이 오지 않습니다. 리더와 함께 켜세요: ./omx start <세트> --no-ui')
        link.sleep(0.05)
    if sk.GATE_NODE in link.publishers()[1]:
        raise sk.SkillError('other_source', '리더 없이 켠 상태(관문이 명령을 보냄)입니다. ./omx start <세트> --no-ui 로 켜세요')
    measured, command = [], []
    t0 = link.now()
    while link.now() - t0 < WINDOW_S or len(measured) < 5:
        js, (_, t_cmd, cmd) = link.joint_state(), link.gate_outputs()
        if link.now() - js[0] > cfg['gate']['state_max_age_s'] or link.now() - t_cmd > COMMAND_MAX_AGE_S:
            raise sk.SkillError('no_state', '저장하는 동안 관절 상태나 리더 명령이 끊겼습니다')
        measured.append(js[1])
        command.append(cmd)
        link.sleep(0.02)
    measured, command = np.array(measured), np.array(command)
    spread = np.ptp(measured, axis=0)
    lead = np.ptp(command, axis=0)
    # The gripper command may wander while the fingers are stopped on the cube: only its measured value counts.
    moving = [j for i, j in enumerate(sk.JOINTS)
              if spread[i] > MOVED_RAD or (i < sk.ARM_N and lead[i] > MOVED_RAD)]
    if moving:
        raise sk.SkillError('moving', ', '.join(moving))
    return {'command': [round(float(v), 5) for v in np.median(command, axis=0)],
            'measured': [round(float(v), 5) for v in np.median(measured, axis=0)]}


def pose_problems(command, limits, cfg) -> list[str]:
    """Why replay would refuse this pose, without the path to it."""
    out = [f'{j} 명령 {v:.3f} rad 이 관문 한계 {limits[j][0]:g}~{limits[j][1]:g} 밖'
           for j, v in zip(sk.JOINTS[:sk.ARM_N], command) if not limits[j][0] <= v <= limits[j][1]]
    top = cfg['move']['joint4_max_rad']
    if command[3] > top:
        out.append(f'joint4 명령 {command[3]:.3f} rad 이 {top:g} 초과: 손끝을 더 앞·위로 들어 주세요')
    v = sk.violations([replay_command(command, limits)], limits, cfg)[0]
    out += [f'{sk._VIOLATION_NAMES[i]} (모델, {v[i]:.1f} mm)' for i in (1, 2, 3) if v[i] > sk._TOL]
    return out


def pose_notes(name, entry, poses, limits, cfg) -> list[str]:
    """Things worth telling at the save that do not stop a replay."""
    c, m = entry['command'], entry['measured']
    out = [f'{j}: 명령 {a:+.3f}, 측정 {b:+.3f} (차이 {b - a:+.3f})'
           for j, a, b in zip(sk.JOINTS[:sk.ARM_N], c, m) if abs(b - a) > GAP_SHOW_RAD]
    low, high = limits[sk.JOINTS[-1]]
    if not low <= c[-1] <= high:
        out.append(f'그리퍼 명령 {c[-1]:+.3f} 은 재생할 때 관문 한계 {min(max(c[-1], low), high):+.2f} 로 잘라 보냅니다(정상)')
    held = m[-1] - min(max(c[-1], low), high) > cfg['arrive']['gripper_tolerance_rad']
    if name in HELD:
        out.append('큐브를 쥔 것으로 보임' if held else '집게가 명령만큼 닫혀 있음: 큐브를 쥐었는지 보세요')
        before = poses.get('at_cube') or poses.get('above_cube')
        if before and c[-1] > before['command'][-1] - 0.1:
            out.append('집게 명령이 벌린 자세와 같습니다. 리더 집게를 꼭 쥔 채 저장하세요')
    return out


class Terminal:
    """Lines to the person, and Enter with something to do while waiting."""

    def __init__(self, out):
        self.out = out

    def say(self, text=''):
        self.out.write(text + '\n')
        self.out.flush()

    def wait_line(self, tick) -> str | None:      # None: end of input
        while True:
            ready, _, _ = select.select([sys.stdin], [], [], 0.2)
            if ready:
                line = sys.stdin.readline()
                return line.strip() if line else None
            tick()


class Joint4Watch:
    """Says once when joint 4 comes near or past its limit. Nothing here can stop the leader."""

    def __init__(self, link, cfg, say):
        self.link, self.top, self.say, self.level = link, cfg['move']['joint4_max_rad'], say, 0

    def __call__(self):
        js, cmd = self.link.joint_state(), self.link.gate_outputs()[2]
        values = [q[3] for q in (js[1] if js else None, cmd) if q is not None]
        if not values:
            return
        level = 2 if max(values) > self.top else 1 if max(values) > self.top - JOINT4_NEAR_RAD else 0
        if level > self.level:
            self.say(('\a!! joint4 가 상한을 넘었습니다' if level == 2 else '\a! joint4 가 상한에 가깝습니다')
                     + f' ({max(values):.2f} / {self.top:g} rad). 손끝을 앞·위로 들어 되돌리세요.')
        self.level = level


def teach_one(link, name, limits, cfg, folder, set_name, say) -> bool:
    """Save one pose. False when it has to be done again (moving, or replay would refuse it)."""
    try:
        entry = capture(link, cfg)
    except sk.SkillError as exc:
        if exc.code != 'moving':
            raise
        say(f'  움직이고 있어 저장하지 않았습니다({exc.detail}). 잠깐 멈춘 채 다시 하세요.')
        return False
    entry['time'] = time.strftime('%Y-%m-%d %H:%M:%S')
    notes = pose_notes(name, entry, load_poses(folder, set_name), limits, cfg)
    replaced = save_pose(folder, set_name, name, entry)
    say(f'  저장: {name}' + (' (이전 값은 백업)' if replaced else ''))
    for note in notes:
        say(f'  - {note}')
    problems = pose_problems(entry['command'], limits, cfg)
    for problem in problems:
        say(f'  !! 이대로는 재생이 거부됩니다: {problem}')
    return not problems


def teach_all(link, term, limits, cfg, folder, set_name) -> bool:
    """Every pose in order, one per Enter. False when input ended before the last one."""
    watch = Joint4Watch(link, cfg, term.say)
    term.say('자세를 순서대로 저장합니다. 리더를 멈춘 채 Enter. (s Enter = 건너뜀, b Enter = 앞 자세 다시, q Enter = 그만)')
    i = 0
    while i < len(POSES):
        name = POSES[i]
        term.say(f'\n[{i + 1}/{len(POSES)}] {name}: {GUIDE[name]}. 준비되면 Enter')
        line = term.wait_line(watch)
        if line is None or line == 'q':
            return False
        if line == 'b':
            i = max(0, i - 1)
        elif line == 's' or (line == '' and teach_one(link, name, limits, cfg, folder, set_name, term.say)):
            i += 1
    return True


# ---------------------------------------------------------------- replay: planning

def replay_command(command, limits) -> list[float]:
    """The command sent: the arm as taught, the gripper clipped to the gate limits."""
    low, high = limits[sk.JOINTS[-1]]
    return [float(v) for v in command[:sk.ARM_N]] + [min(max(float(command[-1]), low), high)]


def cup_low(qs, centre_mm, radius_mm) -> np.ndarray:
    """Lowest z (N,) mm of the moving links and fingers within radius_mm of centre_mm; inf where none is."""
    qs = np.atleast_2d(np.asarray(qs, float))
    keep = [i for i, n in enumerate(arm_ik._ARM.names) if n not in ('base', 'shoulder')]
    a, b = arm_ik._ARM.segments(qs)
    t = np.linspace(0.0, 1.0, 9)[None, None, :, None]
    pts = (a[:, keep, None] * (1.0 - t) + b[:, keep, None] * t) * 1000.0          # (N, S, 9, 3)
    radii = arm_ik._ARM.radii[keep][None, :, None] * 1000.0
    dist = np.hypot(pts[..., 0] - centre_mm[0], pts[..., 1] - centre_mm[1])
    return np.where(dist - radii <= radius_mm, pts[..., 2] - radii, np.inf).min(axis=(1, 2))


def closing_low(at_cube, grasp, cfg) -> float:
    """Lowest finger height (mm, model) while the gripper closes with the arm standing at at_cube.

    Each finger tip runs on an arc, so with a tilted hand one of them is lowest half way (1 to 3 mm). Both
    arguments are commands as sent. The person closed it there when teaching, so the grasp leg may be as low as
    this even where that is more than path_dip_mm below both ends (replay and cube pick)."""
    beside = list(at_cube[:sk.ARM_N])
    low = sk.pose_metrics(sk.path_samples([*beside, at_cube[-1]], [*beside, grasp[-1]],
                                          cfg['move']['path_step_rad']))['finger_low_mm']
    swing = max(0.0, float(min(low[0], low[-1]) - low.min()))
    if swing > MAX_SWING_MM:
        raise sk.SkillError('path', f'집게를 닫는 동안 손가락이 {swing:.1f} mm 내려갑니다. 손을 더 세워 다시 가르치세요')
    return float(low.min())


def empty_below(held_measured, sent) -> float:
    """A gripper that should hold the cube and reads less than this holds nothing: the middle between the value
    measured with the cube when taught and the command (2026-12-26 on the arm: 0.044 with, about -0.106 without)."""
    return (held_measured + sent) / 2.0


def check_leg(start, target, cup, cfg, closing_mm=None) -> None:
    """SkillError('path') when a pose on the way is lower than both ends, or low over the cup.

    The floor is the lower end less path_dip_mm. closing_mm: closing_low on the grasp leg, where the floor is
    this if it is lower still. None on every other leg.
    cup: (centre xy mm, lowest z allowed over it) or None. The heights are the model's: the real fingers
    are 11 to 17 mm lower (R3b), which is the same for the poses compared here to within some mm."""
    samples = sk.path_samples(start, target, cfg['move']['path_step_rad'])
    low = sk.pose_metrics(samples)['finger_low_mm']
    ends, dip = min(low[0], low[-1]), cfg['replay']['path_dip_mm']
    if closing_mm is not None:
        if low.min() < min(ends - dip, closing_mm - ROUND_MM):
            raise sk.SkillError('path', f'집게를 닫으며 가는 중간에 손가락이 두 끝 자세보다 {ends - low.min():.1f} mm(허용 {dip:.1f} mm), '
                                        f'at_cube 자리에서 그대로 닫을 때보다 {closing_mm - low.min():.1f} mm 낮아집니다. '
                                        'at_cube 에서 팔을 움직이지 말고 닫아 다시 가르치세요')
    elif low.min() < ends - dip:
        raise sk.SkillError('path', f'이동 중간에 손가락이 두 끝 자세보다 {ends - low.min():.1f} mm 낮아집니다'
                                    f'(허용 {dip:.1f} mm)')
    if cup is not None:
        over = cup_low(samples, cup[0], cfg['replay']['cup_radius_mm'])
        if over.min() < cup[1]:
            raise sk.SkillError('path', f'컵 자리 위를 above_cup 자세보다 {cup[1] + cfg["replay"]["cup_drop_mm"] - over.min():.0f} mm '
                                        '낮게 지나 컵을 칠 수 있습니다')


def expectation(pose, gripper, empty, cfg):
    """Arrival check of a leg: the arm at the measured values, the gripper at the value gripper.

    empty: empty_below() where the fingers were stopped by the cube, else None. They may stop up to
    held_tolerance_rad wider now; below empty nothing is between them (gripper_empty, reported, not a failure:
    the first run is without a cube). gripper None: the gripper is not judged."""
    tol, gtol, htol = cfg['arrive']['tolerance_rad'], cfg['arrive']['gripper_tolerance_rad'], cfg['replay']['held_tolerance_rad']

    def check(measured, still):
        err = [m - t for m, t in zip(measured[:sk.ARM_N], pose['measured'])]
        ok = all(abs(e) <= tol for e in err)
        g_err = 0.0 if gripper is None else measured[-1] - gripper
        detail = {'error_rad': sk._r(err + [g_err])}
        if gripper is not None and empty is not None:
            ok = ok and still and g_err <= htol
            detail['gripper_empty'] = bool(measured[-1] < empty)
            if g_err < 0.0:
                detail['error_rad'][-1] = 0.0 if not detail['gripper_empty'] else round(g_err, 4)
        elif gripper is not None:
            ok = ok and abs(g_err) <= gtol
        return ok, detail
    return check


def plan_replay(poses, start, limits, max_step, cfg, speed=None, first=None, last=None):
    """Every leg from start through the poses first..last (default all, then back over the cube), all checked
    before anything is sent. start None: begin at the first pose (dry run without the arm)."""
    first_i = POSES.index(first) if first else 0
    last_i = POSES.index(last) if last else len(POSES) - 1
    if first_i > last_i:
        raise sk.SkillError('invalid', f'--from {first} 이 --to {last} 보다 뒤입니다. 순서: {", ".join(POSES)}')
    go_back = last is None
    names = list(POSES[first_i:last_i + 1])
    need = names + [n for n in ('above_cube', 'lift', 'above_cup') if go_back and n not in names]
    missing = [n for n in POSES if n in need and n not in poses]
    if missing:
        raise sk.SkillError('not_taught', f'{", ".join(missing)}. ./omx teach 로 먼저 저장하세요')
    speed = cfg['replay']['speed'] if speed is None else speed
    low_g, high_g = limits[sk.JOINTS[-1]]
    commands = {n: replay_command(poses[n]['command'], limits) for n in need}
    cup = None
    if 'above_cup' in poses:
        q = replay_command(poses['above_cup']['command'], limits)
        centre = arm_ik.fk(q[:sk.ARM_N])['tcp_mm'][:2]
        cup = (centre, float(cup_low([q], centre, cfg['replay']['cup_radius_mm'])[0]) - cfg['replay']['cup_drop_mm'])

    def gripper_of(name):
        """(sent, measured to expect, empty_below or None). A clipped command cannot reach a measured value past the limits."""
        sent, measured = commands[name][-1], poses[name]['measured'][-1]
        held = name in HELD and measured - sent > cfg['arrive']['gripper_tolerance_rad']
        return sent, min(max(measured, low_g), high_g), empty_below(measured, sent) if held else None

    legs = []

    def leg(label, name, gripper, over_cup=False, closing_mm=None):
        nonlocal at
        sent, measured, empty = gripper if gripper is not None else (sk.kept_gripper(at, limits, cfg), None, None)
        target = commands[name][:sk.ARM_N] + [sent]
        try:
            p = sk.make_plan(label, at, target, limits, max_step, cfg, speed, box_check=False)
            check_leg(at, target, None if over_cup else cup, cfg, closing_mm)
        except sk.SkillError as exc:
            raise sk.SkillError(exc.code, f'{label}: {exc.detail}') from None
        p.gripper_moves = True
        p.expect = expectation(poses[name], measured, empty, cfg)
        at = p.target
        return p

    if start is None:
        at = commands[names[0]]
    else:
        at = [float(v) for v in start]
        if first_i == 0:
            # The arm first, with the gripper as it is (folded, the fingers would open against the body), then open.
            legs.append(leg('above_cube(팔)', 'above_cube', None))
        else:
            off = max(abs(a - b) for a, b in zip(at[:sk.ARM_N], commands[names[0]]))
            if off > 0.1:
                raise sk.SkillError('path', f'팔이 {names[0]} 자세에 있지 않습니다(가장 큰 차이 {off:.2f} rad). '
                                            '--from 은 above_cube 이거나 지금 멈춰 있는 자세여야 합니다')
        legs.append(leg(names[0], names[0], gripper_of(names[0]), names[0] in ('above_cup', 'release')))
    for name in names[1:]:
        try:
            closing = closing_low(commands['at_cube'], commands['grasp'], cfg) if name == 'grasp' else None
        except sk.SkillError as exc:
            raise sk.SkillError(exc.code, f'{name}: {exc.detail}') from None
        legs.append(leg(name, name, gripper_of(name), name == 'release', closing))
    if go_back:
        opened = gripper_of('release')
        legs.append(leg('above_cup(돌아오기)', 'above_cup', opened, True))
        before = at
        try:
            legs.append(leg('above_cube(돌아오기)', 'above_cube', gripper_of('above_cube')))
        except sk.SkillError as exc:
            if exc.code != 'path':
                raise
            at = before                 # straight back is too low over the cup: the way it came
            legs.append(leg('lift(돌아오기)', 'lift', opened))
            legs.append(leg('above_cube(돌아오기)', 'above_cube', gripper_of('above_cube')))
    return legs


# ---------------------------------------------------------------- replay: running

def run_legs(link, legs, cfg, state_dir, set_name, say, overlap_ref=None) -> list[dict]:
    """Send the legs one after another. The first failure raises: nothing more is sent, the arm holds there."""
    done = []
    for i, p in enumerate(legs):
        say(f'[{i + 1}/{len(legs)}] {p.cmd} ({p.duration:.1f} s)')
        try:
            r = sk.run_plan(link, p, cfg, settle_s=cfg['correct']['settle_s'])
        except sk.SkillError as exc:
            last = exc.extra.get('gate_last_output')
            if last is not None and 'final_q' in exc.extra:
                sk.write_saved(state_dir, set_name, last, exc.extra['final_q'],
                               overlap_ref=sk.creep_ref(p, sk.limit_creep(legs[:i], cfg, overlap_ref)))
            exc.extra.update(failed_step=p.cmd, done=done)
            raise
        sk.write_saved(state_dir, set_name, p.target, r['final_q'],
                       overlap_ref=sk.limit_creep(legs[:i + 1], cfg, overlap_ref))
        worst = max(range(sk.ARM_N), key=lambda k: abs(r['error_rad'][k]))
        say(f'      도착. 가르친 자세와 가장 큰 차이 {sk.JOINTS[worst]} {r["error_rad"][worst]:+.3f} rad'
            + ('. 집게가 비어 있는 것 같습니다' if r.get('gripper_empty') else ''))
        done.append({'step': p.cmd, 'sent_q': sk._r(p.target),
                     **{k: r[k] for k in ('error_rad', 'final_q', 'gripper_empty', 'elapsed_s') if k in r}})
    return done


def leg_summary(p) -> dict:
    return {'step': p.cmd, 'target_q': sk._r(p.target), 'duration_s': round(p.duration, 2), **p.path}


def replay(args, link, poses, limits, max_step, cfg, set_name, say, out) -> None:
    def plan(start):
        return plan_replay(poses, start, limits, max_step, cfg, args.speed, args.first, args.last)

    start = overlap_ref = None
    if link is not None:
        if args.dry_run:
            measured = sk.wait_inputs(link, cfg)
            ready = sk.gate_problem(link.gate_state()) is None
        else:
            measured, ready = sk.preflight(link, cfg), True
        if ready:
            saved = sk.read_saved(args.state_dir, set_name)
            start, arm_from = sk.choose_start(measured, saved, cfg['arrive']['tolerance_rad'] / 2, START_FROM_COMMAND_RAD)
            start, gripper_from = sk.keep_gripper(start, measured, saved, cfg['arrive']['gripper_tolerance_rad'])
            overlap_ref = sk.saved_overlap_ref(saved, arm_from, gripper_from)
    legs = plan(start)
    sk.limit_creep(legs, cfg, overlap_ref)
    out['legs'] = [leg_summary(p) for p in legs]
    if args.dry_run:
        for p in legs:
            say(f'  통과: {p.cmd:<18} {p.duration:5.1f} s, 손가락 최저 {p.path["min_finger_mm"]:.0f} mm(모델)')
        if start is None:
            say('  팔이 재생할 수 있는 상태가 아니라 첫 자세부터의 경로만 검사했습니다.')
            if args.first in (None, POSES[0]):
                try:
                    plan(FOLDED)
                    say('  접은 자리(README 「접은 자리에서 시작하기」)에서 나오는 길: 통과')
                except sk.SkillError as exc:
                    say(f'  주의. 접은 자리에서 나오는 길이 거부될 수 있습니다: {exc}')
                    out['folded_start'] = str(exc)
        say('검사 통과. 아무것도 보내지 않았습니다.')
        return
    out['done'] = run_legs(link, legs, cfg, args.state_dir, set_name, say, overlap_ref)
    say('끝. 팔은 그 자리에 힘을 준 채 멈춰 있습니다.')


# ---------------------------------------------------------------- command line

def parse_args(argv):
    p = argparse.ArgumentParser(prog='teach_replay')
    sub = p.add_subparsers(dest='cmd', required=True)
    tmp = os.path.join(tempfile.gettempdir(), 'omx')
    for name in ('teach', 'replay'):
        s = sub.add_parser(name, prog=f'./omx {name}')
        s.add_argument('--set', help='configs/sets.yaml 의 세트 이름(기본: 하나뿐인 세트)')
        s.add_argument('--config')
        s.add_argument('--gate-config')
        s.add_argument('--sets-file', default=sk.SETS_FILE)
        s.add_argument('--dir', default=os.path.join(tmp, 'taught'), help='자세 파일을 두는 폴더')
        s.add_argument('--state-dir', default=tmp)
        if name == 'teach':
            s.add_argument('name', nargs='?', choices=POSES, help='생략하면 모든 자세를 순서대로')
        else:
            s.add_argument('--dry-run', action='store_true', help='검사만 하고 보내지 않는다')
            s.add_argument('--offline', action='store_true', help='--dry-run 을 ROS 없이')
            s.add_argument('--speed', type=float, help='팔 관절 속도 rad/s (기본 replay.speed)')
            s.add_argument('--from', dest='first', choices=POSES)
            s.add_argument('--to', dest='last', choices=POSES, help='여기서 멈추고 돌아오지 않는다')
    return p.parse_args(argv)


def make_link(set_name, motion):  # pragma: no cover - needs ROS
    class Link(sk.RosLink):
        name = 'teach_replay'
    try:
        return Link(set_name, (), motion=motion)
    except ImportError as exc:
        raise sk.SkillError('ros', f'{exc}. ./omx 로 실행하세요') from None


def run(argv, term, link_factory=make_link) -> tuple[int, dict]:
    args = parse_args(argv)
    out: dict = {'cmd': args.cmd, 'ok': False, 'time': time.strftime('%Y-%m-%d %H:%M:%S')}
    link = None
    moving = args.cmd == 'replay' and not args.dry_run
    try:
        if args.cmd == 'replay' and args.offline and not args.dry_run:
            raise sk.SkillError('invalid', '--offline 은 --dry-run 과 함께만 씁니다')
        set_name, _ = sk.set_cameras(args.set, args.sets_file)
        cfg = sk.load_config(set_name, args.config)
        limits, max_step, _ = sk.load_gate_values(set_name, args.gate_config)
        poses = load_poses(args.dir, set_name)
        out['set'] = set_name
        if not (args.cmd == 'replay' and args.offline):
            link = link_factory(set_name, moving)
        if args.cmd == 'replay':
            replay(args, link, poses, limits, max_step, cfg, set_name, term.say, out)
            out['ok'] = True
        elif args.name:
            out['ok'] = teach_one(link, args.name, limits, cfg, args.dir, set_name, term.say)
        else:
            out['ok'] = teach_all(link, term, limits, cfg, args.dir, set_name)
            have = load_poses(args.dir, set_name)
            left = [n for n in POSES if n not in have]
            term.say('\n' + (f'아직 없는 자세: {", ".join(left)}' if left else '모든 자세가 있습니다. 다음: ./omx replay --dry-run'))
        return (sk.EXIT_OK if out['ok'] else sk.EXIT_REFUSED), out
    except sk.SkillError as exc:
        out.update(exc.extra)
        out['error'] = {'code': exc.code, 'detail': exc.detail}
        term.say(f'멈춤: {exc}')
        if 'failed_step' in exc.extra:
            term.say(f'  {exc.extra["failed_step"]} 에서 멈췄고 더 보내지 않습니다. 팔은 그 자리에 힘을 준 채 있습니다. '
                     '손으로 받치고 ./omx stop')
        elif moving:
            term.say('  팔을 움직이지 않았습니다.')
        return exc.exit_code, out
    except KeyboardInterrupt:
        out['error'] = {'code': 'interrupted'}
        term.say('\n그만둡니다.' + (' 더 보내지 않습니다. 팔은 그 자리에 힘을 준 채 있습니다.' if moving else ''))
        return 130, out
    finally:
        if link is not None:
            try:
                link.close()
            except Exception as exc:  # noqa: BLE001 - the result stands; Zenoh may time out closing
                print(f'teach_replay: ROS close: {exc}', file=sys.stderr)


def main(argv=None) -> int:
    argv = sys.argv[1:] if argv is None else argv
    args = parse_args(argv)
    # As arm_skill: ROS and Zenoh log to standard output, which goes to standard error here.
    sys.stdout.flush()
    term = Terminal(os.fdopen(os.dup(1), 'w', encoding='utf-8'))
    os.dup2(2, 1)
    code, out = run(argv, term)
    out['exit'] = code
    if args.cmd == 'replay' and not args.dry_run:
        try:
            os.makedirs(args.dir, exist_ok=True)
            with open(os.path.join(args.dir, f'{out.get("set", "unknown")}.replay.jsonl'), 'a', encoding='utf-8') as f:
                f.write(json.dumps(out, ensure_ascii=False) + '\n')
        except OSError as exc:
            term.say(f'기록을 쓰지 못했습니다: {exc}')
    return code


if __name__ == '__main__':
    sys.exit(main())
