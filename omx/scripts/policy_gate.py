#!/usr/bin/env python3
"""Policy gate between the omx_dual policy outputs and the collision guard inputs (SPEC-300 4.4).

PolicyGate, StepPairer and load_config are pure and unit tested. GateNode wires
them to ROS; it runs in the Cyclo Intelligence container, which has the
interfaces package of the /policy/inference_command service.

PolicyGate takes the arms and cameras it guards (default: the omx_dual left, right
and top, side). With one arm (arms=(<set>,), cameras from configs/sets.yaml) it
checks a 6-DOF step the same way: limits (reject or clamp), max_step, timeouts,
stop.

A trial starts from the measured pose, or, with the optional resume section of
configs/dual_arm.yaml, from the last output of the previous trial when the follower
is still near it (PolicyGate._start_reference). Both trial starts are recorded.

GateNode runs in one of two ways (gate_topics):
    omx_dual  /omx_dual/<arm>/joint_trajectory (left, right paired) -> /<arm>/leader/joint_trajectory
    one set   /<set>/policy/joint_trajectory                        -> /<set>/leader/joint_trajectory
The one-set policy topic is docs/interfaces.md's. ./omx starts the gate only
without the leaders (--no-leader), so it never sits between a leader and its
follower.
"""

from __future__ import annotations

import argparse
import collections
import json
import math
import os
import sys
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from typing import Any

try:
    from dual_arm import (
        ARMS,
        CAMERAS,
        JOINTS,
        order_arm_values,
        pack_dual_values,
        prefixed_joints,
        unpack_dual_values,
    )
except ImportError:  # pragma: no cover - package import fallback
    from scripts.dual_arm import (
        ARMS,
        CAMERAS,
        JOINTS,
        order_arm_values,
        pack_dual_values,
        prefixed_joints,
        unpack_dual_values,
    )

STATE_TOPICS: dict[str, str] = {
    'left': '/left/joint_states',
    'right': '/right/joint_states',
}
IMAGE_TOPICS: dict[str, str] = {
    'top': '/top/image_raw/compressed',
    'side': '/side/image_raw/compressed',
}
GUARD_INPUT_TOPICS: dict[str, str] = {
    'left': '/left/leader/joint_trajectory',
    'right': '/right/leader/joint_trajectory',
}
GUARD_EVENTS_TOPIC = '/collision_guard/events'
MONITOR_ALARM_TOPIC = '/dxl_monitor/alarm'
MONITOR_STATUS_TOPIC = '/dxl_monitor/status'


def policy_topic(set_name: str) -> str:
    """One-set policy action topic (docs/interfaces.md): the policy publishes here, the gate reads it.

    The one-set Cyclo robot type (config_tool.py cyclo_config) uses it as its action
    topic, so it is also what Cyclo records: while the leader drives the follower,
    policy_record_relay.py copies the leader commands onto it.
    """
    return f'/{set_name}/policy/joint_trajectory'


def command_topic(set_name: str) -> str:
    """Follower command input of a set: the leader, the gate and ./omx pose publish here."""
    return f'/{set_name}/leader/joint_trajectory'


def gate_topics(arms: Sequence[str] = ARMS, cameras: Sequence[str] = CAMERAS) -> dict[str, dict[str, str]]:
    """The topics GateNode reads and writes for these arms and cameras.

    arms is either the omx_dual pair (left, right: policy on /omx_dual/<arm>/joint_trajectory)
    or one set from configs/sets.yaml (policy on policy_topic(set)).
    """
    arms = _check_arms(arms)
    if len(arms) == 2 and set(arms) == set(ARMS):
        try:
            from dual_relay import action_topic
        except ImportError:  # pragma: no cover - package import fallback
            from scripts.dual_relay import action_topic
        policy = {arm: action_topic(arm) for arm in arms}
    elif len(arms) == 1:
        policy = {arms[0]: policy_topic(arms[0])}
    else:
        raise ValueError(f'관문은 한 세트 또는 omx_dual(left, right)만 맡습니다: {arms!r}')
    if isinstance(cameras, (str, bytes)) or not isinstance(cameras, Sequence) or not cameras:
        raise ValueError(f'카메라 이름 목록이 올바르지 않습니다: {cameras!r}')
    return {
        'policy': policy,
        'output': {arm: command_topic(arm) for arm in arms},
        'state': {arm: f'/{arm}/joint_states' for arm in arms},
        'image': {cam: f'/{cam}/image_raw/compressed' for cam in cameras},
    }
INFERENCE_COMMAND_SERVICE = '/policy/inference_command'
INFERENCE_STOP_COMMAND = 4

_EVENT_KINDS = frozenset(('reject', 'hold', 'stop'))
_STOP_EVENT_KINDS = frozenset(('hold', 'stop'))


@dataclass(frozen=True)
class StopAction:
    """Outputs and requests produced when the gate halts an inference trial."""

    reason: str
    request_stop_service: bool
    service_name: str
    command: str
    command_code: int
    hold_targets: dict[str, tuple[tuple[str, ...], list[float]] | None]
    dropped_steps: int


@dataclass(frozen=True)
class StepDecision:
    """Outcome of evaluating one dual-arm policy step."""

    accepted: bool
    targets: dict[str, tuple[tuple[str, ...], list[float]]] | None
    reason: str | None = None
    stop_action: StopAction | None = None


def _finite_float(value: Any, label: str) -> float:
    if isinstance(value, bool) or value is None:
        raise ValueError(f'{label} 값이 유한한 숫자가 아닙니다: {value!r}')
    try:
        num = float(value)
    except (TypeError, ValueError) as exc:
        raise ValueError(f'{label} 값이 유한한 숫자가 아닙니다: {value!r}') from exc
    if not math.isfinite(num):
        raise ValueError(f'{label} 값이 유한한 숫자가 아닙니다: {value!r}')
    return num


def _positive_float(value: Any, label: str) -> float:
    num = _finite_float(value, label)
    if num <= 0.0:
        raise ValueError(f'{label} 값은 0보다 커야 합니다: {num}')
    return num


def _check_arms(arms: Sequence[str]) -> tuple[str, ...]:
    """Arm (set) names the gate guards: one or more distinct, non-empty names."""
    if isinstance(arms, (str, bytes)) or not isinstance(arms, Sequence) or not arms:
        raise ValueError(f'팔 이름 목록이 올바르지 않습니다: {arms!r}')
    out = tuple(arms)
    if any(not isinstance(a, str) or not a or a in JOINTS for a in out) or len(set(out)) != len(out):
        raise ValueError(f'팔 이름 목록이 올바르지 않습니다: {arms!r}')
    return out


def _order_values(arm: str, names: Sequence[str], positions: Sequence[Any]) -> list[float]:
    """order_arm_values for any set name: <arm>_joint1 style names are stripped first.

    dual_arm.order_arm_values only knows the omx_dual arms (left, right); a one-arm
    set may have another name in configs/sets.yaml.
    """
    if arm in ARMS:
        return order_arm_values(names, positions, arm=arm)
    if not isinstance(names, (str, bytes)) and isinstance(names, Sequence):
        prefix = f'{arm}_'
        names = [n[len(prefix):] if isinstance(n, str) and n.startswith(prefix) else n for n in names]
    return order_arm_values(names, positions)


def _arm_output_names(arm: str, prefixed: bool) -> tuple[str, ...]:
    if not prefixed:
        return JOINTS
    return prefixed_joints(arm) if arm in ARMS else tuple(f'{arm}_{j}' for j in JOINTS)


def normalize_joint_limits(
    joint_limits: Mapping[str, Any],
    arms: Sequence[str] = ARMS,
) -> dict[str, list[tuple[float, float]]]:
    """Normalize per-joint (min, max) rad bounds for every arm without inventing defaults.

    joint_limits is either one joint mapping used for every arm, or one joint mapping per arm
    keyed exactly by the arm names.
    """
    arms = _check_arms(arms)
    if not isinstance(joint_limits, Mapping) or not joint_limits:
        raise ValueError('joint_limits는 비어 있지 않은 매핑이어야 합니다.')

    if set(joint_limits.keys()) == set(arms):
        per_arm = {arm: joint_limits[arm] for arm in arms}
    else:
        per_arm = {arm: joint_limits for arm in arms}

    normalized: dict[str, list[tuple[float, float]]] = {}
    for arm in arms:
        mapping = per_arm[arm]
        if not isinstance(mapping, Mapping):
            raise ValueError(f'{arm} 관절 한도가 매핑이 아닙니다.')
        extra = [k for k in mapping.keys() if k not in JOINTS]
        if extra:
            raise ValueError(f'{arm} 관절 한도에 알 수 없는 관절이 있습니다: {", ".join(map(str, extra))}')
        missing = [j for j in JOINTS if j not in mapping]
        if missing:
            raise ValueError(f'{arm} 관절 한도에 빠진 관절이 있습니다: {", ".join(missing)}')
        arm_bounds: list[tuple[float, float]] = []
        for joint in JOINTS:
            pair = mapping[joint]
            if isinstance(pair, (str, bytes)) or not isinstance(pair, Sequence) or len(pair) != 2:
                raise ValueError(f'{arm}.{joint} 한도는 (하한, 상한) 쌍이어야 합니다: {pair!r}')
            low = _finite_float(pair[0], f'{arm}.{joint}.min')
            high = _finite_float(pair[1], f'{arm}.{joint}.max')
            if low > high:
                raise ValueError(f'{arm}.{joint} 하한({low})이 상한({high})보다 큽니다.')
            arm_bounds.append((low, high))
        normalized[arm] = arm_bounds
    return normalized


def normalize_max_step(max_step: Mapping[str, Any], arms: Sequence[str] = ARMS) -> dict[str, list[float]]:
    """Normalize per-joint rad/step limits for every arm without inventing defaults."""
    arms = _check_arms(arms)
    if not isinstance(max_step, Mapping) or not max_step:
        raise ValueError('max_step은 비어 있지 않은 매핑이어야 합니다.')

    if set(max_step.keys()) == set(arms):
        per_arm = {arm: max_step[arm] for arm in arms}
    else:
        per_arm = {arm: max_step for arm in arms}

    normalized: dict[str, list[float]] = {}
    for arm in arms:
        mapping = per_arm[arm]
        if not isinstance(mapping, Mapping):
            raise ValueError(f'{arm} 이동량 상한이 매핑이 아닙니다.')
        extra = [k for k in mapping.keys() if k not in JOINTS]
        if extra:
            raise ValueError(f'{arm} 이동량 상한에 알 수 없는 관절이 있습니다: {", ".join(map(str, extra))}')
        missing = [j for j in JOINTS if j not in mapping]
        if missing:
            raise ValueError(f'{arm} 이동량 상한에 빠진 관절이 있습니다: {", ".join(missing)}')
        normalized[arm] = [
            _positive_float(mapping[joint], f'{arm}.{joint}.max_step')
            for joint in JOINTS
        ]
    return normalized


def split_step(
    names: Sequence[str],
    positions: Sequence[Any],
) -> tuple[tuple[tuple[str, ...], list[float]], tuple[tuple[str, ...], list[float]]]:
    """Split a combined 12-DOF dual-arm step into (left, right) canonical bundles."""
    packed = pack_dual_values(names, positions)
    unpacked = unpack_dual_values(packed, prefixed=False)
    return unpacked['left'], unpacked['right']


def validate_step(
    left: tuple[Sequence[str], Sequence[Any]] | None,
    right: tuple[Sequence[str], Sequence[Any]] | None,
    joint_limits: Mapping[str, Sequence[tuple[float, float]]],
    clamp: bool = False,
) -> tuple[dict[str, list[float]] | None, str | None]:
    """Validate both arms of a policy step against joint names, finiteness, and limits.

    clamp=True moves an out-of-range target to the nearest limit instead of
    rejecting the step (out_of_range: clamp in configs/dual_arm.yaml). Missing
    joints and non-finite values are rejected either way.
    """
    return validate_bundles({'left': left, 'right': right}, joint_limits, ARMS, clamp=clamp)


def validate_bundles(
    bundles: Mapping[str, tuple[Sequence[str], Sequence[Any]] | None],
    joint_limits: Mapping[str, Sequence[tuple[float, float]]],
    arms: Sequence[str] = ARMS,
    clamp: bool = False,
) -> tuple[dict[str, list[float]] | None, str | None]:
    """validate_step for any arm list: one (names, values) bundle per arm in arms."""
    missing = [arm for arm in arms if bundles.get(arm) is None]
    if missing:
        what = '양팔 목표' if len(arms) > 1 else '팔 목표'
        return None, f'{what} 중 누락된 묶음이 있습니다: {", ".join(missing)}'
    extra = [arm for arm in bundles if arm not in arms]
    if extra:
        return None, f'관문이 맡지 않은 팔의 목표입니다: {", ".join(map(str, extra))}'

    parsed: dict[str, list[float]] = {}

    for arm in arms:
        bundle = bundles[arm]
        if not isinstance(bundle, tuple) or len(bundle) != 2:
            return None, f'{arm} 목표는 (관절 이름, 값) 쌍이어야 합니다.'
        names, positions = bundle
        try:
            ordered = _order_values(arm, names, positions)
        except ValueError as exc:
            return None, f'{arm} 목표 오류: {exc}'

        limits = joint_limits[arm]
        for idx, (val, (low, high)) in enumerate(zip(ordered, limits)):
            joint = JOINTS[idx]
            if clamp and (val < low or val > high):
                ordered[idx] = min(max(val, low), high)
            elif val < low or val > high:
                return (
                    None,
                    f'{arm} {joint} 목표({val:.4f} rad)가 허용 범위 [{low:.4f}, {high:.4f}]를 벗어났습니다.',
                )
        parsed[arm] = ordered

    return parsed, None


def clamp_step(
    targets: Mapping[str, Sequence[float]],
    reference: Mapping[str, Sequence[float]],
    max_step: Mapping[str, Sequence[float]],
) -> dict[str, list[float]]:
    """Clamp per-joint target deltas from reference within max_step (every arm in targets)."""
    clamped: dict[str, list[float]] = {}
    for arm in targets:
        arm_targets = targets[arm]
        arm_ref = reference[arm]
        arm_limits = max_step[arm]
        out: list[float] = []
        for target, ref, limit in zip(arm_targets, arm_ref, arm_limits):
            delta = target - ref
            if delta > limit:
                delta = limit
            elif delta < -limit:
                delta = -limit
            out.append(ref + delta)
        clamped[arm] = out
    return clamped


def parse_guard_event_json(payload: str) -> dict[str, Any]:
    """Parse and validate a /collision_guard/events JSON payload."""
    if not isinstance(payload, str):
        raise ValueError('충돌 방지 사건 페이로드는 JSON 문자열이어야 합니다.')
    try:
        data = json.loads(payload)
    except ValueError as exc:
        raise ValueError(f'충돌 방지 사건 JSON을 해석하지 못했습니다: {exc}') from exc
    if not isinstance(data, Mapping):
        raise ValueError('충돌 방지 사건 JSON은 객체여야 합니다.')
    for key in ('time', 'arms', 'kind', 'reason'):
        if key not in data:
            raise ValueError(f'충돌 방지 사건에 {key} 키가 없습니다.')

    event_time = _finite_float(data['time'], 'event.time')
    arms = data['arms']
    if isinstance(arms, (str, bytes)) or not isinstance(arms, Sequence) or not arms:
        raise ValueError(f'충돌 방지 사건 arms 형식이 올바르지 않습니다: {arms!r}')
    if any(not isinstance(a, str) or not a.strip() for a in arms):
        raise ValueError(f'충돌 방지 사건 arms 항목이 올바르지 않습니다: {arms!r}')

    kind = data['kind']
    if kind not in _EVENT_KINDS:
        raise ValueError(f'알 수 없는 충돌 방지 사건 종류입니다: {kind!r}')
    reason = data['reason']
    if not isinstance(reason, str) or not reason.strip():
        raise ValueError(f'충돌 방지 사건 reason이 비어 있습니다: {reason!r}')

    return {
        'time': event_time,
        'arms': [a.strip() for a in arms],
        'kind': kind,
        'reason': reason.strip(),
    }


def parse_motor_status_json(payload: str) -> tuple[bool, str | None]:
    """Interpret /dxl_monitor/status JSON conservatively (fail-safe on unknown format)."""
    if not isinstance(payload, str):
        return False, '모터 상태 페이로드가 문자열이 아닙니다.'
    try:
        data = json.loads(payload)
    except ValueError as exc:
        return False, f'모터 상태 JSON을 해석하지 못했습니다: {exc}'
    if not isinstance(data, Mapping):
        return False, '모터 상태 JSON은 객체여야 합니다.'

    recognized = False
    detail = data.get('reason')
    detail_str = str(detail).strip() if detail else ''

    for key in ('alarm_active', 'alarm'):
        if key in data:
            recognized = True
            if bool(data[key]):
                return False, detail_str or f'모터 경보 상태({key}=true)'

    if 'alarms' in data:
        recognized = True
        alarms = data['alarms']
        if alarms:
            return False, detail_str or f'모터 경보 목록 활성: {alarms!r}'

    if 'ok' in data:
        recognized = True
        if data['ok'] is not True:
            return False, detail_str or f'모터 상태 비정상(ok={data["ok"]!r})'

    if 'status' in data:
        recognized = True
        status_val = str(data['status']).strip().lower()
        if status_val not in ('ok', 'normal', 'healthy'):
            return False, detail_str or f'모터 상태 비정상(status={data["status"]!r})'

    if not recognized:
        return False, '모터 상태 필드를 확인할 수 없습니다.'
    return True, None


class PolicyGate:
    """Pure state machine for policy command validation, clamping, and halt.

    arms and cameras default to omx_dual (left, right; top, side). For one arm give
    arms=(<set>,) and the cameras of configs/sets.yaml: a step is then one 6-DOF bundle.
    """

    def __init__(
        self,
        *,
        joint_limits: Mapping[str, Any],
        max_step: Mapping[str, Any],
        state_timeout_s: float,
        image_timeout_s: float,
        monitor_timeout_s: float,
        output_prefixed: bool = False,
        out_of_range: str = 'reject',
        arms: Sequence[str] = ARMS,
        cameras: Sequence[str] = CAMERAS,
        resume: Mapping[str, Any] | None = None,
    ) -> None:
        self.arms = _check_arms(arms)
        if isinstance(cameras, (str, bytes)) or not isinstance(cameras, Sequence) or not cameras \
                or any(not isinstance(c, str) or not c for c in cameras) or len(set(cameras)) != len(cameras):
            raise ValueError(f'카메라 이름 목록이 올바르지 않습니다: {cameras!r}')
        self.cameras = tuple(cameras)
        if out_of_range not in OUT_OF_RANGE:
            raise ValueError(f'out_of_range는 {", ".join(OUT_OF_RANGE)} 중 하나여야 합니다: {out_of_range!r}')
        self.out_of_range = out_of_range
        self.joint_limits = normalize_joint_limits(joint_limits, self.arms)
        self.max_step = normalize_max_step(max_step, self.arms)
        self.state_timeout_s = _positive_float(state_timeout_s, 'state_timeout_s')
        self.image_timeout_s = _positive_float(image_timeout_s, 'image_timeout_s')
        self.monitor_timeout_s = _positive_float(monitor_timeout_s, 'monitor_timeout_s')
        self.output_prefixed = bool(output_prefixed)
        self.resume = normalize_resume(resume)

        self.active = False
        self.stopped = False
        self.stop_reason: str | None = None
        self.trial_failed = False
        self.trial_start_time: float | None = None

        self.current_pose: dict[str, list[float] | None] = {arm: None for arm in self.arms}
        self.prev_target: dict[str, list[float]] | None = None
        self.last_state_time: dict[str, float | None] = {arm: None for arm in self.arms}
        self.last_image_time: dict[str, float | None] = {cam: None for cam in self.cameras}
        self.last_motor_status_time: float | None = None
        self.motor_alarm_active = False

        # Last accepted output per arm and when (kept across trials, see _start_reference),
        # and how the present trial chose its first reference per arm.
        self.last_output: dict[str, tuple[list[float], float] | None] = {arm: None for arm in self.arms}
        self.start_from: dict[str, dict[str, Any]] = {}

        self.trial_events: list[dict[str, Any]] = []
        self._pending: collections.deque[
            dict[str, tuple[Sequence[str], Sequence[Any]] | None]
        ] = collections.deque()

        self._stop_action_emitted = False
        self.stop_service_ok: bool | None = None
        self.stop_service_detail: str | None = None
        self.arm_stop_ok: dict[str, bool | None] = {arm: None for arm in self.arms}
        self.arm_stop_detail: dict[str, str | None] = {arm: None for arm in self.arms}

    @property
    def pending_count(self) -> int:
        """Number of policy steps waiting in the gate queue."""
        return len(self._pending)

    def _output_names(self, arm: str) -> tuple[str, ...]:
        return _arm_output_names(arm, self.output_prefixed)

    def stop_confirmed(self) -> bool:
        """True only when STOP service and every arm's stop/hold checks succeeded."""
        return (
            self.stop_service_ok is True
            and all(self.arm_stop_ok[arm] is True for arm in self.arms)
        )

    def unconfirmed_reasons(self) -> list[str]:
        """Describe every stop confirmation step that has not succeeded."""
        reasons: list[str] = []
        if self.stop_service_ok is not True:
            detail = f' ({self.stop_service_detail})' if self.stop_service_detail else ''
            state = '실패' if self.stop_service_ok is False else '미확인'
            reasons.append(f'{INFERENCE_COMMAND_SERVICE} STOP {state}{detail}')
        for arm in self.arms:
            if self.arm_stop_ok[arm] is not True:
                detail = f' ({self.arm_stop_detail[arm]})' if self.arm_stop_detail[arm] else ''
                state = '실패' if self.arm_stop_ok[arm] is False else '미확인'
                reasons.append(f'{arm} 정지 {state}{detail}')
        return reasons

    def reset_after_operator_check(self) -> None:
        """Clear a latched unconfirmed-stop state after explicit operator verification."""
        self.active = False
        self.stopped = False
        self.stop_reason = None
        self._pending.clear()
        self._stop_action_emitted = False
        self.stop_service_ok = None
        self.stop_service_detail = None
        self.arm_stop_ok = {arm: None for arm in self.arms}
        self.arm_stop_detail = {arm: None for arm in self.arms}
        self.forget_last_output()

    def forget_last_output(self) -> None:
        """The next trial starts from the measured pose: something else may have commanded the arms.

        Called on a stop (the hold sends the measured pose), after an operator reset and while
        ./omx pose moves the arms.
        """
        self.last_output = {arm: None for arm in self.arms}

    def start_trial(self, now: float) -> None:
        """Start a new inference trial, requiring fresh current poses and inputs."""
        now_f = _finite_float(now, 'now')
        if self.stopped and not self.stop_confirmed():
            missing = ', '.join(self.unconfirmed_reasons())
            raise RuntimeError(f'이전 정지가 확인되지 않아 차단을 유지합니다: {missing}')

        self.active = True
        self.stopped = False
        self.stop_reason = None
        self.trial_failed = False
        self.trial_start_time = now_f

        self.current_pose = {arm: None for arm in self.arms}
        self.prev_target = None
        self.last_state_time = {arm: None for arm in self.arms}
        self.last_image_time = {cam: None for cam in self.cameras}
        self.last_motor_status_time = None
        self.motor_alarm_active = False

        self.trial_events = []
        self._pending.clear()
        self.start_from = {}

        self._stop_action_emitted = False
        self.stop_service_ok = None
        self.stop_service_detail = None
        self.arm_stop_ok = {arm: None for arm in self.arms}
        self.arm_stop_detail = {arm: None for arm in self.arms}

    def _trigger_stop(self, reason: str) -> StopAction | None:
        self.forget_last_output()
        if not self.active:
            return None
        self.stopped = True
        if self.stop_reason is None:
            self.stop_reason = reason
        self.trial_failed = True
        dropped = len(self._pending)
        self._pending.clear()

        if self._stop_action_emitted:
            return None
        self._stop_action_emitted = True

        hold_targets: dict[str, tuple[tuple[str, ...], list[float]] | None] = {}
        for arm in self.arms:
            pose = self.current_pose[arm]
            hold_targets[arm] = (self._output_names(arm), list(pose)) if pose is not None else None

        return StopAction(
            reason=self.stop_reason,
            request_stop_service=True,
            service_name=INFERENCE_COMMAND_SERVICE,
            command='STOP',
            command_code=INFERENCE_STOP_COMMAND,
            hold_targets=hold_targets,
            dropped_steps=dropped,
        )

    def update_joint_state(
        self,
        arm: str,
        names: Sequence[str],
        positions: Sequence[Any],
        now: float,
    ) -> bool:
        """Record a valid current pose for arm; invalid states are ignored."""
        if arm not in self.arms:
            raise ValueError(f'알 수 없는 팔 이름입니다: {arm!r}')
        now_f = _finite_float(now, 'now')
        try:
            ordered = _order_values(arm, names, positions)
        except ValueError:
            return False
        self.current_pose[arm] = ordered
        self.last_state_time[arm] = now_f
        return True

    def update_image(self, camera: str, now: float) -> None:
        """Record receipt of a fresh frame timestamp for one of the gate's cameras."""
        if camera not in self.cameras:
            raise ValueError(f'알 수 없는 카메라 이름입니다: {camera!r}')
        now_f = _finite_float(now, 'now')
        self.last_image_time[camera] = now_f

    def update_motor_status(
        self,
        now: float,
        *,
        ok: bool,
        reason: str | None = None,
    ) -> StopAction | None:
        """Record a /dxl_monitor/status update; alarms immediately stop an active trial."""
        now_f = _finite_float(now, 'now')
        if ok:
            self.motor_alarm_active = False
            self.last_motor_status_time = now_f
            return None
        self.motor_alarm_active = True
        detail = reason.strip() if isinstance(reason, str) and reason.strip() else '모터 상태 경보'
        return self._trigger_stop(detail)

    def update_motor_status_json(self, payload: str, now: float) -> StopAction | None:
        """Parse /dxl_monitor/status JSON and update motor status."""
        ok, reason = parse_motor_status_json(payload)
        return self.update_motor_status(now, ok=ok, reason=reason)

    def on_motor_alarm(self, payload: str, now: float) -> StopAction | None:
        """Handle a /dxl_monitor/alarm message and immediately stop an active trial."""
        _finite_float(now, 'now')
        self.motor_alarm_active = True
        detail = '모터 경보(/dxl_monitor/alarm)'
        if isinstance(payload, str) and payload.strip():
            try:
                parsed = json.loads(payload)
                if isinstance(parsed, Mapping):
                    reason = parsed.get('reason')
                    if reason:
                        detail = f'모터 경보: {reason}'
            except ValueError:
                detail = f'모터 경보: {payload.strip()}'
        return self._trigger_stop(detail)

    def on_guard_event(self, payload: str, now: float) -> StopAction | None:
        """Record a /collision_guard/events JSON message; stop on hold/stop, keep going on reject."""
        _finite_float(now, 'now')
        try:
            event = parse_guard_event_json(payload)
        except ValueError as exc:
            return self._trigger_stop(f'충돌 방지 사건 해석 실패: {exc}')

        self.trial_events.append(event)
        if event['kind'] in _STOP_EVENT_KINDS:
            return self._trigger_stop(f'충돌 방지 {event["kind"]}: {event["reason"]}')
        return None

    def enqueue_step(
        self,
        left: tuple[Sequence[str], Sequence[Any]] | None,
        right: tuple[Sequence[str], Sequence[Any]] | None,
    ) -> bool:
        """Queue a dual-arm policy step for evaluation unless the trial is inactive or stopped."""
        return self.enqueue({'left': left, 'right': right})

    def enqueue(self, bundles: Mapping[str, tuple[Sequence[str], Sequence[Any]] | None]) -> bool:
        """Queue one policy step ({arm: (names, values)}) unless the trial is inactive or stopped."""
        if not self.active or self.stopped:
            return False
        self._pending.append(dict(bundles))
        return True

    def _stale_reason(self, now: float) -> str | None:
        assert self.trial_start_time is not None
        if self.last_motor_status_time is None:
            if now - self.trial_start_time >= self.monitor_timeout_s:
                return f'모터 상태 수신 중단 ({self.monitor_timeout_s} s 초과)'
        elif now - self.last_motor_status_time >= self.monitor_timeout_s:
            return f'모터 상태 갱신 중단 ({self.monitor_timeout_s} s 초과)'

        for arm in self.arms:
            ts = self.last_state_time[arm]
            if ts is None:
                if now - self.trial_start_time >= self.state_timeout_s:
                    return f'{arm} 관절 상태 수신 중단 ({self.state_timeout_s} s 초과)'
            elif now - ts >= self.state_timeout_s:
                return f'{arm} 관절 상태 갱신 중단 ({self.state_timeout_s} s 초과)'

        for cam in self.cameras:
            ts = self.last_image_time[cam]
            if ts is None:
                if now - self.trial_start_time >= self.image_timeout_s:
                    return f'{cam} 영상 수신 중단 ({self.image_timeout_s} s 초과)'
            elif now - ts >= self.image_timeout_s:
                return f'{cam} 영상 갱신 중단 ({self.image_timeout_s} s 초과)'
        return None

    def check_stop(self, now: float) -> StopAction | None:
        """Evaluate stop conditions (alarm, monitor timeout, arm state or camera timeout)."""
        now_f = _finite_float(now, 'now')
        if not self.active or self.stopped:
            return None
        if self.motor_alarm_active:
            return self._trigger_stop('모터 경보 상태가 활성입니다.')
        stale = self._stale_reason(now_f)
        if stale is not None:
            return self._trigger_stop(stale)
        return None

    def ready(self, now: float) -> tuple[bool, list[str]]:
        """Check whether valid states for every arm and camera, and motor status have arrived."""
        now_f = _finite_float(now, 'now')
        if not self.active or self.stopped:
            return False, ['관문 비활성 또는 정지됨']
        missing: list[str] = []
        for arm in self.arms:
            ts = self.last_state_time[arm]
            if self.current_pose[arm] is None or ts is None or now_f - ts >= self.state_timeout_s:
                missing.append(f'{arm} 관절 상태')
        for cam in self.cameras:
            ts = self.last_image_time[cam]
            if ts is None or now_f - ts >= self.image_timeout_s:
                missing.append(f'{cam} 영상')
        if (
            self.last_motor_status_time is None
            or self.motor_alarm_active
            or now_f - self.last_motor_status_time >= self.monitor_timeout_s
        ):
            missing.append('정상 모터 상태')
        return len(missing) == 0, missing

    def submit_step(
        self,
        left: tuple[Sequence[str], Sequence[Any]] | None,
        right: tuple[Sequence[str], Sequence[Any]] | None,
        now: float,
    ) -> StepDecision:
        """Validate and step-clamp one dual-arm policy step."""
        return self.submit({'left': left, 'right': right}, now)

    def submit_vector(self, action: Sequence[Any], now: float) -> StepDecision:
        """Validate one flat policy action: 6 values per arm in arms order, JOINTS order in each arm.

        A vector of the wrong length is rejected (one arm: 6, omx_dual: 12).
        """
        n = len(JOINTS)
        dof = n * len(self.arms)
        if isinstance(action, (str, bytes)) or not isinstance(action, Sequence):
            try:
                action = list(action)  # numpy arrays, tensors
            except TypeError:
                return StepDecision(False, None, f'행동이 숫자 목록이 아닙니다: {action!r}')
        if len(action) != dof:
            return StepDecision(False, None, f'행동 차원이 {dof}가 아니라 {len(action)}입니다.')
        bundles = {arm: (JOINTS, list(action[i * n:(i + 1) * n])) for i, arm in enumerate(self.arms)}
        return self.submit(bundles, now)

    def submit(
        self,
        bundles: Mapping[str, tuple[Sequence[str], Sequence[Any]] | None],
        now: float,
    ) -> StepDecision:
        """Validate and step-clamp one policy step: one (names, values) bundle per arm."""
        now_f = _finite_float(now, 'now')
        if not self.active:
            return StepDecision(False, None, '시도가 시작되지 않았습니다.')
        if self.stopped:
            return StepDecision(False, None, f'관문이 닫혀 있습니다: {self.stop_reason}')

        stop_action = self.check_stop(now_f)
        if stop_action is not None:
            return StepDecision(False, None, stop_action.reason, stop_action=stop_action)

        is_ready, missing = self.ready(now_f)
        if not is_ready:
            return StepDecision(False, None, f'초기 입력 대기 중: {", ".join(missing)}')

        parsed, err = validate_bundles(bundles, self.joint_limits, self.arms, clamp=self.out_of_range == 'clamp')
        if parsed is None:
            return StepDecision(False, None, err)

        if self.prev_target is None:
            reference = {}
            for arm in self.arms:
                reference[arm], self.start_from[arm] = self._start_reference(arm, now_f)
        else:
            reference = self.prev_target

        clamped = clamp_step(parsed, reference, self.max_step)
        self.prev_target = clamped
        for arm in self.arms:
            self.last_output[arm] = (list(clamped[arm]), now_f)
        formatted = {
            arm: (self._output_names(arm), list(clamped[arm]))
            for arm in self.arms
        }
        return StepDecision(True, formatted)

    def _start_reference(self, arm: str, now: float) -> tuple[list[float], dict[str, Any]]:
        """Reference of the first step of a trial for one arm, and a record of why.

        Without the resume settings: the measured pose (as before). With them, joints 1 to 5
        start from the last output of an earlier trial when every one of them is within
        arm_rad of it (the follower still holds that command; R3 sag is 0.03 to 0.05 rad),
        the last output is no older than max_age_s and inside the limits. The gripper then
        also starts from the last output when it is within gripper_rad of it, or when it
        stopped more open than the command by up to gripper_held_rad: closing on an object
        (the OMX gripper closes toward smaller values). Otherwise the measured value.
        Since the follower's goal is still the last output, starting there sends nothing
        new; starting from the measured pose would command the sag and loosen the grip.
        """
        measured = list(self.current_pose[arm])
        info: dict[str, Any] = {'arm': 'measured', 'gripper': 'measured'}
        if self.resume is None:
            info['why'] = 'no_resume_config'
            return measured, info
        last = self.last_output.get(arm)
        if last is None:
            info['why'] = 'no_last_output'
            return measured, info
        values, when = last
        info['age_s'] = round(now - when, 3)
        if now - when > self.resume['max_age_s']:
            info['why'] = 'old'
            return measured, info
        limits = self.joint_limits[arm]
        if any(not (low <= v <= high) for v, (low, high) in zip(values, limits)):
            info['why'] = 'last_output_out_of_range'
            return measured, info
        diff = [m - v for m, v in zip(measured, values)]
        info['diff'] = [round(d, 4) for d in diff]
        arm_moved = [JOINTS[i] for i in range(len(JOINTS) - 1) if abs(diff[i]) > self.resume['arm_rad']]
        if arm_moved:
            info['why'] = 'arm_moved'
            info['moved'] = arm_moved
            return measured, info
        reference = list(values[:-1]) + [measured[-1]]
        info['arm'] = 'last_output'
        grip = diff[-1]
        if abs(grip) <= self.resume['gripper_rad']:
            info['gripper'] = 'last_output'
            info['why'] = 'near'
        elif 0.0 < grip <= self.resume['gripper_held_rad']:
            info['gripper'] = 'last_output'
            info['why'] = 'gripper_held'
        else:
            info['why'] = 'gripper_moved'
            return reference, info
        reference[-1] = values[-1]
        return reference, info

    def process_next(self, now: float) -> StepDecision | None:
        """Check stop conditions and evaluate the oldest queued step if any."""
        now_f = _finite_float(now, 'now')
        stop_action = self.check_stop(now_f)
        if stop_action is not None:
            return StepDecision(False, None, stop_action.reason, stop_action=stop_action)
        if not self._pending:
            return None
        return self.submit(self._pending.popleft(), now_f)

    def end_trial(self) -> None:
        """End the trial without a stop: no more targets until start_trial."""
        self.active = False
        self._pending.clear()

    def record_stop_service_result(self, ok: bool, detail: str | None = None) -> None:
        """Record the /policy/inference_command STOP service response separately."""
        self.stop_service_ok = bool(ok)
        self.stop_service_detail = detail.strip() if isinstance(detail, str) and detail.strip() else None

    def record_arm_stop_result(self, arm: str, ok: bool, detail: str | None = None) -> None:
        """Record stop/hold verification result separately for each follower."""
        if arm not in self.arms:
            raise ValueError(f'알 수 없는 팔 이름입니다: {arm!r}')
        self.arm_stop_ok[arm] = bool(ok)
        self.arm_stop_detail[arm] = detail.strip() if isinstance(detail, str) and detail.strip() else None




# ---------------------------------------------------------------- settings

DEFAULT_CONFIG = os.path.join(os.path.dirname(os.path.dirname(os.path.realpath(__file__))),
                              'configs', 'dual_arm.yaml')
# Optional. reject (default): a step with a target outside limits is dropped.
# clamp: the target is moved to the limit. For policies trained on leader actions that
# went past what the follower can reach (the follower stopped at its limit while recording).
OUT_OF_RANGE = ('reject', 'clamp')
_SECTIONS = {
    'limits': None,
    'max_step': None,
    'timeouts': ('state_s', 'image_s', 'monitor_s'),
    'gate': ('pair_window_s', 'idle_gap_s', 'stop_confirm_s', 'still_rad', 'still_s'),
    'pose': ('speed', 'tolerance_deg', 'timeout_s'),
}


# Optional. Where a new trial starts (PolicyGate._start_reference). Without it every trial
# starts from the measured pose.
RESUME_KEYS = ('arm_rad', 'gripper_rad', 'gripper_held_rad', 'max_age_s')


def normalize_resume(resume: Mapping[str, Any] | None) -> dict[str, float] | None:
    """The resume section: every key, positive, gripper_held_rad not below gripper_rad; None stays None."""
    if resume is None:
        return None
    if not isinstance(resume, Mapping) or set(resume) != set(RESUME_KEYS):
        raise ValueError(f'resume 에는 {", ".join(RESUME_KEYS)} 만 적습니다: {resume!r}')
    out = {k: _positive_float(resume[k], f'resume.{k}') for k in RESUME_KEYS}
    if out['gripper_held_rad'] < out['gripper_rad']:
        raise ValueError(f'resume.gripper_held_rad({out["gripper_held_rad"]})가 '
                         f'gripper_rad({out["gripper_rad"]})보다 작습니다.')
    return out


def load_config(path: str = DEFAULT_CONFIG, arms: Sequence[str] = ARMS) -> dict[str, Any]:
    """Read configs/dual_arm.yaml. Every value is required; nothing is filled in.

    arms: the arms the limits are checked for (one arm: (<set>,); limits may then be one
    joint mapping or {<set>: joint mapping}).
    """
    import yaml

    if not os.path.isfile(path):
        raise ValueError(f'{os.path.basename(path)} 이 없습니다. configs/dual_arm.example.yaml 을 복사해 값을 확인하세요.')
    with open(path, encoding='utf-8') as f:
        try:
            data = yaml.safe_load(f)
        except yaml.YAMLError as exc:
            raise ValueError(f'{os.path.basename(path)} 을 읽지 못했습니다: {exc}') from exc
    if not isinstance(data, Mapping):
        raise ValueError(f'{os.path.basename(path)} 의 최상위는 매핑이어야 합니다.')
    unknown = [k for k in data if k not in _SECTIONS and k not in ('out_of_range', 'resume')]
    missing = [k for k in _SECTIONS if k not in data]
    if unknown or missing:
        raise ValueError(f'{os.path.basename(path)}: 알 수 없는 항목 {unknown}, 빠진 항목 {missing}')
    normalize_joint_limits(data['limits'], arms)
    normalize_max_step(data['max_step'], arms)
    out_of_range = data.get('out_of_range', 'reject')
    if out_of_range not in OUT_OF_RANGE:
        raise ValueError(f'out_of_range 는 {", ".join(OUT_OF_RANGE)} 중 하나입니다: {out_of_range!r}')
    config: dict[str, Any] = {'limits': data['limits'], 'max_step': data['max_step'],
                              'out_of_range': out_of_range}
    if 'resume' in data:
        config['resume'] = normalize_resume(data['resume'])
    for section, keys in _SECTIONS.items():
        if keys is None:
            continue
        entry = data[section]
        if not isinstance(entry, Mapping) or set(entry) != set(keys):
            raise ValueError(f'{section} 에는 {", ".join(keys)} 만 적습니다: {entry!r}')
        config[section] = {k: _positive_float(entry[k], f'{section}.{k}') for k in keys}
    return config


# ---------------------------------------------------------------- step pairing

class StepPairer:
    """Pairs the left and right targets of one policy step.

    Cyclo Intelligence publishes one message per arm for each control step,
    left first, both stamped 0. A step is a left message followed by a right
    message within window_s. A left message with no right one in time, and a
    right message with no left one waiting, are dropped; a lost message never
    shifts the later pairs by a step.
    """

    def __init__(self, window_s: float) -> None:
        self.window_s = _positive_float(window_s, 'pair_window_s')
        self._left: tuple[Any, float] | None = None
        self.dropped = {'left': 0, 'right': 0}

    def clear(self) -> None:
        if self._left is not None:
            self.dropped['left'] += 1
        self._left = None

    def expire(self, now: float) -> None:
        if self._left is not None and now - self._left[1] > self.window_s:
            self.clear()

    def left(self, bundle: Any, now: float) -> None:
        self.expire(now)
        if self._left is not None:
            self.dropped['left'] += 1
        self._left = (bundle, now)

    def right(self, bundle: Any, now: float) -> tuple[Any, Any] | None:
        self.expire(now)
        if self._left is None:
            self.dropped['right'] += 1
            return None
        left, self._left = self._left[0], None
        return left, bundle


# ---------------------------------------------------------------- ROS node

POSE_ACTIVE_TOPIC = '/omx_pose/active'
GATE_STATE_TOPIC = '/policy_gate/state'
POSE_HOLD_OFF_S = 1.0
TICK_S = 0.01
STATE_PERIOD_S = 0.2


def _arm_joint_values(names: Sequence[str], positions: Sequence[Any]) -> tuple[tuple[str, ...], list[float]] | None:
    """The six joints of one arm out of a joint state message, or None."""
    found: dict[str, float] = {}
    for name, value in zip(names, positions):
        if name in JOINTS:
            if name in found:
                return None
            found[name] = value
    if len(found) != len(JOINTS):
        return None
    return JOINTS, [found[j] for j in JOINTS]


class _ArmStill:
    """Decides whether an arm stopped after the hold: still for still_s, or not by the deadline."""

    def __init__(self, still_rad: float, still_s: float, deadline: float) -> None:
        self.still_rad = still_rad
        self.still_s = still_s
        self.deadline = deadline
        self.window: collections.deque[tuple[float, list[float]]] = collections.deque()
        self.result: tuple[bool, str] | None = None

    def sample(self, now: float, pose: list[float]) -> None:
        if self.result is not None:
            return
        self.window.append((now, pose))
        while self.window and now - self.window[0][0] > self.still_s:
            self.window.popleft()
        if len(self.window) >= 2 and self.window[-1][0] - self.window[0][0] >= self.still_s * 0.9:
            spread = max(max(p[i] for _, p in self.window) - min(p[i] for _, p in self.window)
                         for i in range(len(pose)))
            if spread <= self.still_rad:
                self.result = (True, f'{spread:.4f} rad 안에서 멈춤')

    def check(self, now: float) -> None:
        if self.result is None and now > self.deadline:
            self.result = (False, '시간 안에 멈춘 것을 확인하지 못함')


class GateNode:  # pragma: no cover - needs ROS and the Cyclo interfaces package
    """Policy gate between the policy action topics and the follower command inputs (gate_topics).

    omx_dual (arms left, right): one step is a left and a right message, paired by StepPairer.
    One set (arms=(<set>,)): every message is one step.
    """

    def __init__(self, node, config: Mapping[str, Any], record_path: str | None,
                 arms: Sequence[str] = ARMS, cameras: Sequence[str] = CAMERAS) -> None:
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import CompressedImage, JointState
        from std_msgs.msg import String
        from trajectory_msgs.msg import JointTrajectory
        from interfaces.srv import InferenceCommand

        topics = gate_topics(arms, cameras)
        self.arms = tuple(arms)
        self.paired = len(self.arms) == 2

        self.node = node
        self.log = node.get_logger()
        self.String = String
        self.JointTrajectory = JointTrajectory
        self.InferenceCommand = InferenceCommand
        self.config = config
        self.record_path = record_path
        timeouts = config['timeouts']
        self.gate = PolicyGate(
            joint_limits=config['limits'], max_step=config['max_step'],
            state_timeout_s=timeouts['state_s'], image_timeout_s=timeouts['image_s'],
            monitor_timeout_s=timeouts['monitor_s'],
            out_of_range=config.get('out_of_range', 'reject'),
            arms=self.arms, cameras=tuple(cameras), resume=config.get('resume'))
        self.settings = config['gate']
        self.pairer = StepPairer(self.settings['pair_window_s'])
        self.trial = 0
        self.record: dict[str, Any] | None = None
        self.last_policy = -math.inf
        self.pose_until = -math.inf
        self.blocked_reason: str | None = None
        self.stop_started: float | None = None
        self.still: dict[str, _ArmStill] = {}
        self.service_future = None
        self.stop_code: int | None = None
        self.said: dict[str, float] = {}

        self.out = {arm: node.create_publisher(JointTrajectory, topics['output'][arm], 10) for arm in self.arms}
        self.state_pub = node.create_publisher(String, GATE_STATE_TOPIC, 10)
        self.stop_client = node.create_client(InferenceCommand, INFERENCE_COMMAND_SERVICE)
        for arm in self.arms:
            node.create_subscription(
                JointTrajectory, topics['policy'][arm], lambda m, a=arm: self.on_policy(a, m), 100)
            node.create_subscription(
                JointState, topics['state'][arm], lambda m, a=arm: self.on_state(a, m), 10)
        for camera in cameras:
            node.create_subscription(
                CompressedImage, topics['image'][camera], lambda m, c=camera: self.on_image(c),
                qos_profile_sensor_data)
        node.create_subscription(String, MONITOR_STATUS_TOPIC, self.on_monitor_status, 10)
        node.create_subscription(String, MONITOR_ALARM_TOPIC, self.on_monitor_alarm, 10)
        node.create_subscription(String, GUARD_EVENTS_TOPIC, self.on_guard_event, 100)
        node.create_subscription(String, POSE_ACTIVE_TOPIC, self.on_pose_active, 10)
        node.create_timer(TICK_S, self.on_tick)
        node.create_timer(STATE_PERIOD_S, self.publish_state)
        self.log.info(
            f'Policy gate: {", ".join(topics["policy"][a] for a in self.arms)} -> '
            f'{", ".join(topics["output"][a] for a in self.arms)}. '
            'A trial starts with the first policy target after a pause.')

    @staticmethod
    def now() -> float:
        import time
        return time.monotonic()

    def say(self, key: str, text: str, warning: bool = True, period: float = 1.0) -> None:
        now = self.now()
        if now - self.said.get(key, -math.inf) >= period:
            self.said[key] = now
            (self.log.warning if warning else self.log.info)(text)

    # ------------------------------------------------------------ inputs

    def on_state(self, arm: str, msg) -> None:
        values = _arm_joint_values(list(msg.name), list(msg.position))
        now = self.now()
        if values is not None:
            self.gate.update_joint_state(arm, values[0], values[1], now)
            still = self.still.get(arm)
            if still is not None and self.gate.current_pose[arm] is not None:
                still.sample(now, list(self.gate.current_pose[arm]))

    def on_image(self, camera: str) -> None:
        self.gate.update_image(camera, self.now())

    def on_monitor_status(self, msg) -> None:
        self.handle(self.gate.update_motor_status_json(msg.data, self.now()))

    def on_monitor_alarm(self, msg) -> None:
        self.handle(self.gate.on_motor_alarm(msg.data, self.now()))

    def on_guard_event(self, msg) -> None:
        if self.record is not None:
            self.record['guard_events'].append(msg.data)
        self.handle(self.gate.on_guard_event(msg.data, self.now()))

    def on_pose_active(self, msg) -> None:
        self.pose_until = self.now() + POSE_HOLD_OFF_S
        self.gate.forget_last_output()

    def on_policy(self, arm: str, msg) -> None:
        now = self.now()
        quiet = now - self.last_policy
        self.last_policy = now
        if self.record is not None and self.gate.stopped:
            self.record['late_messages'] += 1
        if not self.gate.active:
            if not self.begin(now, quiet):
                return
        if self.gate.stopped:
            return
        if len(msg.points) != 1:
            self.reject(f'{arm} 목표의 점이 {len(msg.points)}개입니다(1개여야 함).')
            self.pairer.clear()
            return
        bundle = (tuple(msg.joint_names), list(msg.points[0].positions), msg.points[0].time_from_start)
        if not self.paired:
            decision = self.gate.submit({arm: bundle[:2]}, now)
            self.emit(decision, ((arm, bundle[2]),))
            return
        if arm == 'left':
            self.pairer.left(bundle, now)
            return
        pair = self.pairer.right(bundle, now)
        if pair is None:
            return
        (lnames, lpos, ltime), (rnames, rpos, rtime) = pair
        decision = self.gate.submit_step((lnames, lpos), (rnames, rpos), now)
        self.emit(decision, (('left', ltime), ('right', rtime)))

    def emit(self, decision: StepDecision, times) -> None:
        """Sends an accepted step to every arm, or stops / counts the rejection."""
        if decision.stop_action is not None:
            self.handle(decision.stop_action)
            return
        if not decision.accepted:
            self.reject(decision.reason or '목표를 보내지 않음')
            return
        self.record['accepted'] += 1
        if 'start_from' not in self.record and self.gate.start_from:
            self.record['start_from'] = dict(self.gate.start_from)
            self.log.info(f'Trial {self.trial} starts from: ' + ', '.join(
                f'{a} arm {v["arm"]}, gripper {v["gripper"]} ({v["why"]})'
                for a, v in self.gate.start_from.items()))
        for arm_name, when in times:
            names, positions = decision.targets[arm_name]
            self.send(arm_name, names, positions, when)

    # ------------------------------------------------------------ trial

    def begin(self, now: float, quiet: float) -> bool:
        if self.blocked_reason is not None:
            self.say('blocked', f'정지가 확인되지 않아 정책 목표를 막고 있습니다: {self.blocked_reason}. '
                                '팔을 확인하고 ./omx stop 뒤 다시 시작하세요.')
            return False
        if now < self.pose_until:
            self.say('pose', './omx pose 가 팔을 옮기는 중이라 정책 목표를 보내지 않습니다.')
            return False
        if quiet < self.settings['idle_gap_s']:
            return False
        try:
            self.gate.start_trial(now)
        except RuntimeError as error:
            self.blocked_reason = str(error)
            return False
        self.pairer = StepPairer(self.settings['pair_window_s'])
        self.trial += 1
        self.stop_started = None
        self.still = {}
        self.record = {
            'trial': self.trial, 'start': self.wall(), 'accepted': 0, 'rejected': 0,
            'reject_reasons': {}, 'late_messages': 0, 'guard_events': [],
        }
        self.log.info(f'Trial {self.trial} started. Reading the present pose of '
                      f'{", ".join(self.arms)} again (start from the last output only near it, see resume).')
        return True

    def reject(self, reason: str) -> None:
        if self.record is not None:
            self.record['rejected'] += 1
            key = reason.split(':')[0]
            self.record['reject_reasons'][key] = self.record['reject_reasons'].get(key, 0) + 1
        what = '두 팔 모두' if self.paired else '팔로워에'
        self.say('reject', f'정책 목표를 {what} 보내지 않았습니다: {reason}')

    def send(self, arm: str, names: Sequence[str], positions: Sequence[float], when=None) -> None:
        from trajectory_msgs.msg import JointTrajectoryPoint

        msg = self.JointTrajectory()
        msg.joint_names = list(names)
        point = JointTrajectoryPoint(positions=[float(v) for v in positions])
        if when is not None:
            point.time_from_start = when
        msg.points = [point]
        self.out[arm].publish(msg)

    # ------------------------------------------------------------ stop

    def handle(self, action: StopAction | None) -> None:
        if action is None:
            return
        now = self.now()
        self.pairer.clear()
        self.stop_started = now
        self.log.error(f'STOP: {action.reason}. Holding the followers ({", ".join(self.arms)}) '
                       'and stopping the policy.')
        deadline = now + self.settings['stop_confirm_s']
        for arm in self.arms:
            target = action.hold_targets.get(arm)
            if target is None:
                self.gate.record_arm_stop_result(arm, False, '지금 자세를 몰라 자세 유지 궤적을 보내지 못함')
                continue
            self.send(arm, target[0], target[1])
            self.still[arm] = _ArmStill(self.settings['still_rad'], self.settings['still_s'], deadline)
        if self.record is not None:
            self.record.update(stop_reason=action.reason, dropped_steps=action.dropped_steps,
                               stop_time=self.wall())
        self.stop_code = action.command_code
        self.call_stop()

    def call_stop(self) -> None:
        """Send STOP once the service is seen; on_tick retries until stop_confirm_s."""
        if self.service_future is not None or self.stop_code is None:
            return
        if self.stop_client.service_is_ready():
            request = self.InferenceCommand.Request()
            request.command = self.stop_code
            self.service_future = self.stop_client.call_async(request)
            self.stop_code = None

    def on_tick(self) -> None:
        now = self.now()
        self.pairer.expire(now)
        if self.gate.active and not self.gate.stopped:
            self.handle(self.gate.check_stop(now))
            if self.gate.active and not self.gate.stopped and now - self.last_policy > self.settings['idle_gap_s']:
                self.finish('ended', now)
        if self.stop_started is None:
            return
        self.call_stop()
        if self.stop_code is not None and now - self.stop_started > self.settings['stop_confirm_s']:
            self.gate.record_stop_service_result(False, f'{INFERENCE_COMMAND_SERVICE} 서비스가 없음')
            self.stop_code = None
        if self.service_future is not None and self.service_future.done():
            try:
                response = self.service_future.result()
                self.gate.record_stop_service_result(bool(response.success), response.message)
            except Exception as error:  # noqa: BLE001
                self.gate.record_stop_service_result(False, str(error))
            self.service_future = None
        elif self.service_future is not None and now - self.stop_started > self.settings['stop_confirm_s']:
            self.gate.record_stop_service_result(False, '서비스 응답 없음')
            self.service_future = None
        for arm, still in self.still.items():
            still.check(now)
            if still.result is not None and self.gate.arm_stop_ok[arm] is None:
                self.gate.record_arm_stop_result(arm, *still.result)
        settled = (self.gate.stop_service_ok is not None
                   and all(self.gate.arm_stop_ok[a] is not None for a in self.arms))
        if not settled:
            return
        if self.gate.stop_confirmed():
            self.log.info(f'Stop confirmed in {now - self.stop_started:.2f} s: the policy stopped '
                          'and the followers hold their pose.')
        else:
            self.blocked_reason = ', '.join(self.gate.unconfirmed_reasons())
            self.log.error(f'Stop not confirmed: {self.blocked_reason}. Policy targets stay blocked. '
                           'Support the followers by hand and run ./omx stop.')
        if self.record is not None:
            self.record.update(
                confirm_s=round(now - self.stop_started, 3), stop_confirmed=self.gate.stop_confirmed(),
                stop_service=[self.gate.stop_service_ok, self.gate.stop_service_detail],
                arms={a: [self.gate.arm_stop_ok[a], self.gate.arm_stop_detail[a]] for a in self.arms})
        self.stop_started = None
        self.still = {}
        self.finish('stopped', now)

    def finish(self, result: str, now: float) -> None:
        if not self.gate.stopped:
            self.gate.end_trial()
        else:
            self.gate.active = False
        if self.record is None:
            return
        self.record.update(result=result, end=self.wall(), dropped_unpaired=dict(self.pairer.dropped))
        line = json.dumps(self.record, ensure_ascii=False)
        self.log.info(f'Trial {self.record["trial"]} {result}. TRIAL {line}')
        if self.record_path:
            try:
                with open(self.record_path, 'a', encoding='utf-8') as f:
                    f.write(line + '\n')
            except OSError as error:
                self.log.error(f'trial record not written: {error}')
        self.record = None

    @staticmethod
    def wall() -> str:
        import datetime
        return datetime.datetime.now().astimezone().isoformat(timespec='milliseconds')

    def publish_state(self) -> None:
        state = {
            'active': bool(self.gate.active and not self.gate.stopped),
            'stopping': self.stop_started is not None,
            'blocked': self.blocked_reason,
            'trial': self.trial,
            'pose_hold_off': self.now() < self.pose_until,
        }
        self.state_pub.publish(self.String(data=json.dumps(state, ensure_ascii=False)))


DEFAULT_SETS_FILE = os.path.join(os.path.dirname(DEFAULT_CONFIG), 'sets.yaml')


def gate_arms(set_name: str | None, sets_file: str = DEFAULT_SETS_FILE) -> tuple[tuple[str, ...], tuple[str, ...]]:
    """(arms, cameras) the gate guards: omx_dual without a set, else the set and the cameras of sets.yaml."""
    if set_name is None:
        return tuple(ARMS), tuple(CAMERAS)
    import yaml

    if not os.path.isfile(sets_file):
        raise ValueError(f'{sets_file} 이 없습니다.')
    with open(sets_file, encoding='utf-8') as f:
        try:
            data = yaml.safe_load(f) or {}
        except yaml.YAMLError as exc:
            raise ValueError(f'{os.path.basename(sets_file)} 을 읽지 못했습니다: {exc}') from exc
    sets = data.get('sets') if isinstance(data, Mapping) else None
    if not isinstance(sets, Mapping) or set_name not in sets:
        known = ', '.join(map(str, sets)) if isinstance(sets, Mapping) else '없음'
        raise ValueError(f'{os.path.basename(sets_file)} 에 세트 {set_name!r} 가 없습니다(세트: {known}).')
    cameras = data.get('cameras')
    if not isinstance(cameras, Mapping) or not cameras:
        raise ValueError(f'{os.path.basename(sets_file)} 에 카메라가 없어 관문이 영상 끊김을 볼 수 없습니다.')
    arms = _check_arms((set_name,))
    names = tuple(str(c) for c in cameras)
    gate_topics(arms, names)
    return arms, names


def main(argv: Sequence[str] | None = None) -> int:  # pragma: no cover - needs ROS
    import rclpy
    from rclpy.executors import ExternalShutdownException

    args_in = rclpy.utilities.remove_ros_args(sys.argv if argv is None else ['policy_gate', *argv])[1:]
    parser = argparse.ArgumentParser(description='OMX policy gate (SPEC-300 4.4): omx_dual, or one set with --set.')
    parser.add_argument('--config', default=DEFAULT_CONFIG, help='configs/dual_arm.yaml')
    parser.add_argument('--record', default=None, help='file the trial records are appended to (JSON lines)')
    parser.add_argument('--set', default=None,
                        help='guard one set of configs/sets.yaml (policy on /<set>/policy/joint_trajectory). '
                             'Without it: omx_dual left and right')
    parser.add_argument('--sets-file', default=DEFAULT_SETS_FILE, help='configs/sets.yaml (with --set)')
    args = parser.parse_args(args_in)
    try:
        arms, cameras = gate_arms(args.set, args.sets_file)
        config = load_config(args.config, arms)
    except ValueError as error:
        print(error, file=sys.stderr)
        return 2
    try:
        from interfaces.srv import InferenceCommand  # noqa: F401
    except ImportError:
        print('Cyclo Intelligence의 interfaces 패키지가 없어 관문을 시작할 수 없습니다. '
              'Cyclo 컨테이너에서 실행하세요.', file=sys.stderr)
        return 1
    rclpy.init(args=sys.argv if argv is None else None)
    node = rclpy.create_node('policy_gate')
    GateNode(node, config, args.record, arms, cameras)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
