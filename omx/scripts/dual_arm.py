#!/usr/bin/env python3
"""Pure logic for OMX dual-arm configuration, joint naming, 12-DOF ordering, and poses."""

from __future__ import annotations

import math
import os
from collections.abc import Iterable, Mapping, Sequence
from typing import Any

import yaml

ARMS: tuple[str, str] = ('left', 'right')
JOINTS: tuple[str, ...] = (
    'joint1',
    'joint2',
    'joint3',
    'joint4',
    'joint5',
    'gripper_joint_1',
)
CAMERAS: tuple[str, str] = ('top', 'side')
ROBOT_TYPE = 'omx_dual'
EVENTS_TOPIC = '/collision_guard/events'
ARM_GROUPS: dict[str, str] = {'left': 'arm_left', 'right': 'arm_right'}
DUAL_JOINTS: tuple[str, ...] = tuple(f'{arm}_{joint}' for arm in ARMS for joint in JOINTS)
REQUIRED_POSES: tuple[str, ...] = ('start', 'end', 'wait')

_ARM_SET = frozenset(ARMS)
_JOINT_SET = frozenset(JOINTS)
_CAMERA_SET = frozenset(CAMERAS)


def _finite_float(value: Any, label: str) -> float:
    """Convert value to a finite float, rejecting booleans and non-finite values."""
    if isinstance(value, bool) or value is None:
        raise ValueError(f'{label} 값이 유한한 숫자가 아닙니다: {value!r}')
    try:
        num = float(value)
    except (TypeError, ValueError) as exc:
        raise ValueError(f'{label} 값이 유한한 숫자가 아닙니다: {value!r}') from exc
    if not math.isfinite(num):
        raise ValueError(f'{label} 값이 유한한 숫자가 아닙니다: {value!r}')
    return num


def _check_arm(arm: str) -> str:
    if not isinstance(arm, str) or arm not in _ARM_SET:
        raise ValueError(f'알 수 없는 팔 이름입니다: {arm!r} (허용: left, right)')
    return arm


def validate_dual_sets(sets: Iterable[str]) -> tuple[str, str]:
    """Validate that sets contains exactly left and right, returning ('left', 'right')."""
    if isinstance(sets, (str, bytes)) or not isinstance(sets, Iterable):
        raise ValueError(f'양팔 세트 목록이 올바르지 않습니다: {sets!r}')
    items = list(sets)
    shown = ', '.join(repr(item) for item in items) if items else '없음'
    if len(items) != len(ARMS) or len(set(items)) != len(ARMS) or set(items) != _ARM_SET:
        raise ValueError(
            f'양팔 파이프라인은 세트 이름이 정확히 left, right여야 합니다. 입력: [{shown}]'
        )
    return ARMS


def prefixed_joints(arm: str) -> tuple[str, ...]:
    """Return the 6 arm-prefixed joint names in canonical order."""
    _check_arm(arm)
    return tuple(f'{arm}_{joint}' for joint in JOINTS)


def prefix_joint(arm: str, joint: str) -> str:
    """Attach an arm prefix to a canonical joint name."""
    _check_arm(arm)
    if joint not in _JOINT_SET:
        raise ValueError(f'알 수 없는 관절 이름입니다: {joint!r}')
    return f'{arm}_{joint}'


def strip_joint(name: str, expected_arm: str | None = None) -> tuple[str, str]:
    """Split '<arm>_<joint>' into (arm, joint) after validating both parts."""
    if not isinstance(name, str) or '_' not in name:
        raise ValueError(f'팔 접두어가 없는 관절 이름입니다: {name!r}')
    arm, joint = name.split('_', 1)
    if arm not in _ARM_SET:
        raise ValueError(f'알 수 없는 팔 접두어입니다: {name!r}')
    if expected_arm is not None:
        _check_arm(expected_arm)
        if arm != expected_arm:
            raise ValueError(f'{expected_arm} 팔 관절이 아닙니다: {name!r}')
    if joint not in _JOINT_SET:
        raise ValueError(f'알 수 없는 관절 이름입니다: {name!r}')
    return arm, joint


def _validate_topic_map(topics: Mapping[str, str] | None, default_fn, label: str) -> dict[str, str]:
    if topics is None:
        return {arm: default_fn(arm) for arm in ARMS}
    if not isinstance(topics, Mapping):
        raise ValueError(f'{label} 토픽 매핑이 올바르지 않습니다: {topics!r}')
    if set(topics.keys()) != _ARM_SET:
        raise ValueError(f'{label} 토픽 키는 정확히 left, right여야 합니다: {list(topics.keys())!r}')
    resolved: dict[str, str] = {}
    for arm in ARMS:
        topic = topics[arm]
        if not isinstance(topic, str) or not topic.strip():
            raise ValueError(f'{arm} {label} 토픽이 비어 있습니다: {topic!r}')
        resolved[arm] = topic.strip()
    return resolved


def cyclo_dual_config(
    sets: Iterable[str],
    cameras: Iterable[str] | Mapping[str, Any] | None = None,
    *,
    state_topics: Mapping[str, str] | None = None,
    action_topics: Mapping[str, str] | None = None,
    urdf_path: str = 'urdf/omx_f.urdf',
    extra_topics: Sequence[str] | None = None,
) -> dict[str, Any]:
    """Build the Cyclo orchestrator configuration dictionary for omx_dual."""
    ordered_arms = validate_dual_sets(sets)

    if cameras is None:
        cam_list = list(CAMERAS)
    elif isinstance(cameras, Mapping):
        cam_list = list(cameras.keys())
    elif isinstance(cameras, (str, bytes)) or not isinstance(cameras, Iterable):
        raise ValueError(f'카메라 목록이 올바르지 않습니다: {cameras!r}')
    else:
        cam_list = list(cameras)

    if not cam_list:
        ordered_cameras = CAMERAS
    else:
        if len(cam_list) != len(CAMERAS) or len(set(cam_list)) != len(CAMERAS) or set(cam_list) != _CAMERA_SET:
            shown = ', '.join(repr(c) for c in cam_list)
            raise ValueError(f'양팔 설정의 카메라는 정확히 top, side여야 합니다. 입력: [{shown}]')
        ordered_cameras = CAMERAS

    resolved_state = _validate_topic_map(state_topics, lambda a: f'/{a}/joint_states', '상태')
    resolved_action = _validate_topic_map(action_topics, lambda a: f'/{a}/leader/joint_trajectory', '행동')

    if not isinstance(urdf_path, str) or not urdf_path.strip():
        raise ValueError(f'urdf_path가 비어 있습니다: {urdf_path!r}')

    if extra_topics is None:
        extras = ['/tf', EVENTS_TOPIC]
    elif isinstance(extra_topics, (str, bytes)) or not isinstance(extra_topics, Sequence):
        raise ValueError(f'extra_topics는 문자열 시퀀스여야 합니다: {extra_topics!r}')
    else:
        extras = [str(topic) for topic in extra_topics]

    images = {
        cam: {
            'topic': f'/{cam}/image_raw/compressed',
            'msg_type': 'sensor_msgs/msg/CompressedImage',
        }
        for cam in ordered_cameras
    }
    state = {
        ARM_GROUPS[arm]: {
            'topic': resolved_state[arm],
            'msg_type': 'sensor_msgs/msg/JointState',
            'joint_names': list(prefixed_joints(arm)),
        }
        for arm in ordered_arms
    }
    action = {
        ARM_GROUPS[arm]: {
            'topic': resolved_action[arm],
            'msg_type': 'trajectory_msgs/msg/JointTrajectory',
            'joint_names': list(prefixed_joints(arm)),
        }
        for arm in ordered_arms
    }

    return {
        'orchestrator': {
            'ros__parameters': {
                ROBOT_TYPE: {
                    'robot_name': 'OMX Dual',
                    'urdf_path': urdf_path.strip(),
                    'observation': {
                        'images': images,
                        'state': state,
                    },
                    'action': action,
                    'recording': {
                        'extra_topics': extras,
                    },
                },
            },
        },
    }


def order_arm_values(
    names: Sequence[str],
    positions: Sequence[Any],
    arm: str | None = None,
) -> list[float]:
    """Select and order 6 finite joint values for one arm into canonical JOINTS order."""
    if arm is not None:
        _check_arm(arm)
    if isinstance(names, (str, bytes)) or not isinstance(names, Sequence):
        raise ValueError(f'관절 이름 목록이 올바르지 않습니다: {names!r}')
    if isinstance(positions, (str, bytes)) or not isinstance(positions, Sequence):
        raise ValueError(f'관절 값 목록이 올바르지 않습니다: {positions!r}')
    if len(names) != len(positions):
        raise ValueError(f'관절 이름 수({len(names)})와 값 수({len(positions)})가 다릅니다.')
    if not names:
        raise ValueError('관절 이름이 비어 있습니다.')

    seen_raw: set[str] = set()
    by_joint: dict[str, float] = {}
    saw_prefixed: bool | None = None

    for raw_name, raw_pos in zip(names, positions):
        if not isinstance(raw_name, str) or not raw_name:
            raise ValueError(f'잘못된 관절 이름입니다: {raw_name!r}')
        if raw_name in seen_raw:
            raise ValueError(f'중복된 관절 이름입니다: {raw_name}')
        seen_raw.add(raw_name)

        if raw_name in _JOINT_SET:
            is_prefixed = False
            canonical = raw_name
        elif arm is not None:
            is_prefixed = True
            _, canonical = strip_joint(raw_name, expected_arm=arm)
        else:
            raise ValueError(f'알 수 없는 관절 이름입니다: {raw_name!r}')

        if saw_prefixed is None:
            saw_prefixed = is_prefixed
        elif saw_prefixed != is_prefixed:
            raise ValueError(f'접두어가 있는 이름과 없는 이름이 섞여 있습니다: {list(names)!r}')

        if canonical in by_joint:
            raise ValueError(f'중복된 관절 이름입니다: {raw_name}')

        by_joint[canonical] = _finite_float(raw_pos, raw_name)

    missing = [joint for joint in JOINTS if joint not in by_joint]
    if missing:
        raise ValueError(f'빠진 관절이 있습니다: {", ".join(missing)}')

    return [by_joint[joint] for joint in JOINTS]


def rename_arm_joints(
    arm: str,
    names: Sequence[str],
    positions: Sequence[Any],
    *,
    to_prefixed: bool,
) -> tuple[tuple[str, ...], list[float]]:
    """Order one arm's joint values and return them with prefixed or unprefixed names."""
    ordered = order_arm_values(names, positions, arm=arm)
    target_names = prefixed_joints(arm) if to_prefixed else JOINTS
    return target_names, ordered


def pack_dual_values(names: Sequence[str], positions: Sequence[Any]) -> list[float]:
    """Order 12 arm-prefixed joint values into [left(6), right(6)] canonical order."""
    if isinstance(names, (str, bytes)) or not isinstance(names, Sequence):
        raise ValueError(f'관절 이름 목록이 올바르지 않습니다: {names!r}')
    if isinstance(positions, (str, bytes)) or not isinstance(positions, Sequence):
        raise ValueError(f'관절 값 목록이 올바르지 않습니다: {positions!r}')
    if len(names) != len(positions):
        raise ValueError(f'관절 이름 수({len(names)})와 값 수({len(positions)})가 다릅니다.')

    by_dual: dict[str, float] = {}
    for raw_name, raw_pos in zip(names, positions):
        arm, joint = strip_joint(raw_name)
        key = f'{arm}_{joint}'
        if key in by_dual:
            raise ValueError(f'중복된 관절 이름입니다: {raw_name}')
        by_dual[key] = _finite_float(raw_pos, raw_name)

    missing = [name for name in DUAL_JOINTS if name not in by_dual]
    if missing:
        raise ValueError(f'빠진 관절이 있습니다: {", ".join(missing)}')

    return [by_dual[name] for name in DUAL_JOINTS]


def pack_dual_arms(
    left: tuple[Sequence[str], Sequence[Any]],
    right: tuple[Sequence[str], Sequence[Any]],
) -> list[float]:
    """Combine separate left and right (names, positions) pairs into 12 ordered floats."""
    if not isinstance(left, tuple) or len(left) != 2 or not isinstance(right, tuple) or len(right) != 2:
        raise ValueError('왼팔과 오른팔 입력은 각각 (관절 이름 목록, 값 목록) 쌍이어야 합니다.')
    left_vals = order_arm_values(left[0], left[1], arm='left')
    right_vals = order_arm_values(right[0], right[1], arm='right')
    return left_vals + right_vals


def unpack_dual_values(
    values: Sequence[Any],
    *,
    prefixed: bool = False,
) -> dict[str, tuple[tuple[str, ...], list[float]]]:
    """Split a 12-element [left(6), right(6)] vector into per-arm (names, values)."""
    if isinstance(values, (str, bytes)) or not isinstance(values, Sequence):
        raise ValueError(f'12차원 관절 값 시퀀스가 필요합니다: {values!r}')
    if len(values) != len(DUAL_JOINTS):
        raise ValueError(f'관절 값은 12개여야 합니다. 입력 개수: {len(values)}')
    ordered = [_finite_float(v, DUAL_JOINTS[idx]) for idx, v in enumerate(values)]
    return {
        'left': (prefixed_joints('left') if prefixed else JOINTS, ordered[:len(JOINTS)]),
        'right': (prefixed_joints('right') if prefixed else JOINTS, ordered[len(JOINTS):]),
    }


def _validate_pose_entry(pose_name: str, entry: Any) -> dict[str, list[float]]:
    if not isinstance(entry, Mapping):
        raise ValueError(f'자세 {pose_name!r} 항목은 매핑이어야 합니다.')
    unknown_arms = [k for k in entry.keys() if k not in _ARM_SET]
    if unknown_arms:
        raise ValueError(f'자세 {pose_name!r}에 알 수 없는 팔 키가 있습니다: {", ".join(map(str, unknown_arms))}')
    missing_arms = [arm for arm in ARMS if arm not in entry]
    if missing_arms:
        raise ValueError(f'자세 {pose_name!r}에 팔 값이 빠졌습니다: {", ".join(missing_arms)}')

    parsed: dict[str, list[float]] = {}
    for arm in ARMS:
        raw_vals = entry[arm]
        if isinstance(raw_vals, (str, bytes)) or not isinstance(raw_vals, Sequence):
            raise ValueError(f'자세 {pose_name!r}의 {arm} 값은 6개 목록이어야 합니다.')
        if len(raw_vals) != len(JOINTS):
            raise ValueError(
                f'자세 {pose_name!r}의 {arm} 관절 값이 {len(raw_vals)}개입니다(6개 필요).'
            )
        parsed[arm] = [
            _finite_float(val, f'{pose_name}.{arm}.{JOINTS[idx]}')
            for idx, val in enumerate(raw_vals)
        ]
    return parsed


def parse_poses(data: Any, *, require_standard: bool = True) -> dict[str, dict[str, list[float]]]:
    """Validate and normalize parsed YAML data for configs/poses.yaml (degrees)."""
    if not isinstance(data, Mapping):
        raise ValueError('자세 파일 최상위는 매핑이어야 합니다.')
    extra_top = [k for k in data.keys() if k != 'poses']
    if extra_top:
        raise ValueError(f'자세 파일에 알 수 없는 최상위 키가 있습니다: {", ".join(map(str, extra_top))}')
    poses_raw = data.get('poses')
    if not isinstance(poses_raw, Mapping) or not poses_raw:
        raise ValueError('자세 파일에 poses 항목이 비어 있거나 없습니다.')

    if require_standard:
        missing = [name for name in REQUIRED_POSES if name not in poses_raw]
        if missing:
            raise ValueError(f'필수 자세가 빠졌습니다: {", ".join(missing)}')

    result: dict[str, dict[str, list[float]]] = {}
    for pose_name, entry in poses_raw.items():
        if not isinstance(pose_name, str) or not pose_name.strip():
            raise ValueError(f'자세 이름이 올바르지 않습니다: {pose_name!r}')
        result[pose_name] = _validate_pose_entry(pose_name, entry)
    return result


def load_poses(path: str, *, require_standard: bool = True) -> dict[str, dict[str, list[float]]]:
    """Load and validate configs/poses.yaml from disk without filling missing values."""
    if not os.path.isfile(path):
        raise ValueError(f'자세 파일을 찾을 수 없습니다: {path}')
    with open(path, encoding='utf-8') as f:
        try:
            data = yaml.safe_load(f)
        except yaml.YAMLError as exc:
            raise ValueError(f'자세 YAML을 읽지 못했습니다: {exc}') from exc
    if data is None:
        raise ValueError(f'자세 파일이 비어 있습니다: {path}')
    return parse_poses(data, require_standard=require_standard)


def pose_to_radians(pose: Mapping[str, Sequence[float]]) -> dict[str, list[float]]:
    """Convert one validated pose (degrees) to radians for left and right."""
    checked = _validate_pose_entry('pose', pose)
    return {
        arm: [math.radians(val) for val in checked[arm]]
        for arm in ARMS
    }


def get_pose(
    poses: Mapping[str, Mapping[str, Sequence[float]]],
    name: str,
    *,
    radians: bool = False,
) -> dict[str, list[float]]:
    """Return a named pose in degrees or radians, failing if the pose does not exist."""
    if not isinstance(poses, Mapping) or name not in poses:
        raise ValueError(f'자세를 찾을 수 없습니다: {name}')
    checked = _validate_pose_entry(name, poses[name])
    return pose_to_radians(checked) if radians else checked
