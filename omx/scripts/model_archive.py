#!/usr/bin/env python3
"""Record and validate per-round OMX model archives under <data_dir>/models/<round>/.

Two dataset layouts are accepted, told apart by the observation.state size:
- omx_dual: 12 joints (DUAL_JOINTS order), cameras exactly top, side in that order.
- one arm (omx_<set>): 6 joints, joint1..gripper_joint_1 (or <set>_joint1.. when the
  dataset robot_type is omx_<set>), cameras = the cameras of configs/sets.yaml (any order).
"""

from __future__ import annotations

import argparse
import json
import math
import os
import re
import shutil
import sys
import tempfile
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import yaml

try:
    from camera import PIXEL_FORMATS, UNDECIDED, UNSUPPORTED
    from dual_arm import CAMERAS, DUAL_JOINTS, JOINTS
except ImportError:  # pragma: no cover - package import fallback
    from scripts.camera import PIXEL_FORMATS, UNDECIDED, UNSUPPORTED
    from scripts.dual_arm import CAMERAS, DUAL_JOINTS, JOINTS

MANIFEST_NAME = 'manifest.yaml'
# T1, T2: omx_dual towel folding. ICE: one arm, ice into the cup (learning/omx_lerobot.py TASKS).
TASKS: tuple[str, ...] = ('T1', 'T2', 'ICE')
SINGLE_ARM_TASKS: frozenset[str] = frozenset(('ICE',))
DUAL_ROBOT_TYPE = 'omx_dual'
REQUIRED_MANIFEST_KEYS: tuple[str, ...] = (
    'model',
    'round',
    'task',
    'task_def_ver',
    'model_dir',
    'dataset_info',
    'normalization_stats',
    'state_joints',
    'action_joints',
    'images',
    'versions',
    'cameras',
    'episodes',
    'training',
)
REQUIRED_VERSION_KEYS: tuple[str, ...] = (
    'repo_commit',
    'cyclo_commit',
    'lerobot_commit',
    'robot_image',
)
REQUIRED_STATS_FEATURES: tuple[str, ...] = ('observation.state', 'action')
REQUIRED_STATS_METRICS: tuple[str, ...] = ('mean', 'std', 'min', 'max')
REQUIRED_CAMERA_KEYS: tuple[str, ...] = ('format', 'width', 'height', 'fps', 'controls')
ALLOWED_SETS_CAMERA_KEYS: frozenset[str] = frozenset(('device', *REQUIRED_CAMERA_KEYS))
REQUIRED_TRAINING_KEYS: tuple[str, ...] = ('chunk_size', 'batch_size', 'steps')
ALLOWED_TRAINING_KEYS: frozenset[str] = frozenset((*REQUIRED_TRAINING_KEYS, 'policy_type'))
REQUIRED_IMAGE_KEYS: tuple[str, ...] = ('name', 'feature_key', 'height', 'width', 'channels')
REQUIRED_EPISODE_KEYS: tuple[str, ...] = ('dataset_name', 'train', 'val')

_CHANNEL_AXIS_NAMES = frozenset(('channels', 'channel', 'rgb'))
_DRIVE_PATH_RE = re.compile(r'^[A-Za-z]:')


@dataclass(frozen=True)
class ArchiveLayout:
    """What a dataset of one robot type holds: accepted joint name lists and camera order."""

    robot_type: str
    # Accepted state/action name lists. The first is the canonical one used in messages.
    accepted_joints: tuple[tuple[str, ...], ...]
    # omx_dual: exactly these cameras in this order. One arm: None, the cameras come from sets.yaml.
    cameras: tuple[str, ...] | None

    @property
    def dim(self) -> int:
        return len(self.accepted_joints[0])

    @property
    def single(self) -> bool:
        return self.cameras is None


DUAL_LAYOUT = ArchiveLayout(DUAL_ROBOT_TYPE, (tuple(DUAL_JOINTS),), tuple(CAMERAS))


def single_arm_layout(robot_type: str = '') -> ArchiveLayout:
    """One-arm layout. With robot_type omx_<set>, <set>_joint1.. names are accepted too."""
    accepted = [tuple(JOINTS)]
    set_name = robot_type[len('omx_'):] if robot_type.startswith('omx_') else ''
    if set_name and set_name != 'dual':
        accepted.append(tuple(f'{set_name}_{j}' for j in JOINTS))
    return ArchiveLayout(robot_type or 'omx_<set>', tuple(accepted), None)


def layout_for(joint_count: int, robot_type: str = '') -> ArchiveLayout:
    """6 joints (and not omx_dual): one arm. Anything else is checked as omx_dual, as before."""
    if joint_count == len(JOINTS) and robot_type != DUAL_ROBOT_TYPE:
        return single_arm_layout(robot_type)
    return DUAL_LAYOUT


def _task_layout_error(task: Any, layout: ArchiveLayout) -> str | None:
    if task not in TASKS:
        return None
    if (task in SINGLE_ARM_TASKS) != layout.single:
        kind = '한 팔' if task in SINGLE_ARM_TASKS else '양팔'
        return f'과제 {task}는 {kind} 과제인데 데이터셋은 {layout.robot_type}({layout.dim}관절)입니다'
    return None


@dataclass(frozen=True)
class ArchiveError:
    """Single validation diagnostic for a model round folder."""

    round_label: str
    field: str
    reason: str

    def format(self) -> str:
        return f'{self.round_label}: {self.field}: {self.reason}'


def _is_pos_int(value: Any) -> bool:
    return isinstance(value, int) and not isinstance(value, bool) and value >= 1


def _is_nonneg_int(value: Any) -> bool:
    return isinstance(value, int) and not isinstance(value, bool) and value >= 0


def _is_finite_number(value: Any) -> bool:
    return (
        isinstance(value, (int, float))
        and not isinstance(value, bool)
        and math.isfinite(float(value))
    )


def _is_nonempty_str(value: Any) -> bool:
    return isinstance(value, str) and bool(value.strip())


def _is_undecided_or_placeholder(value: Any) -> bool:
    if value in UNDECIDED:
        return True
    if not isinstance(value, str):
        return False
    stripped = value.strip()
    return (
        stripped == ''
        or stripped == '미정'
        or (stripped.startswith('<') and stripped.endswith('>'))
    )


def _require_decided_str(value: Any, label: str) -> str:
    if not _is_nonempty_str(value) or _is_undecided_or_placeholder(value):
        raise ValueError(f'{label} 값이 비어 있거나 미정입니다: {value!r}')
    return value.strip()


def _contains_dev_path(value: Any) -> bool:
    if isinstance(value, str):
        return '/dev/' in value
    if isinstance(value, Mapping):
        return any(_contains_dev_path(k) or _contains_dev_path(v) for k, v in value.items())
    if isinstance(value, (list, tuple)):
        return any(_contains_dev_path(item) for item in value)
    return False


def _validate_rel_path(value: Any, round_dir: Path) -> tuple[Path | None, str | None]:
    """Validate a relative path staying inside round_dir."""
    if not _is_nonempty_str(value):
        return None, '비어 있지 않은 상대 경로 문자열이어야 합니다'
    text = value.strip()
    if text.startswith(('/', '~', '\\')) or _DRIVE_PATH_RE.match(text):
        return None, '절대 경로·홈 경로·드라이브 경로는 허용되지 않습니다'
    if '\\' in text:
        return None, '경로 구분자는 /만 사용해야 합니다'
    if '://' in text or '/dev/' in text:
        return None, 'URL이나 장치 경로는 허용되지 않습니다'
    parts = [part for part in text.split('/') if part]
    if not parts or any(part in ('.', '..') for part in parts):
        return None, '상위 디렉터리(..) 또는 . 이동은 허용되지 않습니다'

    round_root = round_dir.resolve()
    target = (round_dir / text).resolve()
    if target != round_root and round_root not in target.parents:
        return None, '라운드 폴더 밖을 가리키는 경로는 허용되지 않습니다'
    return target, None


def _validate_episode_list(values: Any, label: str, total_episodes: int | None = None) -> list[int]:
    if isinstance(values, (str, bytes)) or not isinstance(values, Sequence):
        raise ValueError(f'{label}은 정수 목록이어야 합니다: {values!r}')
    if not values:
        raise ValueError(f'{label}이 비어 있습니다.')
    seen: set[int] = set()
    result: list[int] = []
    for item in values:
        if not _is_nonneg_int(item):
            raise ValueError(f'{label}에 0 이상 정수가 아닌 값이 있습니다: {item!r}')
        if item in seen:
            raise ValueError(f'{label}에 중복된 에피소드 번호가 있습니다: {item}')
        if total_episodes is not None and item >= total_episodes:
            raise ValueError(
                f'{label}의 에피소드 번호 {item}이 데이터셋 총 에피소드 수({total_episodes}) 이상입니다.'
            )
        seen.add(item)
        result.append(item)
    return result


def parse_episode_spec(spec: str) -> list[int]:
    """Parse comma-separated non-negative integers and inclusive ranges (e.g. '0-3,5')."""
    if not isinstance(spec, str) or not spec.strip():
        raise ValueError('에피소드 목록 문자열이 비어 있습니다.')
    result: list[int] = []
    seen: set[int] = set()
    for raw_token in spec.split(','):
        token = raw_token.strip()
        if not token:
            raise ValueError(f'에피소드 목록에 빈 항목이 있습니다: {spec!r}')
        if '-' in token:
            parts = token.split('-')
            if len(parts) != 2 or not parts[0].isdigit() or not parts[1].isdigit():
                raise ValueError(f'잘못된 에피소드 범위입니다: {token!r}')
            start, end = int(parts[0]), int(parts[1])
            if start > end:
                raise ValueError(f'에피소드 범위 시작이 끝보다 큽니다: {token!r}')
            items = range(start, end + 1)
        else:
            if not token.isdigit():
                raise ValueError(f'에피소드 번호는 0 이상 정수여야 합니다: {token!r}')
            items = (int(token),)
        for idx in items:
            if idx in seen:
                raise ValueError(f'중복된 에피소드 번호가 있습니다: {idx}')
            seen.add(idx)
            result.append(idx)
    return result


def _load_json_dict(path: Path, label: str) -> dict[str, Any]:
    if not path.is_file():
        raise ValueError(f'{label} 파일을 찾을 수 없습니다: {path}')
    try:
        data = json.loads(path.read_text(encoding='utf-8'))
    except (OSError, UnicodeDecodeError, json.JSONDecodeError) as exc:
        raise ValueError(f'{label} JSON을 읽지 못했습니다 ({exc})') from exc
    if not isinstance(data, dict):
        raise ValueError(f'{label} 최상위는 JSON 객체여야 합니다.')
    return data


def _extract_image_dimensions(feature_key: str, feature: Mapping[str, Any]) -> tuple[int, int, int]:
    """Extract (height, width, channels) from feature shape/names and optional info block."""
    shape_dims: tuple[int, int, int] | None = None
    raw_shape = feature.get('shape')
    raw_names = feature.get('names')
    if raw_shape is not None or raw_names is not None:
        if (
            not isinstance(raw_shape, list)
            or len(raw_shape) != 3
            or not all(_is_pos_int(dim) for dim in raw_shape)
        ):
            raise ValueError(f'{feature_key}의 shape는 양의 정수 3개여야 합니다: {raw_shape!r}')
        if isinstance(raw_names, list) and len(raw_names) == 3 and all(isinstance(n, str) for n in raw_names):
            axis_map: dict[str, int] = {}
            for axis_name, dim in zip(raw_names, raw_shape):
                norm = axis_name.strip().lower()
                canonical = 'channels' if norm in _CHANNEL_AXIS_NAMES else norm
                if canonical not in ('channels', 'height', 'width') or canonical in axis_map:
                    raise ValueError(
                        f'{feature_key}의 names 축 이름이 올바르지 않습니다: {raw_names!r}'
                    )
                axis_map[canonical] = int(dim)
            shape_dims = (axis_map['height'], axis_map['width'], axis_map['channels'])
        elif raw_names is not None:
            raise ValueError(f'{feature_key}의 names 형식이 올바르지 않습니다: {raw_names!r}')

    info_dims: tuple[int, int, int] | None = None
    raw_info = feature.get('info')
    if raw_info is not None:
        if not isinstance(raw_info, Mapping):
            raise ValueError(f'{feature_key}의 info는 객체여야 합니다.')
        video_keys = ('video.height', 'video.width', 'video.channels')
        if any(k in raw_info for k in video_keys):
            if not all(k in raw_info for k in video_keys):
                raise ValueError(f'{feature_key}의 info에 height/width/channels 중 일부가 빠졌습니다.')
            h_val = raw_info['video.height']
            w_val = raw_info['video.width']
            c_val = raw_info['video.channels']
            if not (_is_pos_int(h_val) and _is_pos_int(w_val) and _is_pos_int(c_val)):
                raise ValueError(f'{feature_key}의 info 영상 크기가 양의 정수가 아닙니다.')
            info_dims = (int(h_val), int(w_val), int(c_val))

    if shape_dims is not None and info_dims is not None and shape_dims != info_dims:
        raise ValueError(
            f'{feature_key}의 shape 크기{shape_dims}와 info 크기{info_dims}가 다릅니다.'
        )
    resolved = shape_dims if shape_dims is not None else info_dims
    if resolved is None:
        raise ValueError(f'{feature_key}에서 높이·너비·채널 축을 판별할 수 없습니다.')
    return resolved


def parse_dataset_info(
    info_path: Path,
) -> tuple[list[str], list[str], list[dict[str, Any]], int | None]:
    """Parse meta/info.json: omx_dual 12 joints + (top, side), or one arm 6 joints (see module doc)."""
    return parse_dataset_info_layout(info_path)[:4]


def parse_dataset_info_layout(
    info_path: Path,
) -> tuple[list[str], list[str], list[dict[str, Any]], int | None, ArchiveLayout]:
    """parse_dataset_info and the layout it was checked against."""
    data = _load_json_dict(info_path, 'dataset info.json')
    features = data.get('features')
    if not isinstance(features, dict):
        raise ValueError('info.json에 features 객체가 없습니다.')

    state_feat = features.get('observation.state')
    state_names = state_feat.get('names') if isinstance(state_feat, dict) else None
    layout = layout_for(len(state_names) if isinstance(state_names, list) else 0,
                        str(data.get('robot_type') or ''))
    expected_joints = list(layout.accepted_joints[0])
    accepted = [list(a) for a in layout.accepted_joints]
    extracted_joints: dict[str, list[str]] = {}
    for key in REQUIRED_STATS_FEATURES:
        feat = features.get(key)
        if not isinstance(feat, dict):
            raise ValueError(f'info.json에 {key} 항목이 없습니다.')
        names = feat.get('names')
        if not isinstance(names, list) or not all(isinstance(n, str) for n in names):
            raise ValueError(f'info.json의 {key}.names가 문자열 목록이 아닙니다.')
        shape = feat.get('shape')
        if shape is not None:
            if not isinstance(shape, list) or len(shape) != 1 or not _is_pos_int(shape[0]) or shape[0] != len(expected_joints):
                raise ValueError(f'info.json의 {key}.shape는 [{len(expected_joints)}]여야 합니다: {shape!r}')
        if names not in accepted:
            if layout.single:
                raise ValueError(f'info.json의 {key}.names가 한 팔 6개 관절 순서({expected_joints})와 다릅니다: {names!r}')
            raise ValueError(
                f'info.json의 {key}.names가 SPEC-300 3절 12개 관절 순서와 다릅니다: {names!r}'
            )
        extracted_joints[key] = list(names)

    images: list[dict[str, Any]] = []
    seen_cams: list[str] = []
    for key, feat in features.items():
        if key.startswith('observation.images.rgb.'):
            cam_name = key[len('observation.images.rgb.'):]
        elif key.startswith('observation.images.'):
            cam_name = key[len('observation.images.'):]
        else:
            continue
        if not cam_name or '.' in cam_name:
            raise ValueError(f'알 수 없는 영상 feature 키입니다: {key}')
        if cam_name in seen_cams:
            raise ValueError(f'중복된 카메라 영상 feature가 있습니다: {cam_name}')
        if not isinstance(feat, dict):
            raise ValueError(f'info.json의 {key} 항목이 객체가 아닙니다.')
        height, width, channels = _extract_image_dimensions(key, feat)
        seen_cams.append(cam_name)
        images.append(
            {
                'name': cam_name,
                'feature_key': key,
                'height': height,
                'width': width,
                'channels': channels,
            }
        )

    if layout.single:
        if not seen_cams:
            raise ValueError('info.json에 카메라 영상이 없습니다.')
    elif seen_cams != list(CAMERAS):
        raise ValueError(
            f'info.json의 영상 순서가 SPEC-300 3절과 다릅니다: 기대 {list(CAMERAS)}, 실제 {seen_cams}'
        )

    total_episodes: int | None = None
    if 'total_episodes' in data and data['total_episodes'] is not None:
        raw_total = data['total_episodes']
        if not _is_nonneg_int(raw_total):
            raise ValueError(f'info.json의 total_episodes는 0 이상 정수여야 합니다: {raw_total!r}')
        total_episodes = int(raw_total)

    return extracted_joints['observation.state'], extracted_joints['action'], images, total_episodes, layout


def validate_stats_file(stats_path: Path, expected_dim: int = 12) -> list[tuple[str, str]]:
    """Validate meta/stats.json for observation.state and action with expected_dim."""
    try:
        data = _load_json_dict(stats_path, 'normalization_stats')
    except ValueError as exc:
        return [('normalization_stats', str(exc))]

    errors: list[tuple[str, str]] = []
    for feature_key in REQUIRED_STATS_FEATURES:
        feat_stats = data.get(feature_key)
        if not isinstance(feat_stats, dict):
            errors.append((f'normalization_stats.{feature_key}', '항목이 없거나 객체가 아닙니다'))
            continue

        parsed_metrics: dict[str, list[float]] = {}
        for metric in REQUIRED_STATS_METRICS:
            values = feat_stats.get(metric)
            if not isinstance(values, list) or len(values) != expected_dim:
                errors.append(
                    (
                        f'normalization_stats.{feature_key}.{metric}',
                        f'길이 {expected_dim}의 숫자 목록이어야 합니다',
                    )
                )
                continue
            bad_idx = [i for i, v in enumerate(values) if not _is_finite_number(v)]
            if bad_idx:
                errors.append(
                    (
                        f'normalization_stats.{feature_key}.{metric}',
                        f'유한한 숫자가 아닌 요소가 있습니다 (인덱스 {bad_idx})',
                    )
                )
                continue
            nums = [float(v) for v in values]
            if metric == 'std' and any(v < 0.0 for v in nums):
                errors.append(
                    (
                        f'normalization_stats.{feature_key}.std',
                        '표준편차는 0 이상이어야 합니다',
                    )
                )
                continue
            parsed_metrics[metric] = nums

        if 'min' in parsed_metrics and 'max' in parsed_metrics:
            bad_range = [
                i
                for i, (lo, hi) in enumerate(zip(parsed_metrics['min'], parsed_metrics['max']))
                if lo > hi
            ]
            if bad_range:
                errors.append(
                    (
                        f'normalization_stats.{feature_key}',
                        f'min이 max보다 큽니다 (인덱스 {bad_range})',
                    )
                )

    return errors


def _validate_camera_entry(
    cam_name: str,
    entry: Any,
    *,
    allow_device: bool,
) -> dict[str, Any]:
    if not isinstance(entry, Mapping):
        raise ValueError(f'카메라 {cam_name} 설정은 매핑이어야 합니다.')

    allowed_keys = ALLOWED_SETS_CAMERA_KEYS if allow_device else frozenset(REQUIRED_CAMERA_KEYS)
    if not allow_device and 'device' in entry:
        raise ValueError(f'카메라 {cam_name}에 장치 경로(device)를 넣을 수 없습니다.')
    unknown = [k for k in entry.keys() if k not in allowed_keys]
    if unknown:
        raise ValueError(f'카메라 {cam_name}에 정의되지 않은 키가 있습니다: {", ".join(map(str, unknown))}')
    missing = [k for k in REQUIRED_CAMERA_KEYS if k not in entry]
    if missing:
        raise ValueError(f'카메라 {cam_name}에 필수 키가 빠졌습니다: {", ".join(missing)}')

    fmt_raw = entry['format']
    if _is_undecided_or_placeholder(fmt_raw) or not isinstance(fmt_raw, str):
        raise ValueError(f'카메라 {cam_name}의 format이 정해지지 않았습니다: {fmt_raw!r}')
    fmt = fmt_raw.strip().upper()
    if fmt not in PIXEL_FORMATS:
        raise ValueError(
            f'카메라 {cam_name}의 format은 {", ".join(PIXEL_FORMATS)} 중 하나여야 합니다: {fmt}'
        )

    width_raw = entry['width']
    if _is_undecided_or_placeholder(width_raw) or not _is_pos_int(width_raw):
        raise ValueError(f'카메라 {cam_name}의 width는 1 이상 정수여야 합니다: {width_raw!r}')
    height_raw = entry['height']
    if _is_undecided_or_placeholder(height_raw) or not _is_pos_int(height_raw):
        raise ValueError(f'카메라 {cam_name}의 height는 1 이상 정수여야 합니다: {height_raw!r}')

    fps_raw = entry['fps']
    if _is_undecided_or_placeholder(fps_raw) or not _is_finite_number(fps_raw) or float(fps_raw) <= 0.0:
        raise ValueError(f'카메라 {cam_name}의 fps는 0보다 큰 수여야 합니다: {fps_raw!r}')
    fps_num = float(fps_raw)
    fps_val: int | float = int(fps_num) if fps_num.is_integer() else fps_num

    controls_raw = entry['controls']
    if not isinstance(controls_raw, Mapping) or not controls_raw:
        raise ValueError(f'카메라 {cam_name}의 controls는 비어 있지 않은 매핑이어야 합니다.')

    sanitized_controls: dict[str, int | str] = {}
    for ctrl_key, ctrl_val in controls_raw.items():
        if not _is_nonempty_str(ctrl_key) or '/dev/' in ctrl_key:
            raise ValueError(f'카메라 {cam_name}의 controls 키가 올바르지 않습니다: {ctrl_key!r}')
        if isinstance(ctrl_val, str) and ctrl_val.strip().lower() == UNSUPPORTED:
            sanitized_controls[ctrl_key.strip()] = UNSUPPORTED
        elif isinstance(ctrl_val, int) and not isinstance(ctrl_val, bool):
            sanitized_controls[ctrl_key.strip()] = ctrl_val
        else:
            raise ValueError(
                f'카메라 {cam_name}의 controls.{ctrl_key}는 정수 또는 {UNSUPPORTED}여야 합니다: {ctrl_val!r}'
            )

    sanitized = {
        'format': fmt,
        'width': int(width_raw),
        'height': int(height_raw),
        'fps': fps_val,
        'controls': sanitized_controls,
    }
    if _contains_dev_path(sanitized):
        raise ValueError(f'카메라 {cam_name} 설정에 /dev/ 경로를 넣을 수 없습니다.')
    return sanitized


def load_cameras_from_sets(
    sets_path: Path,
    cameras: Sequence[str] = CAMERAS,
) -> tuple[dict[str, dict[str, Any]], str | None]:
    """Load and sanitize the camera settings (without device paths) from sets.yaml.

    cameras: the camera names the dataset has (omx_dual: top, side). sets.yaml must have exactly these.
    """
    cameras = list(cameras)
    if not sets_path.is_file():
        raise ValueError(f'sets.yaml 파일을 찾을 수 없습니다: {sets_path}')
    try:
        raw = yaml.safe_load(sets_path.read_text(encoding='utf-8'))
    except (OSError, UnicodeDecodeError, yaml.YAMLError) as exc:
        raise ValueError(f'sets.yaml을 읽지 못했습니다 ({exc})') from exc
    if not isinstance(raw, Mapping):
        raise ValueError('sets.yaml 최상위는 매핑이어야 합니다.')

    data_dir_val: str | None = None
    if 'data_dir' in raw and raw['data_dir'] is not None:
        candidate = raw['data_dir']
        if _is_nonempty_str(candidate) and not _is_undecided_or_placeholder(candidate):
            data_dir_val = candidate.strip()

    cameras_raw = raw.get('cameras')
    if not isinstance(cameras_raw, Mapping):
        raise ValueError('sets.yaml에 cameras 매핑이 없습니다.')
    if set(cameras_raw.keys()) != set(cameras):
        raise ValueError(
            f'sets.yaml의 cameras 키는 정확히 {cameras}여야 합니다: {list(cameras_raw.keys())!r}'
        )

    sanitized = {
        cam_name: _validate_camera_entry(cam_name, cameras_raw[cam_name], allow_device=True)
        for cam_name in cameras
    }
    return sanitized, data_dir_val


def resolve_model_source(model_dir: Path) -> Path:
    """Resolve checkpoint root or pretrained_model/ directory without modifying files."""
    if not model_dir.exists() or not model_dir.is_dir():
        raise ValueError(f'모델 폴더를 찾을 수 없습니다: {model_dir}')
    nested = model_dir / 'pretrained_model'
    if not (model_dir / 'config.json').is_file() and (nested / 'config.json').is_file():
        resolved = nested
    else:
        resolved = model_dir
    if not any(resolved.iterdir()):
        raise ValueError(f'모델 폴더가 비어 있습니다: {resolved}')
    return resolved


def read_model_training_metadata(model_dir: Path) -> dict[str, Any]:
    """Read verified config.json / train_config.json fields if present."""
    extracted: dict[str, Any] = {}
    config_path = model_dir / 'config.json'
    train_config_path = model_dir / 'train_config.json'

    config_chunk: int | None = None
    train_chunk: int | None = None
    config_type: str | None = None
    train_type: str | None = None

    if config_path.is_file():
        cfg = _load_json_dict(config_path, 'config.json')
        if 'chunk_size' in cfg and cfg['chunk_size'] is not None:
            if not _is_pos_int(cfg['chunk_size']):
                raise ValueError(f'config.json의 chunk_size는 1 이상 정수여야 합니다: {cfg["chunk_size"]!r}')
            config_chunk = int(cfg['chunk_size'])
        if 'type' in cfg and cfg['type'] is not None:
            config_type = _require_decided_str(cfg['type'], 'config.json의 type')

    if train_config_path.is_file():
        tcfg = _load_json_dict(train_config_path, 'train_config.json')
        if 'batch_size' in tcfg and tcfg['batch_size'] is not None:
            if not _is_pos_int(tcfg['batch_size']):
                raise ValueError(
                    f'train_config.json의 batch_size는 1 이상 정수여야 합니다: {tcfg["batch_size"]!r}'
                )
            extracted['batch_size'] = int(tcfg['batch_size'])
        if 'steps' in tcfg and tcfg['steps'] is not None:
            if not _is_pos_int(tcfg['steps']):
                raise ValueError(f'train_config.json의 steps는 1 이상 정수여야 합니다: {tcfg["steps"]!r}')
            extracted['steps'] = int(tcfg['steps'])
        policy_blk = tcfg.get('policy')
        if policy_blk is not None:
            if not isinstance(policy_blk, dict):
                raise ValueError('train_config.json의 policy는 객체여야 합니다.')
            if 'chunk_size' in policy_blk and policy_blk['chunk_size'] is not None:
                if not _is_pos_int(policy_blk['chunk_size']):
                    raise ValueError(
                        f'train_config.json의 policy.chunk_size는 1 이상 정수여야 합니다: {policy_blk["chunk_size"]!r}'
                    )
                train_chunk = int(policy_blk['chunk_size'])
            if 'type' in policy_blk and policy_blk['type'] is not None:
                train_type = _require_decided_str(policy_blk['type'], 'train_config.json의 policy.type')

    if config_chunk is not None and train_chunk is not None and config_chunk != train_chunk:
        raise ValueError(
            f'config.json의 chunk_size({config_chunk})와 train_config.json의 policy.chunk_size({train_chunk})가 다릅니다.'
        )
    if config_chunk is not None or train_chunk is not None:
        extracted['chunk_size'] = config_chunk if config_chunk is not None else train_chunk

    if config_type is not None and train_type is not None and config_type != train_type:
        raise ValueError(
            f'config.json의 type({config_type})와 train_config.json의 policy.type({train_type})가 다릅니다.'
        )
    if config_type is not None or train_type is not None:
        extracted['policy_type'] = config_type if config_type is not None else train_type

    return extracted


def _resolve_training_value(
    name: str,
    cli_value: Any,
    model_meta: Mapping[str, Any],
    *,
    required: bool = True,
) -> int | None:
    meta_value = model_meta.get(name)
    if cli_value is not None:
        if not _is_pos_int(cli_value):
            raise ValueError(f'training.{name}는 1 이상 정수여야 합니다: {cli_value!r}')
        if meta_value is not None and int(cli_value) != int(meta_value):
            raise ValueError(
                f'입력한 {name}({cli_value})가 모델 설정 파일의 값({meta_value})과 다릅니다.'
            )
        return int(cli_value)
    if meta_value is not None:
        return int(meta_value)
    if required:
        raise ValueError(f'ACT 학습 설정 {name} 값이 없습니다. 모델 설정 또는 인자로 지정해야 합니다.')
    return None


def _validate_versions_map(versions: Any) -> dict[str, str]:
    if not isinstance(versions, Mapping):
        raise ValueError('versions는 매핑이어야 합니다.')
    missing = [k for k in REQUIRED_VERSION_KEYS if k not in versions]
    if missing:
        raise ValueError(f'versions에 필수 키가 빠졌습니다: {", ".join(missing)}')
    resolved: dict[str, str] = {}
    for key, value in versions.items():
        if not _is_nonempty_str(key):
            raise ValueError(f'versions 키가 올바르지 않습니다: {key!r}')
        resolved[key.strip()] = _require_decided_str(value, f'versions.{key}')
    return resolved


def _validate_round_dir_name(name: str) -> str:
    if not _is_nonempty_str(name):
        raise ValueError('라운드 폴더 이름이 비어 있습니다.')
    cleaned = name.strip()
    if (
        cleaned.startswith('.')
        or '/' in cleaned
        or '\\' in cleaned
        or '..' in cleaned
        or cleaned != Path(cleaned).name
    ):
        raise ValueError(f'라운드 폴더 이름이 안전하지 않습니다: {name!r}')
    return cleaned


def create_round(
    *,
    meta_dir: Path,
    model_dir: Path,
    sets_path: Path,
    model: str,
    round_num: int,
    task: str,
    task_def_ver: str,
    dataset_name: str,
    train_episodes: Sequence[int],
    val_episodes: Sequence[int],
    versions: Mapping[str, str],
    chunk_size: int | None = None,
    batch_size: int | None = None,
    steps: int | None = None,
    policy_type: str | None = None,
    data_dir: Path | None = None,
    round_dir_name: str | None = None,
) -> Path:
    """Create a validated round archive folder under <data_dir>/models/<round>/."""
    model_name = _require_decided_str(model, 'model')
    if not _is_pos_int(round_num):
        raise ValueError(f'round는 1 이상 정수여야 합니다: {round_num!r}')
    if task not in TASKS:
        raise ValueError(f'task는 {TASKS} 중 하나여야 합니다: {task!r}')
    task_ver = _require_decided_str(task_def_ver, 'task_def_ver')
    ds_name = _require_decided_str(dataset_name, 'dataset_name')

    info_path = meta_dir / 'info.json'
    stats_path = meta_dir / 'stats.json'
    state_joints, action_joints, images, total_episodes, layout = parse_dataset_info_layout(info_path)
    task_error = _task_layout_error(task, layout)
    if task_error:
        raise ValueError(task_error)

    camera_names = list(layout.cameras) if layout.cameras is not None else [img['name'] for img in images]
    cameras, data_dir_from_sets = load_cameras_from_sets(sets_path, camera_names)
    if data_dir is not None:
        resolved_data_dir = Path(_require_decided_str(str(data_dir), 'data_dir'))
    elif data_dir_from_sets is not None:
        resolved_data_dir = Path(data_dir_from_sets)
    else:
        raise ValueError('data_dir가 설정되지 않았습니다. sets.yaml 또는 --data-dir로 지정하세요.')

    folder_name = _validate_round_dir_name(
        round_dir_name if round_dir_name is not None else f'r{round_num:02d}'
    )
    models_root = resolved_data_dir / 'models'
    target_dir = models_root / folder_name
    if target_dir.exists():
        raise FileExistsError(f'이미 존재하는 라운드 폴더입니다: {target_dir}')

    stats_errors = validate_stats_file(stats_path, expected_dim=layout.dim)
    if stats_errors:
        detail = '; '.join(f'{field}: {reason}' for field, reason in stats_errors)
        raise ValueError(f'정규화 통계 파일이 올바르지 않습니다: {detail}')

    train_list = _validate_episode_list(train_episodes, 'episodes.train', total_episodes=total_episodes)
    val_list = _validate_episode_list(val_episodes, 'episodes.val', total_episodes=total_episodes)
    overlap = sorted(set(train_list) & set(val_list))
    if overlap:
        raise ValueError(f'학습·검증 에피소드 목록이 겹칩니다: {overlap}')

    checked_versions = _validate_versions_map(versions)
    resolved_model_dir = resolve_model_source(model_dir)
    model_meta = read_model_training_metadata(resolved_model_dir)

    resolved_chunk = _resolve_training_value('chunk_size', chunk_size, model_meta)
    resolved_batch = _resolve_training_value('batch_size', batch_size, model_meta)
    resolved_steps = _resolve_training_value('steps', steps, model_meta)

    meta_policy_type = model_meta.get('policy_type')
    if policy_type is not None:
        resolved_policy_type: str | None = _require_decided_str(policy_type, 'policy_type')
        if meta_policy_type is not None and resolved_policy_type != meta_policy_type:
            raise ValueError(
                f'입력한 policy_type({resolved_policy_type})가 모델 config.json의 type({meta_policy_type})과 다릅니다.'
            )
    else:
        resolved_policy_type = meta_policy_type

    training: dict[str, Any] = {
        'chunk_size': resolved_chunk,
        'batch_size': resolved_batch,
        'steps': resolved_steps,
    }
    if resolved_policy_type is not None:
        training['policy_type'] = resolved_policy_type

    manifest: dict[str, Any] = {
        'model': model_name,
        'round': int(round_num),
        'task': task,
        'task_def_ver': task_ver,
        'model_dir': 'pretrained_model',
        'dataset_info': 'dataset_meta/info.json',
        'normalization_stats': 'dataset_meta/stats.json',
        'state_joints': state_joints,
        'action_joints': action_joints,
        'images': images,
        'versions': checked_versions,
        'cameras': cameras,
        'episodes': {
            'dataset_name': ds_name,
            'train': train_list,
            'val': val_list,
        },
        'training': training,
    }

    models_root.mkdir(parents=True, exist_ok=True)
    stage_dir = Path(tempfile.mkdtemp(prefix=f'.{folder_name}.tmp-', dir=models_root))
    try:
        (stage_dir / 'dataset_meta').mkdir()
        shutil.copy2(info_path, stage_dir / 'dataset_meta' / 'info.json')
        shutil.copy2(stats_path, stage_dir / 'dataset_meta' / 'stats.json')
        shutil.copytree(resolved_model_dir, stage_dir / 'pretrained_model')
        manifest_path = stage_dir / MANIFEST_NAME
        manifest_path.write_text(
            yaml.safe_dump(manifest, sort_keys=False, allow_unicode=True),
            encoding='utf-8',
        )
        self_errors = check_round(stage_dir, round_label=folder_name)
        if self_errors:
            raise ValueError('; '.join(err.format() for err in self_errors))
        if target_dir.exists():
            raise FileExistsError(f'이미 존재하는 라운드 폴더입니다: {target_dir}')
        os.rename(stage_dir, target_dir)
    except Exception:
        shutil.rmtree(stage_dir, ignore_errors=True)
        raise

    return target_dir


def _check_manifest_images(
    images: Any,
    label: str,
    errors: list[ArchiveError],
    layout: ArchiveLayout = DUAL_LAYOUT,
) -> list[dict[str, Any]] | None:
    if layout.single:
        if not isinstance(images, list) or not images:
            errors.append(ArchiveError(label, 'images', '카메라가 하나 이상인 목록이어야 합니다'))
            return None
    elif not isinstance(images, list) or len(images) != len(CAMERAS):
        errors.append(
            ArchiveError(label, 'images', f'정확히 {len(CAMERAS)}개 카메라(top, side) 목록이어야 합니다')
        )
        return None
    expected_keys = set(REQUIRED_IMAGE_KEYS)
    parsed: list[dict[str, Any]] = []
    names_in_order: list[str] = []
    valid = True
    for idx, item in enumerate(images):
        field_prefix = f'images[{idx}]'
        if not isinstance(item, Mapping):
            errors.append(ArchiveError(label, field_prefix, '매핑이어야 합니다'))
            valid = False
            continue
        missing = [k for k in REQUIRED_IMAGE_KEYS if k not in item]
        extra = [k for k in item.keys() if k not in expected_keys]
        if missing:
            errors.append(ArchiveError(label, field_prefix, f'필수 키 누락: {", ".join(missing)}'))
            valid = False
        if extra:
            errors.append(ArchiveError(label, field_prefix, f'정의되지 않은 키: {", ".join(map(str, extra))}'))
            valid = False
        if missing or extra:
            continue
        cam_name = item['name']
        if not _is_nonempty_str(cam_name):
            errors.append(ArchiveError(label, f'{field_prefix}.name', '비어 있지 않은 문자열이어야 합니다'))
            valid = False
            continue
        cam_name = cam_name.strip()
        names_in_order.append(cam_name)
        fkey = item['feature_key']
        expected_fkeys = (f'observation.images.{cam_name}', f'observation.images.rgb.{cam_name}')
        if not isinstance(fkey, str) or fkey not in expected_fkeys:
            errors.append(
                ArchiveError(
                    label,
                    f'{field_prefix}.feature_key',
                    f'카메라 {cam_name}의 feature_key는 {expected_fkeys} 중 하나여야 합니다',
                )
            )
            valid = False
        for dim_key in ('height', 'width', 'channels'):
            if not _is_pos_int(item[dim_key]):
                errors.append(
                    ArchiveError(label, f'{field_prefix}.{dim_key}', '1 이상 정수여야 합니다')
                )
                valid = False
        if valid:
            parsed.append(
                {
                    'name': cam_name,
                    'feature_key': fkey,
                    'height': int(item['height']),
                    'width': int(item['width']),
                    'channels': int(item['channels']),
                }
            )
    if layout.single:
        if len(set(names_in_order)) != len(names_in_order):
            errors.append(ArchiveError(label, 'images', f'카메라 이름이 겹칩니다: {names_in_order}'))
            valid = False
    elif len(names_in_order) == len(CAMERAS) and names_in_order != list(CAMERAS):
        errors.append(
            ArchiveError(
                label,
                'images',
                f'영상 이름·순서가 SPEC-300 3절과 다릅니다 (기대 {list(CAMERAS)}, 실제 {names_in_order})',
            )
        )
        valid = False
    return parsed if valid else None


def check_round(round_dir: Path, *, round_label: str | None = None) -> list[ArchiveError]:
    """Validate one round archive folder and return all findings."""
    label = round_label or (round_dir.name or str(round_dir))
    errors: list[ArchiveError] = []

    if not round_dir.exists() or not round_dir.is_dir():
        return [ArchiveError(label, 'round_dir', f'라운드 폴더를 찾을 수 없습니다: {round_dir}')]

    manifest_path = round_dir / MANIFEST_NAME
    if not manifest_path.is_file():
        return [ArchiveError(label, MANIFEST_NAME, 'manifest.yaml 파일이 없습니다')]

    try:
        manifest = yaml.safe_load(manifest_path.read_text(encoding='utf-8'))
    except (OSError, UnicodeDecodeError, yaml.YAMLError) as exc:
        return [ArchiveError(label, MANIFEST_NAME, f'YAML을 읽지 못했습니다 ({exc})')]

    if not isinstance(manifest, Mapping):
        return [ArchiveError(label, MANIFEST_NAME, 'manifest.yaml 최상위는 매핑이어야 합니다')]

    expected_top = set(REQUIRED_MANIFEST_KEYS)
    missing_top = [k for k in REQUIRED_MANIFEST_KEYS if k not in manifest]
    extra_top = [k for k in manifest.keys() if k not in expected_top]
    for key in missing_top:
        errors.append(ArchiveError(label, key, '필수 키가 누락되었습니다'))
    for key in extra_top:
        errors.append(ArchiveError(label, str(key), '정의되지 않은 키입니다'))

    for str_key in ('model', 'task_def_ver'):
        if str_key in manifest:
            try:
                _require_decided_str(manifest[str_key], str_key)
            except ValueError as exc:
                errors.append(ArchiveError(label, str_key, str(exc)))

    if 'round' in manifest and not _is_pos_int(manifest['round']):
        errors.append(ArchiveError(label, 'round', '1 이상 정수여야 합니다'))
    if 'task' in manifest and manifest['task'] not in TASKS:
        errors.append(ArchiveError(label, 'task', f'{TASKS} 중 하나여야 합니다'))

    # omx_dual or one arm: from the archived dataset info, else from the manifest joint count.
    joints_raw = manifest.get('state_joints')
    layout = layout_for(len(joints_raw) if isinstance(joints_raw, list) else 0)

    resolved_model_dir: Path | None = None
    if 'model_dir' in manifest:
        path, path_err = _validate_rel_path(manifest['model_dir'], round_dir)
        if path_err is not None:
            errors.append(ArchiveError(label, 'model_dir', path_err))
        elif path is not None and not path.is_dir():
            errors.append(ArchiveError(label, 'model_dir', f'모델 폴더가 없습니다: {manifest["model_dir"]}'))
        elif path is not None and not any(path.iterdir()):
            errors.append(ArchiveError(label, 'model_dir', f'모델 폴더가 비어 있습니다: {manifest["model_dir"]}'))
        else:
            resolved_model_dir = path

    info_parsed: tuple[list[str], list[str], list[dict[str, Any]], int | None, ArchiveLayout] | None = None
    if 'dataset_info' in manifest:
        path, path_err = _validate_rel_path(manifest['dataset_info'], round_dir)
        if path_err is not None:
            errors.append(ArchiveError(label, 'dataset_info', path_err))
        elif path is not None and not path.is_file():
            errors.append(ArchiveError(label, 'dataset_info', f'파일이 없습니다: {manifest["dataset_info"]}'))
        elif path is not None:
            try:
                info_parsed = parse_dataset_info_layout(path)
            except ValueError as exc:
                errors.append(ArchiveError(label, 'dataset_info', str(exc)))
            else:
                if info_parsed[4].robot_type != layout.robot_type and info_parsed[4].dim == layout.dim:
                    layout = info_parsed[4]  # one arm: the set name for <set>_joint1 names
                elif info_parsed[4].dim != layout.dim:
                    errors.append(ArchiveError(
                        label, 'dataset_info',
                        f'관절 수({info_parsed[4].dim})가 manifest state_joints({layout.dim})와 다릅니다'))

    task_error = _task_layout_error(manifest.get('task'), layout)
    if task_error:
        errors.append(ArchiveError(label, 'task', task_error))

    if 'normalization_stats' in manifest:
        path, path_err = _validate_rel_path(manifest['normalization_stats'], round_dir)
        if path_err is not None:
            errors.append(ArchiveError(label, 'normalization_stats', path_err))
        elif path is not None and not path.is_file():
            errors.append(
                ArchiveError(label, 'normalization_stats', f'파일이 없습니다: {manifest["normalization_stats"]}')
            )
        elif path is not None:
            for field, reason in validate_stats_file(path, expected_dim=layout.dim):
                errors.append(ArchiveError(label, field, reason))

    accepted_joints = [list(a) for a in layout.accepted_joints]
    for joint_key in ('state_joints', 'action_joints'):
        if joint_key in manifest and manifest[joint_key] not in accepted_joints:
            errors.append(
                ArchiveError(
                    label,
                    joint_key,
                    f'한 팔 6개 관절 이름·순서({accepted_joints[0]})와 다릅니다' if layout.single else
                    'SPEC-300 3절의 12개 관절 이름·순서(left 6개 다음 right 6개)와 다릅니다',
                )
            )

    parsed_images = (
        _check_manifest_images(manifest['images'], label, errors, layout)
        if 'images' in manifest
        else None
    )

    if info_parsed is not None:
        info_state, info_action, info_images, total_episodes, _ = info_parsed
        if manifest.get('state_joints') in accepted_joints and info_state != manifest.get('state_joints'):
            errors.append(ArchiveError(label, 'state_joints', 'dataset_info의 observation.state.names와 다릅니다'))
        if manifest.get('action_joints') in accepted_joints and info_action != manifest.get('action_joints'):
            errors.append(ArchiveError(label, 'action_joints', 'dataset_info의 action.names와 다릅니다'))
        if parsed_images is not None and parsed_images != info_images:
            errors.append(ArchiveError(label, 'images', 'dataset_info의 영상 이름·순서·크기와 다릅니다'))
    else:
        total_episodes = None

    if 'versions' in manifest:
        try:
            _validate_versions_map(manifest['versions'])
        except ValueError as exc:
            errors.append(ArchiveError(label, 'versions', str(exc)))

    if 'cameras' in manifest:
        cameras = manifest['cameras']
        if layout.cameras is not None:
            expected_cams = list(layout.cameras)
        elif parsed_images is not None:
            expected_cams = [img['name'] for img in parsed_images]
        else:
            expected_cams = None   # images already reported
        if not isinstance(cameras, Mapping):
            errors.append(ArchiveError(label, 'cameras', '매핑이어야 합니다'))
        elif expected_cams is not None and set(cameras.keys()) != set(expected_cams):
            errors.append(
                ArchiveError(
                    label,
                    'cameras',
                    f'카메라 키는 정확히 {expected_cams}여야 합니다 (실제 {list(cameras.keys())!r})',
                )
            )
        elif expected_cams is not None:
            for cam_name in expected_cams:
                try:
                    _validate_camera_entry(cam_name, cameras[cam_name], allow_device=False)
                except ValueError as exc:
                    errors.append(ArchiveError(label, f'cameras.{cam_name}', str(exc)))

    if 'episodes' in manifest:
        episodes = manifest['episodes']
        if not isinstance(episodes, Mapping):
            errors.append(ArchiveError(label, 'episodes', '매핑이어야 합니다'))
        else:
            missing_ep = [k for k in REQUIRED_EPISODE_KEYS if k not in episodes]
            extra_ep = [k for k in episodes.keys() if k not in REQUIRED_EPISODE_KEYS]
            if missing_ep:
                errors.append(ArchiveError(label, 'episodes', f'필수 키 누락: {", ".join(missing_ep)}'))
            if extra_ep:
                errors.append(ArchiveError(label, 'episodes', f'정의되지 않은 키: {", ".join(map(str, extra_ep))}'))
            if 'dataset_name' in episodes:
                try:
                    _require_decided_str(episodes['dataset_name'], 'episodes.dataset_name')
                except ValueError as exc:
                    errors.append(ArchiveError(label, 'episodes.dataset_name', str(exc)))
            train_list: list[int] | None = None
            val_list: list[int] | None = None
            if 'train' in episodes:
                try:
                    train_list = _validate_episode_list(
                        episodes['train'], 'episodes.train', total_episodes=total_episodes
                    )
                except ValueError as exc:
                    errors.append(ArchiveError(label, 'episodes.train', str(exc)))
            if 'val' in episodes:
                try:
                    val_list = _validate_episode_list(
                        episodes['val'], 'episodes.val', total_episodes=total_episodes
                    )
                except ValueError as exc:
                    errors.append(ArchiveError(label, 'episodes.val', str(exc)))
            if train_list is not None and val_list is not None:
                overlap = sorted(set(train_list) & set(val_list))
                if overlap:
                    errors.append(
                        ArchiveError(label, 'episodes', f'학습·검증 에피소드가 겹칩니다: {overlap}')
                    )

    if 'training' in manifest:
        training = manifest['training']
        if not isinstance(training, Mapping):
            errors.append(ArchiveError(label, 'training', '매핑이어야 합니다'))
        else:
            missing_tr = [k for k in REQUIRED_TRAINING_KEYS if k not in training]
            extra_tr = [k for k in training.keys() if k not in ALLOWED_TRAINING_KEYS]
            if missing_tr:
                errors.append(ArchiveError(label, 'training', f'필수 키 누락: {", ".join(missing_tr)}'))
            if extra_tr:
                errors.append(ArchiveError(label, 'training', f'정의되지 않은 키: {", ".join(map(str, extra_tr))}'))
            for key in REQUIRED_TRAINING_KEYS:
                if key in training and not _is_pos_int(training[key]):
                    errors.append(ArchiveError(label, f'training.{key}', '1 이상 정수여야 합니다'))
            if 'policy_type' in training:
                try:
                    _require_decided_str(training['policy_type'], 'training.policy_type')
                except ValueError as exc:
                    errors.append(ArchiveError(label, 'training.policy_type', str(exc)))

            if resolved_model_dir is not None:
                try:
                    model_meta = read_model_training_metadata(resolved_model_dir)
                except ValueError as exc:
                    errors.append(ArchiveError(label, 'model_dir', str(exc)))
                else:
                    for key in (*REQUIRED_TRAINING_KEYS, 'policy_type'):
                        if key in training and key in model_meta and training[key] != model_meta[key]:
                            errors.append(
                                ArchiveError(
                                    label,
                                    f'training.{key}',
                                    f'모델 설정({model_meta[key]})과 다릅니다 ({training[key]})',
                                )
                            )

    return errors


def check_all(models_dir: Path) -> list[ArchiveError]:
    """Validate every round folder under models_dir and cross-round uniqueness."""
    if not models_dir.exists() or not models_dir.is_dir():
        return [ArchiveError(models_dir.name or str(models_dir), 'models_dir', f'models 폴더를 찾을 수 없습니다: {models_dir}')]

    round_dirs = sorted(
        p for p in models_dir.iterdir() if p.is_dir() and not p.name.startswith('.')
    )
    if not round_dirs:
        return [ArchiveError(models_dir.name or str(models_dir), 'models_dir', '검사할 라운드 폴더가 없습니다')]

    errors: list[ArchiveError] = []
    seen_models: dict[str, str] = {}
    seen_task_rounds: dict[tuple[str, int], str] = {}

    for round_dir in round_dirs:
        round_errors = check_round(round_dir, round_label=round_dir.name)
        errors.extend(round_errors)

        manifest_path = round_dir / MANIFEST_NAME
        if not manifest_path.is_file():
            continue
        try:
            manifest = yaml.safe_load(manifest_path.read_text(encoding='utf-8'))
        except (OSError, UnicodeDecodeError, yaml.YAMLError):
            continue
        if not isinstance(manifest, Mapping):
            continue

        model_name = manifest.get('model')
        if _is_nonempty_str(model_name):
            cleaned_model = model_name.strip()
            if cleaned_model in seen_models:
                errors.append(
                    ArchiveError(
                        round_dir.name,
                        'model',
                        f'다른 라운드({seen_models[cleaned_model]})와 모델 이름이 중복됩니다: {cleaned_model}',
                    )
                )
            else:
                seen_models[cleaned_model] = round_dir.name

        task = manifest.get('task')
        round_num = manifest.get('round')
        if task in TASKS and _is_pos_int(round_num):
            pair = (task, int(round_num))
            if pair in seen_task_rounds:
                errors.append(
                    ArchiveError(
                        round_dir.name,
                        'round',
                        f'다른 라운드({seen_task_rounds[pair]})와 (task, round)가 중복됩니다: {pair}',
                    )
                )
            else:
                seen_task_rounds[pair] = round_dir.name

    return errors


def _cmd_create(args: argparse.Namespace) -> int:
    try:
        train_eps = parse_episode_spec(args.train_episodes)
        val_eps = parse_episode_spec(args.val_episodes)
        versions = {
            'repo_commit': args.repo_commit,
            'cyclo_commit': args.cyclo_commit,
            'lerobot_commit': args.lerobot_commit,
            'robot_image': args.robot_image,
        }
        created = create_round(
            meta_dir=Path(args.meta),
            model_dir=Path(args.model_dir),
            sets_path=Path(args.sets),
            model=args.model,
            round_num=args.round,
            task=args.task,
            task_def_ver=args.task_def_ver,
            dataset_name=args.dataset_name,
            train_episodes=train_eps,
            val_episodes=val_eps,
            versions=versions,
            chunk_size=args.chunk_size,
            batch_size=args.batch_size,
            steps=args.steps,
            policy_type=args.policy_type,
            data_dir=Path(args.data_dir) if args.data_dir else None,
            round_dir_name=args.round_dir,
        )
    except (OSError, ValueError, FileExistsError) as exc:
        print(f'오류: {exc}', file=sys.stderr)
        return 1
    print(created)
    return 0


def _cmd_check(args: argparse.Namespace) -> int:
    all_errors: list[ArchiveError] = []
    for raw_path in args.rounds:
        all_errors.extend(check_round(Path(raw_path)))
    if all_errors:
        for err in all_errors:
            print(err.format())
        return 1
    return 0


def _cmd_check_all(args: argparse.Namespace) -> int:
    errors = check_all(Path(args.models_dir))
    if errors:
        for err in errors:
            print(err.format())
        return 1
    return 0


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description='OMX 모델 라운드 보관 폴더 생성 및 검증 도구'
    )
    sub = parser.add_subparsers(dest='command', required=True)

    p_create = sub.add_parser('create', help='라운드별 모델 보관 폴더를 만든다')
    p_create.add_argument('--meta', required=True, help='데이터셋 meta/ 폴더 경로')
    p_create.add_argument('--model-dir', required=True, help='학습 출력 모델 폴더 경로')
    p_create.add_argument('--sets', required=True, help='configs/sets.yaml 경로')
    p_create.add_argument('--model', required=True, help='모델 이름 (eval/models.csv의 model)')
    p_create.add_argument('--round', required=True, type=int, help='라운드 번호 (1 이상 정수)')
    p_create.add_argument('--task', required=True, choices=TASKS,
                          help='과제 (양팔 T1, T2 / 한 팔 ICE). 데이터셋의 팔 구성과 맞아야 한다')
    p_create.add_argument('--task-def-ver', required=True, help='과제 정의서 버전')
    p_create.add_argument('--dataset-name', required=True, help='데이터셋 이름')
    p_create.add_argument('--train-episodes', required=True, help='학습 에피소드 번호 목록 (예: 0-39)')
    p_create.add_argument('--val-episodes', required=True, help='검증 에피소드 번호 목록 (예: 40-49)')
    p_create.add_argument('--repo-commit', required=True, help='이 저장소 커밋 해시')
    p_create.add_argument('--cyclo-commit', required=True, help='Cyclo Intelligence 커밋 해시')
    p_create.add_argument('--lerobot-commit', required=True, help='LeRobot 커밋 해시')
    p_create.add_argument('--robot-image', required=True, help='로봇 이미지 태그')
    p_create.add_argument('--data-dir', help='저장소 밖 data_dir 경로 (생략 시 sets.yaml에서 읽음)')
    p_create.add_argument('--round-dir', help='라운드 폴더 이름 (기본: r<round:02d>)')
    p_create.add_argument('--chunk-size', type=int, help='ACT chunk 크기')
    p_create.add_argument('--batch-size', type=int, help='ACT batch 크기')
    p_create.add_argument('--steps', type=int, help='ACT 학습 step 수')
    p_create.add_argument('--policy-type', help='정책 종류 (예: act)')

    p_check = sub.add_parser('check', help='하나 이상의 라운드 보관 폴더를 검사한다')
    p_check.add_argument('rounds', nargs='+', help='검사할 라운드 폴더 경로')

    p_check_all = sub.add_parser('check-all', help='models/ 아래 모든 라운드 보관 폴더를 검사한다')
    p_check_all.add_argument('models_dir', help='<data_dir>/models 폴더 경로')

    return parser


def main(argv: Sequence[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    if args.command == 'create':
        return _cmd_create(args)
    if args.command == 'check':
        return _cmd_check(args)
    if args.command == 'check-all':
        return _cmd_check_all(args)
    return 1


if __name__ == '__main__':
    sys.exit(main())
