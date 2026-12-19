#!/usr/bin/env python3
"""Validate and summarize OMX towel-folding trial, demo, model, and eval CSVs."""

from __future__ import annotations

import argparse
import csv
import math
import re
import sys
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
from typing import Iterable, Sequence

WILSON_Z = 1.959963984540054
TRIAL_TIME_LIMIT_S = 90.0
CUM_TIME_TOL_S = 0.001

XL430_JOINTS = frozenset({'joint1', 'joint2', 'joint3'})
XL330_JOINTS = frozenset({'joint4', 'joint5', 'gripper_joint_1'})

FOLD_COLUMNS = ('half_fold', 'trifold_left', 'trifold_right', 'final_shape')

FAIL_CATEGORIES = (
    'none',
    'grasp_miss',
    'single_layer_grasp',
    'drop_in_transit',
    'misaligned',
    'drag_on_place',
    'trifold_unfold',
    'timeout',
    'guard_stop',
    'motor_error',
    'human_intervention',
    'out_of_mat',
    'shape_or_unclear',
)

UNIT_SUFFIXES = ('_mm', '_deg', '_s', '_c', '_v', '_pct', '_ma')


@dataclass(frozen=True)
class ColumnSpec:
    """Single-column schema definition."""

    name: str
    kind: str
    allow_empty: bool = False
    allow_na: bool = False
    choices: tuple[str, ...] = ()
    unique: bool = False
    unit_suffix: str | None = None


SCHEMAS: dict[str, tuple[ColumnSpec, ...]] = {
    'towel_trials': (
        ColumnSpec('trial_id', 'ascii_str', unique=True),
        ColumnSpec('time', 'iso8601'),
        ColumnSpec('towel', 'str'),
        ColumnSpec('mat', 'str'),
        ColumnSpec(
            'grasp_method',
            'enum',
            choices=('top_pinch', 'top_pinch_pad', 'under_slide', 'hand', 'na'),
        ),
        ColumnSpec(
            'action',
            'enum',
            choices=(
                'hand_drag',
                'place_drop',
                'toss_drop',
                'grasp_lift',
                'half_fold',
                'trifold',
                'full_fold',
            ),
        ),
        ColumnSpec('success', 'enum', choices=('1', '0', 'na')),
        ColumnSpec('edge_err_left_mm', 'nonneg_float', allow_empty=True, allow_na=True, unit_suffix='_mm'),
        ColumnSpec('edge_err_right_mm', 'nonneg_float', allow_empty=True, allow_na=True, unit_suffix='_mm'),
        ColumnSpec('drag_mm', 'nonneg_float', allow_empty=True, allow_na=True, unit_suffix='_mm'),
        ColumnSpec('duration_s', 'nonneg_float', allow_empty=True, allow_na=True, unit_suffix='_s'),
        ColumnSpec('prep_s', 'nonneg_float', allow_empty=True, allow_na=True, unit_suffix='_s'),
        ColumnSpec('center_dx_mm', 'float', allow_empty=True, allow_na=True, unit_suffix='_mm'),
        ColumnSpec('center_dy_mm', 'float', allow_empty=True, allow_na=True, unit_suffix='_mm'),
        ColumnSpec('angle_err_deg', 'float', allow_empty=True, allow_na=True, unit_suffix='_deg'),
        ColumnSpec('fold_or_wrinkle', 'enum', choices=('0', '1', 'na')),
        ColumnSpec('landing_class', 'enum', choices=('C1', 'C2', 'C3', 'na')),
        ColumnSpec('max_temp_c', 'float', allow_empty=True, allow_na=True, unit_suffix='_c'),
        ColumnSpec('max_load_pct', 'nonneg_float', allow_empty=True, allow_na=True, unit_suffix='_pct'),
        ColumnSpec('max_current_ma', 'nonneg_float', allow_empty=True, allow_na=True, unit_suffix='_ma'),
        ColumnSpec(
            'error',
            'enum',
            choices=(
                'none',
                'hw_error',
                'comm_error',
                'overheat',
                'guard_stop',
                'mat_snag',
                'arm_contact',
                'towel_jam',
                'other',
            ),
        ),
        ColumnSpec('video_file', 'rel_path', allow_empty=True, allow_na=True),
        ColumnSpec('note', 'str', allow_empty=True),
    ),
    'towel_trials_motors': (
        ColumnSpec('trial_id', 'ascii_str'),
        ColumnSpec('set', 'enum', choices=('left', 'right')),
        ColumnSpec('arm', 'enum', choices=('follower', 'leader')),
        ColumnSpec(
            'joint',
            'enum',
            choices=('joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'gripper_joint_1'),
        ),
        ColumnSpec('start_temp_c', 'float', allow_empty=True, unit_suffix='_c'),
        ColumnSpec('start_temp_time', 'iso8601', allow_empty=True),
        ColumnSpec('end_temp_c', 'float', allow_empty=True, unit_suffix='_c'),
        ColumnSpec('end_temp_time', 'iso8601', allow_empty=True),
        ColumnSpec('max_temp_c', 'float', allow_empty=True, unit_suffix='_c'),
        ColumnSpec('max_load_pct', 'nonneg_float', allow_empty=True, allow_na=True, unit_suffix='_pct'),
        ColumnSpec('max_current_ma', 'nonneg_float', allow_empty=True, allow_na=True, unit_suffix='_ma'),
        ColumnSpec('min_voltage_v', 'float', allow_empty=True, unit_suffix='_v'),
        ColumnSpec('error_periods', 'nonneg_int'),
    ),
    'demo_log': (
        ColumnSpec('time', 'iso8601'),
        ColumnSpec('task_def_ver', 'str'),
        ColumnSpec('stage', 'enum', choices=('3', '4')),
        ColumnSpec('task', 'enum', choices=('T1', 'T2')),
        ColumnSpec('round', 'pos_int'),
        ColumnSpec('saved_demos', 'nonneg_int'),
        ColumnSpec('discarded_demos', 'nonneg_int'),
        ColumnSpec('discard_reasons', 'discard_reasons'),
        ColumnSpec('session_s', 'nonneg_float', unit_suffix='_s'),
        ColumnSpec('cum_demos', 'nonneg_int'),
        ColumnSpec('cum_time_s', 'nonneg_float', unit_suffix='_s'),
        ColumnSpec('reject_only_demos', 'nonneg_int', allow_empty=True),
        ColumnSpec('dataset_name', 'str'),
        ColumnSpec('note', 'str', allow_empty=True),
    ),
    'models': (
        ColumnSpec('time', 'iso8601'),
        ColumnSpec('task_def_ver', 'str'),
        ColumnSpec('stage', 'enum', choices=('3', '4')),
        ColumnSpec('task', 'enum', choices=('T1', 'T2')),
        ColumnSpec('round', 'pos_int'),
        ColumnSpec('model', 'str', unique=True),
        ColumnSpec('policy_type', 'str'),
        ColumnSpec('cameras', 'str'),
        ColumnSpec('train_demos', 'pos_int'),
        ColumnSpec('steps', 'pos_int'),
        ColumnSpec('train_time_s', 'nonneg_float', unit_suffix='_s'),
        ColumnSpec('dataset_name', 'str'),
        ColumnSpec('hub_repo', 'hub_repo', allow_empty=True),
        ColumnSpec('eval_file', 'rel_path', allow_empty=True),
        ColumnSpec('note', 'str', allow_empty=True),
    ),
    'eval': (
        ColumnSpec('trial_id', 'str', unique=True),
        ColumnSpec('time', 'iso8601'),
        ColumnSpec('task_def_ver', 'str'),
        ColumnSpec('stage', 'enum', choices=('3', '4', '5')),
        ColumnSpec('task', 'enum', choices=('T1', 'T2')),
        ColumnSpec('round', 'pos_int'),
        ColumnSpec('model', 'str'),
        ColumnSpec('towel', 'str'),
        ColumnSpec('condition', 'enum', choices=('default', 'ood_pose', 'new_towel', 'lighting')),
        ColumnSpec('start_dx_mm', 'float', allow_empty=True, unit_suffix='_mm'),
        ColumnSpec('start_dy_mm', 'float', allow_empty=True, unit_suffix='_mm'),
        ColumnSpec('start_dtheta_deg', 'float', allow_empty=True, unit_suffix='_deg'),
        ColumnSpec('half_fold', 'enum', choices=('pass', 'fail', 'not_reached')),
        ColumnSpec('trifold_left', 'enum', choices=('pass', 'fail', 'not_reached', 'na')),
        ColumnSpec('trifold_right', 'enum', choices=('pass', 'fail', 'not_reached', 'na')),
        ColumnSpec('final_shape', 'enum', choices=('pass', 'fail', 'not_reached', 'na')),
        ColumnSpec('edge_err_left_mm', 'nonneg_float', allow_empty=True, allow_na=True, unit_suffix='_mm'),
        ColumnSpec('edge_err_right_mm', 'nonneg_float', allow_empty=True, allow_na=True, unit_suffix='_mm'),
        ColumnSpec('trifold_left_err_mm', 'nonneg_float', allow_empty=True, allow_na=True, unit_suffix='_mm'),
        ColumnSpec('trifold_right_err_mm', 'nonneg_float', allow_empty=True, allow_na=True, unit_suffix='_mm'),
        ColumnSpec('success', 'enum', choices=('1', '0')),
        ColumnSpec('fail_category', 'enum', choices=FAIL_CATEGORIES),
        ColumnSpec('duration_s', 'nonneg_float', unit_suffix='_s'),
        ColumnSpec('guard_reject_count', 'nonneg_int', allow_empty=True),
        ColumnSpec('guard_hold_count', 'nonneg_int', allow_empty=True),
        ColumnSpec('guard_stop_count', 'nonneg_int', allow_empty=True),
        ColumnSpec('max_temp_c', 'float', allow_empty=True, unit_suffix='_c'),
        ColumnSpec('max_load_pct', 'nonneg_float', allow_empty=True, unit_suffix='_pct'),
        ColumnSpec('max_current_ma', 'nonneg_float', allow_empty=True, unit_suffix='_ma'),
        ColumnSpec('video_top', 'rel_path'),
        ColumnSpec('video_side', 'rel_path', allow_empty=True),
        ColumnSpec('end_photo_top', 'rel_path', allow_empty=True),
        ColumnSpec('train_excluded', 'enum', choices=('1',)),
        ColumnSpec('note', 'str', allow_empty=True),
    ),
}

_ISO8601_RE = re.compile(
    r'^\d{4}-\d{2}-\d{2}T\d{2}:\d{2}:\d{2}(?:\.\d+)?(?:Z|[+-]\d{2}:\d{2})$'
)
_ASCII_NONWS_RE = re.compile(r'^[\x21-\x7e]+$')
_FLOAT_RE = re.compile(r'^[+-]?\d+(?:\.\d+)?(?:[eE][+-]?\d+)?$')
_NONNEG_FLOAT_RE = re.compile(r'^(?:\+)?\d+(?:\.\d+)?(?:[eE][+-]?\d+)?$')
_INT_RE = re.compile(r'^\d+$')
_HUB_REPO_RE = re.compile(r'^[A-Za-z0-9._-]+/[A-Za-z0-9._-]+$')
_DISCARD_ITEM_RE = re.compile(r'^([A-Za-z0-9_.-]+):(\d+)$')

# Split patterns so public-repo hygiene checks on this source file do not trip.
_PUBLIC_FORBIDDEN_PATTERNS: tuple[tuple[re.Pattern[str], str], ...] = (
    (re.compile('/' + 'ho' + 'me/'), '홈 디렉터리 절대 경로는 허용되지 않음'),
    (re.compile('/' + 'Us' + 'ers/'), '홈 디렉터리 절대 경로는 허용되지 않음'),
    (re.compile(r'/root/'), '루트 홈 절대 경로는 허용되지 않음'),
    (re.compile(r'\b[A-Za-z]:\\'), 'Windows 절대 경로는 허용되지 않음'),
    (
        re.compile(r'\b100\.' + r'[0-9]{1,3}\.[0-9]{1,3}\.[0-9]{1,3}\b'),
        '사설/네트워크 IP 주소는 허용되지 않음',
    ),
    (
        re.compile(r'\b192\.' + r'168\.[0-9]{1,3}\.[0-9]{1,3}\b'),
        '사설/네트워크 IP 주소는 허용되지 않음',
    ),
    (
        re.compile(r'\b10\.[0-9]{1,3}\.[0-9]{1,3}\.[0-9]{1,3}\b'),
        '사설/네트워크 IP 주소는 허용되지 않음',
    ),
    (
        re.compile(r'\b172\.(?:1[6-9]|2[0-9]|3[01])\.[0-9]{1,3}\.[0-9]{1,3}\b'),
        '사설/네트워크 IP 주소는 허용되지 않음',
    ),
    (re.compile(r'\b127\.0\.0\.1\b'), '로컬호스트 IP 주소는 허용되지 않음'),
    (
        re.compile('usb-ROBOTIS_' + 'OpenRB-150_[0-9A-Fa-f]{6,}'),
        '보드 시리얼은 허용되지 않음',
    ),
    (
        re.compile('/dev/v4l/by-id/' + r'usb-[^<\s]+'),
        '카메라 장치 식별 경로는 허용되지 않음',
    ),
    (
        re.compile(r'/dev/serial/by-id/\S+'),
        '직렬 장치 식별 경로는 허용되지 않음',
    ),
    (
        re.compile(r'(?:https?|ftp|ssh|file)://', re.IGNORECASE),
        'URL은 허용되지 않음',
    ),
    (
        re.compile(r'\b(?:hf_[A-Za-z0-9]{10,}|ghp_[A-Za-z0-9]{10,}|github_pat_[A-Za-z0-9_]{10,}|sk-[A-Za-z0-9]{16,})'),
        '토큰 문자열은 허용되지 않음',
    ),
    (re.compile(r'\bBearer\s+\S+'), '인증 토큰은 허용되지 않음'),
)


@dataclass(frozen=True)
class ValidationError:
    """Single validation diagnostic."""

    file: str
    line: int
    column: str
    reason: str

    def format(self) -> str:
        return f'{self.file}:{self.line}: {self.column}: {self.reason}'


@dataclass
class LoadedCsv:
    """Parsed CSV content."""

    path: Path
    header: list[str]
    rows: list[tuple[int, list[str]]]


@dataclass(frozen=True)
class FoldStats:
    """Per-fold pass/fail/not_reached statistics."""

    passed: int
    failed: int
    reached: int
    not_reached: int

    @property
    def rate(self) -> float | None:
        return (self.passed / self.reached) if self.reached > 0 else None


@dataclass(frozen=True)
class GroupSummary:
    """Aggregated summary metrics for one evaluation group."""

    stage: str
    task: str
    round: str
    model: str
    condition: str
    task_def_ver: str
    n: int
    k: int
    success_rate: float | None
    wilson_low: float
    wilson_high: float
    folds: dict[str, FoldStats]
    mean_edge_err_left_mm: float | None
    mean_edge_err_right_mm: float | None
    mean_edge_err_mm: float | None
    mean_duration_all_s: float | None
    mean_duration_success_s: float | None
    fail_counts: dict[str, int]
    gate_code: str
    gate_label: str


def schema_headers(kind: str) -> list[str]:
    """Return ordered column names for a schema kind."""
    return [col.name for col in SCHEMAS[kind]]


def detect_kind(header: Sequence[str], path: Path | None = None) -> str | None:
    """Infer CSV schema kind from header names (with filename tie-breaking)."""
    header_list = list(header)
    for kind in SCHEMAS:
        if header_list == schema_headers(kind):
            return kind

    header_set = set(header_list)
    for kind in SCHEMAS:
        if header_set == set(schema_headers(kind)):
            return kind

    stem = path.stem.lower() if path is not None else ''
    best_kind: str | None = None
    best_score = (0, 0.0, 0)
    for kind in SCHEMAS:
        expected = set(schema_headers(kind))
        overlap = len(header_set & expected)
        if overlap < 3 or overlap * 2 < len(expected):
            continue
        jaccard = overlap / len(header_set | expected)
        name_hint = 1 if (
            (kind == 'towel_trials_motors' and 'motor' in stem)
            or (kind == 'towel_trials' and 'towel_trials' in stem and 'motor' not in stem)
            or (kind == 'demo_log' and 'demo_log' in stem)
            or (kind == 'models' and 'model' in stem)
            or (kind == 'eval' and kind not in ('towel_trials', 'towel_trials_motors', 'demo_log', 'models'))
        ) else 0
        score = (overlap, jaccard, name_hint)
        if score > best_score:
            best_score = score
            best_kind = kind
    return best_kind


def _load_csv(path: Path) -> tuple[LoadedCsv | None, list[ValidationError]]:
    errors: list[ValidationError] = []
    path_str = str(path)
    try:
        raw_text = path.read_text(encoding='utf-8')
    except (OSError, UnicodeDecodeError) as exc:
        return None, [ValidationError(path_str, 1, 'file', f'파일을 읽을 수 없음 ({exc})')]

    if raw_text.startswith('\ufeff'):
        errors.append(ValidationError(path_str, 1, 'header', 'UTF-8 BOM은 허용되지 않음'))
        raw_text = raw_text.lstrip('\ufeff')

    reader = csv.reader(raw_text.splitlines())
    try:
        header = next(reader)
    except StopIteration:
        errors.append(ValidationError(path_str, 1, 'header', '파일이 비어 있음'))
        return None, errors

    rows: list[tuple[int, list[str]]] = []
    for line_no, row in enumerate(reader, start=2):
        rows.append((line_no, row))
    return LoadedCsv(path=path, header=header, rows=rows), errors


def _check_public_repo_cell(value: str) -> str | None:
    for pattern, reason in _PUBLIC_FORBIDDEN_PATTERNS:
        if pattern.search(value):
            return reason
    return None


def _is_relative_repo_or_data_path(value: str) -> str | None:
    if value.startswith('/') or value.startswith('~') or value.startswith('\\'):
        return '상대 경로만 허용됨(절대 경로·홈 경로 금지)'
    if re.match(r'^[A-Za-z]:', value):
        return '상대 경로만 허용됨(드라이브 경로 금지)'
    if '\\' in value:
        return '경로 구분자는 /만 사용해야 함'
    if '://' in value:
        return 'URL은 허용되지 않음'
    parts = value.split('/')
    if any(part == '..' for part in parts):
        return '상위 디렉터리(..) 이동은 허용되지 않음'
    return None


def _validate_cell(col: ColumnSpec, value: str) -> str | None:
    public_err = _check_public_repo_cell(value)
    if public_err is not None:
        return public_err

    if value == '':
        return None if col.allow_empty else '빈 칸은 허용되지 않음'

    if value.strip() == '' and col.name != 'note':
        return '공백만 있는 값은 허용되지 않음'

    if value == 'na':
        if col.allow_na or 'na' in col.choices or col.name == 'note':
            return None
        return 'na는 허용되지 않음'

    kind = col.kind
    if kind == 'ascii_str':
        if not _ASCII_NONWS_RE.match(value):
            return '공백 없는 출력 가능 ASCII 문자열이어야 함'
    elif kind == 'str':
        return None
    elif kind == 'iso8601':
        if not _ISO8601_RE.match(value):
            return '시간대를 포함한 ISO 8601 시각이어야 함'
        try:
            dt = datetime.fromisoformat(value)
        except ValueError:
            return '올바른 ISO 8601 시각이 아님'
        if dt.tzinfo is None:
            return '시간대 정보가 없음'
    elif kind == 'enum':
        if value not in col.choices:
            return f'허용되지 않는 값 ({value!r})'
    elif kind == 'float':
        if not _FLOAT_RE.match(value):
            return '실수 형식이어야 함'
        if not math.isfinite(float(value)):
            return '유한한 실수여야 함'
    elif kind == 'nonneg_float':
        if not _NONNEG_FLOAT_RE.match(value):
            return '0 이상 실수여야 함'
        num = float(value)
        if not math.isfinite(num) or num < 0.0:
            return '0 이상 유한 실수여야 함'
    elif kind == 'nonneg_int':
        if not _INT_RE.match(value):
            return '0 이상 정수여야 함'
    elif kind == 'pos_int':
        if not _INT_RE.match(value) or int(value) < 1:
            return '1 이상 정수여야 함'
    elif kind == 'rel_path':
        return _is_relative_repo_or_data_path(value)
    elif kind == 'hub_repo':
        if value == 'local_only':
            return None
        if not _HUB_REPO_RE.match(value):
            return '<owner>/<repo>, local_only, 빈 칸 중 하나여야 함'
        owner, repo = value.split('/', 1)
        if owner in ('.', '..') or repo in ('.', '..'):
            return '올바른 <owner>/<repo> 형식이 아님'
    elif kind == 'discard_reasons':
        if value == 'none':
            return None
        items = value.split(';')
        for item in items:
            m = _DISCARD_ITEM_RE.match(item)
            if not m or int(m.group(2)) < 1:
                return 'none 또는 <사유>:<1이상정수>의 세미콜론 목록이어야 함'
    return None


def _parse_int(value: str) -> int | None:
    if _INT_RE.match(value):
        return int(value)
    return None


def _parse_float(value: str) -> float | None:
    if _FLOAT_RE.match(value):
        num = float(value)
        if math.isfinite(num):
            return num
    return None


def _resolve_reference_ids(
    explicit_path: Path | None,
    loaded_by_kind: list[tuple[Path, str, LoadedCsv]],
    target_kind: str,
    default_filename: str,
    id_column: str,
    source_file: Path,
) -> tuple[set[str] | None, str | None]:
    """Locate and extract reference IDs (trial_id or model) for cross-file checks."""
    ref_csv: LoadedCsv | None = None
    ref_path: Path | None = None

    if explicit_path is not None:
        ref_path = explicit_path
        for p, _, parsed in loaded_by_kind:
            if p.resolve() == explicit_path.resolve():
                ref_csv = parsed
                break
        if ref_csv is None:
            parsed, errs = _load_csv(explicit_path)
            if parsed is None:
                msg = errs[0].reason if errs else '파일을 읽을 수 없음'
                return None, f'참조 파일 오류({explicit_path}): {msg}'
            ref_csv = parsed
    else:
        for p, k, parsed in loaded_by_kind:
            if k == target_kind:
                ref_path = p
                ref_csv = parsed
                break
        if ref_csv is None:
            candidate = source_file.parent / default_filename
            if candidate.is_file():
                ref_path = candidate
                parsed, errs = _load_csv(candidate)
                if parsed is None:
                    msg = errs[0].reason if errs else '파일을 읽을 수 없음'
                    return None, f'참조 파일 오류({candidate}): {msg}'
                ref_csv = parsed

    if ref_csv is None or ref_path is None:
        return None, f'참조할 {default_filename} 파일을 찾을 수 없음'

    if id_column not in ref_csv.header:
        return None, f'참조 파일({ref_path})에 {id_column} 열이 없음'

    idx = ref_csv.header.index(id_column)
    ids: set[str] = set()
    for _, row in ref_csv.rows:
        if len(row) == len(ref_csv.header) and row[idx] != '':
            ids.add(row[idx])
    return ids, None


def _validate_header(path_str: str, actual: list[str], expected: list[str]) -> list[ValidationError]:
    errors: list[ValidationError] = []
    seen: set[str] = set()
    dups: list[str] = []
    for name in actual:
        if name in seen and name not in dups:
            dups.append(name)
        seen.add(name)
    for name in dups:
        errors.append(ValidationError(path_str, 1, name, '중복된 열 이름'))

    missing = [name for name in expected if name not in seen]
    for name in missing:
        errors.append(ValidationError(path_str, 1, name, '필수 열이 누락됨'))

    expected_set = set(expected)
    extra = [name for name in actual if name not in expected_set]
    for name in extra:
        errors.append(ValidationError(path_str, 1, name, '정의되지 않은 열'))

    if not dups and not missing and not extra and actual != expected:
        errors.append(ValidationError(path_str, 1, 'header', '열 순서가 명세와 다름'))
    return errors


def _validate_motors_row(
    path_str: str,
    line_no: int,
    row_map: dict[str, str],
    seen_keys: set[tuple[str, str, str, str]],
    valid_trial_ids: set[str] | None,
) -> list[ValidationError]:
    errors: list[ValidationError] = []
    trial_id = row_map.get('trial_id', '')
    set_name = row_map.get('set', '')
    arm = row_map.get('arm', '')
    joint = row_map.get('joint', '')

    if valid_trial_ids is not None and trial_id and trial_id not in valid_trial_ids:
        errors.append(
            ValidationError(path_str, line_no, 'trial_id', f'towel_trials.csv에 없는 trial_id ({trial_id})')
        )

    if trial_id and set_name and arm and joint:
        key = (trial_id, set_name, arm, joint)
        if key in seen_keys:
            errors.append(
                ValidationError(
                    path_str,
                    line_no,
                    'joint',
                    f'중복된 (trial_id, set, arm, joint) 조합: {key}',
                )
            )
        else:
            seen_keys.add(key)

    max_load = row_map.get('max_load_pct')
    max_curr = row_map.get('max_current_ma')
    if arm == 'follower' and joint in XL430_JOINTS:
        if max_load == 'na':
            errors.append(ValidationError(path_str, line_no, 'max_load_pct', '팔로워 XL430 관절에는 na를 쓸 수 없음'))
        if max_curr is not None and max_curr != 'na':
            errors.append(ValidationError(path_str, line_no, 'max_current_ma', '팔로워 XL430 관절의 max_current_ma는 na여야 함'))
    elif arm == 'follower' and joint in XL330_JOINTS:
        if max_load is not None and max_load != 'na':
            errors.append(ValidationError(path_str, line_no, 'max_load_pct', '팔로워 XL330 관절의 max_load_pct는 na여야 함'))
        if max_curr == 'na':
            errors.append(ValidationError(path_str, line_no, 'max_current_ma', '팔로워 XL330 관절에는 na를 쓸 수 없음'))
    elif arm == 'leader':
        if max_load is not None and max_load != 'na':
            errors.append(ValidationError(path_str, line_no, 'max_load_pct', '리더 관절의 max_load_pct는 na여야 함'))
        if max_curr is not None and max_curr != 'na':
            errors.append(ValidationError(path_str, line_no, 'max_current_ma', '리더 관절의 max_current_ma는 na여야 함'))

    start_temp = row_map.get('start_temp_c', '')
    start_time = row_map.get('start_temp_time', '')
    if bool(start_temp) != bool(start_time):
        missing_col = 'start_temp_time' if start_temp else 'start_temp_c'
        errors.append(
            ValidationError(path_str, line_no, missing_col, 'start_temp_c와 start_temp_time은 함께 채우거나 비워야 함')
        )

    end_temp = row_map.get('end_temp_c', '')
    end_time = row_map.get('end_temp_time', '')
    if bool(end_temp) != bool(end_time):
        missing_col = 'end_temp_time' if end_temp else 'end_temp_c'
        errors.append(
            ValidationError(path_str, line_no, missing_col, 'end_temp_c와 end_temp_time은 함께 채우거나 비워야 함')
        )

    return errors


def _validate_demo_log_row(
    path_str: str,
    line_no: int,
    row_map: dict[str, str],
    cum_state: dict[str, tuple[int, float]],
) -> list[ValidationError]:
    errors: list[ValidationError] = []
    discarded = _parse_int(row_map.get('discarded_demos', ''))
    reasons = row_map.get('discard_reasons', '')
    if discarded is not None:
        if discarded == 0:
            if reasons != 'none':
                errors.append(
                    ValidationError(path_str, line_no, 'discard_reasons', 'discarded_demos가 0이면 none이어야 함')
                )
        else:
            if reasons == 'none':
                errors.append(
                    ValidationError(path_str, line_no, 'discard_reasons', 'discarded_demos가 1 이상이면 사유:건수를 적어야 함')
                )
            elif reasons != '':
                total = 0
                valid_format = True
                for item in reasons.split(';'):
                    m = _DISCARD_ITEM_RE.match(item)
                    if not m or int(m.group(2)) < 1:
                        valid_format = False
                        break
                    total += int(m.group(2))
                if valid_format and total != discarded:
                    errors.append(
                        ValidationError(
                            path_str,
                            line_no,
                            'discard_reasons',
                            f'버린 사유 건수 합({total})이 discarded_demos({discarded})와 다름',
                        )
                    )

    saved = _parse_int(row_map.get('saved_demos', ''))
    reject_only_raw = row_map.get('reject_only_demos', '')
    if saved is not None and reject_only_raw != '':
        reject_only = _parse_int(reject_only_raw)
        if reject_only is not None and reject_only > saved:
            errors.append(
                ValidationError(
                    path_str,
                    line_no,
                    'reject_only_demos',
                    f'reject_only_demos({reject_only})가 saved_demos({saved})보다 큼',
                )
            )

    task = row_map.get('task', '')
    if task in ('T1', 'T2'):
        prev_demos, prev_time = cum_state.get(task, (0, 0.0))
        cum_demos = _parse_int(row_map.get('cum_demos', ''))
        if saved is not None and cum_demos is not None:
            expected_demos = prev_demos + saved
            if cum_demos != expected_demos:
                errors.append(
                    ValidationError(
                        path_str,
                        line_no,
                        'cum_demos',
                        f'{task} 누적 시연 수 불일치(기대 {expected_demos}, 실제 {cum_demos})',
                    )
                )
            prev_demos = cum_demos

        session_s = _parse_float(row_map.get('session_s', ''))
        cum_time_s = _parse_float(row_map.get('cum_time_s', ''))
        if session_s is not None and cum_time_s is not None:
            expected_time = prev_time + session_s
            if abs(cum_time_s - expected_time) > CUM_TIME_TOL_S:
                errors.append(
                    ValidationError(
                        path_str,
                        line_no,
                        'cum_time_s',
                        f'{task} 누적 시연 시간 불일치(기대 {expected_time:.3f}, 실제 {cum_time_s:.3f})',
                    )
                )
            prev_time = cum_time_s

        cum_state[task] = (prev_demos, prev_time)

    return errors


def _validate_eval_row(
    path_str: str,
    line_no: int,
    row_map: dict[str, str],
    valid_models: set[str] | None,
) -> list[ValidationError]:
    errors: list[ValidationError] = []

    model = row_map.get('model', '')
    if valid_models is not None and model and model not in valid_models:
        errors.append(
            ValidationError(path_str, line_no, 'model', f'models.csv에 없는 model ({model})')
        )

    task = row_map.get('task', '')
    half_fold = row_map.get('half_fold', '')
    trifold_left = row_map.get('trifold_left', '')
    trifold_right = row_map.get('trifold_right', '')
    final_shape = row_map.get('final_shape', '')

    if task == 'T1':
        for col_name in ('trifold_left', 'trifold_right', 'final_shape', 'trifold_left_err_mm', 'trifold_right_err_mm'):
            if row_map.get(col_name) is not None and row_map.get(col_name) != 'na':
                errors.append(ValidationError(path_str, line_no, col_name, 'T1 과제에서는 na여야 함'))
    elif task == 'T2':
        for col_name in ('trifold_left', 'trifold_right', 'final_shape'):
            if row_map.get(col_name) == 'na':
                errors.append(ValidationError(path_str, line_no, col_name, 'T2 과제에서는 na를 쓸 수 없음'))

        blocked_by: str | None = None
        for col_name in FOLD_COLUMNS:
            val = row_map.get(col_name, '')
            if blocked_by is not None:
                if val in ('pass', 'fail'):
                    errors.append(
                        ValidationError(
                            path_str,
                            line_no,
                            col_name,
                            f'앞 접기({blocked_by})가 통과하지 못했으므로 not_reached여야 함',
                        )
                    )
            elif val in ('fail', 'not_reached'):
                blocked_by = col_name

    if half_fold == 'not_reached':
        for col_name in ('edge_err_left_mm', 'edge_err_right_mm'):
            if row_map.get(col_name) is not None and row_map.get(col_name) != 'na':
                errors.append(ValidationError(path_str, line_no, col_name, 'half_fold가 not_reached이면 na여야 함'))
    if trifold_left == 'not_reached':
        if row_map.get('trifold_left_err_mm') is not None and row_map.get('trifold_left_err_mm') != 'na':
            errors.append(
                ValidationError(path_str, line_no, 'trifold_left_err_mm', 'trifold_left가 not_reached이면 na여야 함')
            )
    if trifold_right == 'not_reached':
        if row_map.get('trifold_right_err_mm') is not None and row_map.get('trifold_right_err_mm') != 'na':
            errors.append(
                ValidationError(path_str, line_no, 'trifold_right_err_mm', 'trifold_right가 not_reached이면 na여야 함')
            )

    success = row_map.get('success', '')
    fail_category = row_map.get('fail_category', '')
    duration = _parse_float(row_map.get('duration_s', ''))
    hold_raw = row_map.get('guard_hold_count', '')
    stop_raw = row_map.get('guard_stop_count', '')
    hold_count = _parse_int(hold_raw)
    stop_count = _parse_int(stop_raw)

    if success == '1':
        if fail_category != 'none':
            errors.append(ValidationError(path_str, line_no, 'fail_category', 'success가 1이면 none이어야 함'))
        if duration is not None and duration > TRIAL_TIME_LIMIT_S:
            errors.append(
                ValidationError(
                    path_str,
                    line_no,
                    'duration_s',
                    f'소요 시간이 {TRIAL_TIME_LIMIT_S:g} s를 넘어 success가 1일 수 없음',
                )
            )
        if hold_raw == '' or (hold_count is not None and hold_count != 0):
            errors.append(ValidationError(path_str, line_no, 'guard_hold_count', 'success가 1이면 0이어야 함'))
        if stop_raw == '' or (stop_count is not None and stop_count != 0):
            errors.append(ValidationError(path_str, line_no, 'guard_stop_count', 'success가 1이면 0이어야 함'))

        required_folds = ('half_fold',) if task == 'T1' else FOLD_COLUMNS
        for col_name in required_folds:
            if row_map.get(col_name) != 'pass':
                errors.append(ValidationError(path_str, line_no, col_name, 'success가 1이면 pass여야 함'))
    elif success == '0':
        if fail_category == 'none':
            errors.append(ValidationError(path_str, line_no, 'fail_category', 'success가 0이면 실패 유형을 적어야 함'))
        if fail_category == 'guard_stop':
            total_guard = (hold_count or 0) + (stop_count or 0)
            if total_guard < 1:
                errors.append(
                    ValidationError(
                        path_str,
                        line_no,
                        'guard_stop_count',
                        'fail_category가 guard_stop이면 guard_hold_count와 guard_stop_count의 합이 1 이상이어야 함',
                    )
                )

    if row_map.get('stage') == '5' and row_map.get('condition') == 'default':
        if row_map.get('end_photo_top', '') == '':
            errors.append(
                ValidationError(
                    path_str,
                    line_no,
                    'end_photo_top',
                    'stage=5이고 condition=default이면 end_photo_top이 비어 있을 수 없음',
                )
            )

    return errors


def validate_files(
    paths: Sequence[Path],
    kind_override: str | None = None,
    trials_path: Path | None = None,
    models_path: Path | None = None,
) -> tuple[list[ValidationError], dict[Path, tuple[str, LoadedCsv]]]:
    """Validate one or more CSV files and return all errors plus parsed records."""
    errors: list[ValidationError] = []
    parsed_entries: list[tuple[Path, str, LoadedCsv]] = []
    by_path: dict[Path, tuple[str, LoadedCsv]] = {}

    for path in paths:
        loaded, load_errs = _load_csv(path)
        errors.extend(load_errs)
        if loaded is None:
            continue
        kind = kind_override if kind_override is not None else detect_kind(loaded.header, path)
        if kind is None:
            errors.append(ValidationError(str(path), 1, 'header', 'CSV 종류를 판별할 수 없음'))
            continue
        parsed_entries.append((path, kind, loaded))
        by_path[path] = (kind, loaded)

    for path, kind, loaded in parsed_entries:
        path_str = str(path)
        schema = SCHEMAS[kind]
        expected_names = [c.name for c in schema]
        errors.extend(_validate_header(path_str, loaded.header, expected_names))

        if not loaded.rows:
            errors.append(ValidationError(path_str, 1, 'rows', '데이터 행이 없음'))
            continue

        valid_trial_ids: set[str] | None = None
        if kind == 'towel_trials_motors':
            valid_trial_ids, ref_err = _resolve_reference_ids(
                trials_path, parsed_entries, 'towel_trials', 'towel_trials.csv', 'trial_id', path
            )
            if ref_err is not None:
                errors.append(ValidationError(path_str, 1, 'trial_id', ref_err))

        valid_models: set[str] | None = None
        if kind == 'eval':
            valid_models, ref_err = _resolve_reference_ids(
                models_path, parsed_entries, 'models', 'models.csv', 'model', path
            )
            if ref_err is not None:
                errors.append(ValidationError(path_str, 1, 'model', ref_err))

        col_specs_by_name = {c.name: c for c in schema}
        col_indices: dict[str, int] = {}
        for idx, col_name in enumerate(loaded.header):
            if col_name in col_specs_by_name and col_name not in col_indices:
                col_indices[col_name] = idx

        seen_unique: dict[str, set[str]] = {c.name: set() for c in schema if c.unique}
        seen_motor_keys: set[tuple[str, str, str, str]] = set()
        demo_cum_state: dict[str, tuple[int, float]] = {}

        for line_no, row in loaded.rows:
            if len(row) != len(loaded.header):
                errors.append(
                    ValidationError(
                        path_str,
                        line_no,
                        'row',
                        f'열 수 불일치(기대 {len(loaded.header)}, 실제 {len(row)})',
                    )
                )
                continue

            row_map: dict[str, str] = {}
            for col_name, idx in col_indices.items():
                val = row[idx]
                row_map[col_name] = val
                col_spec = col_specs_by_name[col_name]
                cell_err = _validate_cell(col_spec, val)
                if cell_err is not None:
                    errors.append(ValidationError(path_str, line_no, col_name, cell_err))
                elif col_spec.unique and val != '':
                    if val in seen_unique[col_name]:
                        errors.append(ValidationError(path_str, line_no, col_name, f'중복된 값 ({val})'))
                    else:
                        seen_unique[col_name].add(val)

            # Check public-repo rule on extra unknown columns as well.
            known_indices = set(col_indices.values())
            for idx, val in enumerate(row):
                if idx not in known_indices:
                    public_err = _check_public_repo_cell(val)
                    if public_err is not None:
                        col_label = loaded.header[idx] if idx < len(loaded.header) else f'col{idx + 1}'
                        errors.append(ValidationError(path_str, line_no, col_label, public_err))

            if kind == 'towel_trials_motors':
                errors.extend(
                    _validate_motors_row(path_str, line_no, row_map, seen_motor_keys, valid_trial_ids)
                )
            elif kind == 'demo_log':
                errors.extend(_validate_demo_log_row(path_str, line_no, row_map, demo_cum_state))
            elif kind == 'eval':
                errors.extend(_validate_eval_row(path_str, line_no, row_map, valid_models))

    return errors, by_path


def wilson_interval(k: int, n: int, z: float = WILSON_Z) -> tuple[float, float]:
    """Compute the Wilson score confidence interval for k successes in n trials."""
    if n < 0 or k < 0 or k > n:
        raise ValueError(f'Invalid counts: k={k}, n={n}')
    if n == 0:
        return (0.0, 1.0)
    p = k / n
    z2 = z * z
    denom = 1.0 + z2 / n
    center = (p + z2 / (2.0 * n)) / denom
    half = (z * math.sqrt(p * (1.0 - p) / n + z2 / (4.0 * n * n))) / denom
    return (max(0.0, center - half), min(1.0, center + half))


def evaluate_gate(stage: str, condition: str, k: int, n: int) -> tuple[str, str]:
    """Evaluate SPEC-400 REQ-REC-019 gate status for one group."""
    if stage == '3':
        return ('na', 'na')
    if stage == '4' and condition == 'default':
        if n == 20 and k >= 14:
            return ('pass', '충족 (4단계 14/20 이상)')
        return ('fail', f'미달 (4단계 기준 n=20, k>=14; 현재 {k}/{n})')
    if stage == '5' and condition == 'default':
        if n == 30 and k >= 21:
            return ('pass', '충족 (5단계 21/30 이상)')
        return ('fail', f'미달 (5단계 기준 n=30, k>=21; 현재 {k}/{n})')
    if stage == '5' and condition in ('ood_pose', 'new_towel', 'lighting'):
        if n == 10:
            return ('ood_ok', f'조건별 n=10 충족 ({k}/10)')
        return ('ood_incomplete', f'조건별 n=10 미달 (현재 n={n})')
    return ('na', 'na')


def _mean(values: Sequence[float]) -> float | None:
    return (sum(values) / len(values)) if values else None


def summarize_rows(rows: Iterable[dict[str, str]]) -> list[GroupSummary]:
    """Aggregate eval rows by (stage, task, round, model, condition, task_def_ver)."""
    grouped: dict[tuple[str, str, str, str, str, str], list[dict[str, str]]] = {}
    for row in rows:
        key = (
            row['stage'],
            row['task'],
            row['round'],
            row['model'],
            row['condition'],
            row['task_def_ver'],
        )
        grouped.setdefault(key, []).append(row)

    summaries: list[GroupSummary] = []
    for key in sorted(
        grouped,
        key=lambda k: (int(k[0]), k[1], int(k[2]), k[3], k[4], k[5]),
    ):
        stage, task, round_str, model, condition, task_def_ver = key
        items = grouped[key]
        n = len(items)
        k_succ = sum(1 for r in items if r['success'] == '1')
        success_rate = (k_succ / n) if n > 0 else None
        w_low, w_high = wilson_interval(k_succ, n)

        folds: dict[str, FoldStats] = {}
        for col in FOLD_COLUMNS:
            passed = sum(1 for r in items if r[col] == 'pass')
            failed = sum(1 for r in items if r[col] == 'fail')
            not_reached = sum(1 for r in items if r[col] == 'not_reached')
            folds[col] = FoldStats(
                passed=passed,
                failed=failed,
                reached=passed + failed,
                not_reached=not_reached,
            )

        left_errs: list[float] = []
        right_errs: list[float] = []
        all_durations: list[float] = []
        succ_durations: list[float] = []
        fail_counts_raw: dict[str, int] = {}

        for r in items:
            if r['edge_err_left_mm'] not in ('', 'na'):
                left_errs.append(float(r['edge_err_left_mm']))
            if r['edge_err_right_mm'] not in ('', 'na'):
                right_errs.append(float(r['edge_err_right_mm']))
            dur = float(r['duration_s'])
            all_durations.append(dur)
            if r['success'] == '1':
                succ_durations.append(dur)
            else:
                cat = r['fail_category']
                fail_counts_raw[cat] = fail_counts_raw.get(cat, 0) + 1

        fail_counts = {
            cat: fail_counts_raw[cat]
            for cat in FAIL_CATEGORIES
            if cat != 'none' and fail_counts_raw.get(cat, 0) > 0
        }
        gate_code, gate_label = evaluate_gate(stage, condition, k_succ, n)

        summaries.append(
            GroupSummary(
                stage=stage,
                task=task,
                round=round_str,
                model=model,
                condition=condition,
                task_def_ver=task_def_ver,
                n=n,
                k=k_succ,
                success_rate=success_rate,
                wilson_low=w_low,
                wilson_high=w_high,
                folds=folds,
                mean_edge_err_left_mm=_mean(left_errs),
                mean_edge_err_right_mm=_mean(right_errs),
                mean_edge_err_mm=_mean(left_errs + right_errs),
                mean_duration_all_s=_mean(all_durations),
                mean_duration_success_s=_mean(succ_durations),
                fail_counts=fail_counts,
                gate_code=gate_code,
                gate_label=gate_label,
            )
        )
    return summaries


def _fmt_float(val: float | None, suffix: str = '') -> str:
    return f'{val:.2f}{suffix}' if val is not None else 'na'


def format_summary(groups: Sequence[GroupSummary]) -> str:
    """Format group summaries as a readable Korean report."""
    if not groups:
        return '요약할 평가 행이 없습니다.'
    lines: list[str] = []
    for idx, g in enumerate(groups):
        if idx > 0:
            lines.append('')
        rate_str = f'{g.success_rate * 100:.1f}%' if g.success_rate is not None else 'na'
        lines.append(
            f'[stage={g.stage} task={g.task} round={g.round} model={g.model} '
            f'condition={g.condition} task_def_ver={g.task_def_ver}]'
        )
        lines.append(
            f'  성공: {g.k}/{g.n} ({rate_str}), '
            f'95% Wilson 구간: {g.wilson_low * 100:.1f}~{g.wilson_high * 100:.1f}% '
            f'[{g.wilson_low:.4f}, {g.wilson_high:.4f}]'
        )
        fold_parts: list[str] = []
        for col in FOLD_COLUMNS:
            fs = g.folds[col]
            if fs.reached > 0 and fs.rate is not None:
                fold_parts.append(
                    f'{col}: {fs.passed}/{fs.reached} ({fs.rate * 100:.1f}%, 미도달 {fs.not_reached})'
                )
            else:
                fold_parts.append(f'{col}: na (미도달 {fs.not_reached})')
        lines.append('  접기별 통과율: ' + ' | '.join(fold_parts))
        lines.append(
            '  평균 어긋남(mm): '
            f'왼쪽={_fmt_float(g.mean_edge_err_left_mm)}, '
            f'오른쪽={_fmt_float(g.mean_edge_err_right_mm)}, '
            f'양 끝 합산={_fmt_float(g.mean_edge_err_mm)}'
        )
        lines.append(
            '  평균 소요 시간(s): '
            f'전체={_fmt_float(g.mean_duration_all_s)}, '
            f'성공={_fmt_float(g.mean_duration_success_s)}'
        )
        if g.fail_counts:
            fail_str = ', '.join(f'{cat}={cnt}' for cat, cnt in g.fail_counts.items())
        else:
            fail_str = '없음'
        lines.append(f'  실패 유형 수: {fail_str}')
        lines.append(f'  관문 판정: {g.gate_label}')
    return '\n'.join(lines)


def find_repo_record_csvs(repo_root: Path) -> list[Path]:
    """Find repository record CSVs under docs/ and eval/, excluding docs/templates/."""
    templates_dir = (repo_root / 'docs' / 'templates').resolve()
    results: list[Path] = []
    for base_name in ('docs', 'eval'):
        base = repo_root / base_name
        if not base.is_dir():
            continue
        for csv_path in sorted(base.rglob('*.csv')):
            resolved = csv_path.resolve()
            if resolved == templates_dir or templates_dir in resolved.parents:
                continue
            results.append(csv_path)
    return results


def _cmd_validate(args: argparse.Namespace) -> int:
    paths = [Path(p) for p in args.files]
    trials_path = Path(args.trials) if args.trials else None
    models_path = Path(args.models) if args.models else None
    errors, _ = validate_files(
        paths,
        kind_override=args.kind,
        trials_path=trials_path,
        models_path=models_path,
    )
    if errors:
        for err in errors:
            print(err.format())
        return 1
    return 0


def _cmd_summary(args: argparse.Namespace) -> int:
    paths = [Path(p) for p in args.files]
    models_path = Path(args.models) if args.models else None
    errors, parsed = validate_files(
        paths,
        kind_override='eval',
        models_path=models_path,
    )
    if errors:
        for err in errors:
            print(err.format())
        return 1

    all_rows: list[dict[str, str]] = []
    for path in paths:
        _, loaded = parsed[path]
        header = loaded.header
        for _, row in loaded.rows:
            all_rows.append(dict(zip(header, row)))

    summaries = summarize_rows(all_rows)
    print(format_summary(summaries))
    return 0


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description='OMX 측정·시연·모델·평가 기록 CSV 검증 및 요약 도구'
    )
    sub = parser.add_subparsers(dest='command', required=True)

    p_val = sub.add_parser('validate', help='기록 CSV 형식과 일관성을 검증한다')
    p_val.add_argument('files', nargs='+', help='검증할 CSV 파일 경로')
    p_val.add_argument(
        '--kind',
        choices=tuple(SCHEMAS.keys()),
        help='CSV 종류를 직접 지정한다',
    )
    p_val.add_argument('--trials', help='towel_trials_motors 검증에 쓸 towel_trials.csv 경로')
    p_val.add_argument('--models', help='eval 검증에 쓸 models.csv 경로')

    p_sum = sub.add_parser('summary', help='eval CSV를 검증한 뒤 묶음별 지표를 요약한다')
    p_sum.add_argument('files', nargs='+', help='요약할 eval CSV 파일 경로')
    p_sum.add_argument('--models', help='eval 검증에 쓸 models.csv 경로')
    return parser


def main(argv: Sequence[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    if args.command == 'validate':
        return _cmd_validate(args)
    if args.command == 'summary':
        return _cmd_summary(args)
    return 1


if __name__ == '__main__':
    sys.exit(main())
