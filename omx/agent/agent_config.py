"""Settings of the RUA agent runner (docs/plan/2026-12-21-rua-pick-place.md A0).

configs/agent.yaml if present, else configs/agent.example.yaml. A profile (R8a, R8b, R8c, ...)
switches roles on and off; values given in a profile replace the top level ones.
The API key is read from a file outside the repository whose permissions must be 600
(folder 700); nothing here prints or stores the key.
"""
from __future__ import annotations

import copy
import os
import re
import stat
from typing import Any

import yaml

AGENT_DIR = os.path.dirname(os.path.realpath(__file__))
REPO = os.path.dirname(AGENT_DIR)                       # omx/
CONFIG = os.path.join(REPO, 'configs', 'agent.yaml')
EXAMPLE = os.path.join(REPO, 'configs', 'agent.example.yaml')
SETS_FILE = os.path.join(REPO, 'configs', 'sets.yaml')
SKILL_CONFIG = os.path.join(REPO, 'configs', 'skill.yaml')
SKILL_EXAMPLE = os.path.join(REPO, 'configs', 'skill.example.yaml')

ROLES = ('single', 'planner', 'actor', 'evaluator', 'reflector')
LAYOUTS = ('single', 'split')
LIMIT_KEYS = ('max_tool_calls', 'max_llm_calls', 'trial_time_s', 'max_consecutive_failures',
              'tool_timeout_s', 'interrupt_wait_s', 'max_nudges', 'max_subtasks',
              'actor_steps_per_subtask', 'max_eval_disagreements')
PLACEHOLDER = re.compile(r'\{([a-z_]+)\}')       # {box_x} etc.; other braces stay as they are
IMAGE_KEYS = ('max_long_edge', 'jpeg_quality', 'memory_frames', 'auto_look_after_motion')


class ConfigError(Exception):
    """The settings are missing a value or have a wrong one."""


class KeyFileError(Exception):
    """The API key file is missing or not private; the runner does not start."""


def _merge(base: dict, over: dict) -> dict:
    out = copy.deepcopy(base)
    for key, value in (over or {}).items():
        if isinstance(value, dict) and isinstance(out.get(key), dict):
            out[key] = _merge(out[key], value)
        else:
            out[key] = copy.deepcopy(value)
    return out


def resolve(path: str | None, base: str = REPO) -> str | None:
    """~ expanded; a relative path is taken from omx/."""
    if path is None:
        return None
    path = os.path.expanduser(str(path))
    return path if os.path.isabs(path) else os.path.join(base, path)


def load_config(path: str | None = None, profile: str | None = None) -> dict[str, Any]:
    """Read the settings, apply the profile and check that every needed value is there."""
    path = path or (CONFIG if os.path.exists(CONFIG) else EXAMPLE)
    try:
        with open(path, encoding='utf-8') as f:
            raw = yaml.safe_load(f) or {}
    except (OSError, yaml.YAMLError) as exc:
        raise ConfigError(f'설정 파일을 읽을 수 없습니다: {path}: {exc}') from exc
    profiles = raw.pop('profiles', {}) or {}
    name = profile or raw.get('default_profile')
    if name:
        if name not in profiles:
            raise ConfigError(f'프로필 {name!r} 이 없습니다. 있는 것: {", ".join(sorted(profiles))}')
        cfg = _merge(raw, profiles[name])
    else:
        cfg = raw
    cfg['profile'] = name
    cfg['config_file'] = path
    check_config(cfg)
    return cfg


def check_config(cfg: dict) -> None:
    for key in ('task', 'layout', 'api_key_file', 'record_dir', 'omx_command', 'roles', 'limits',
                'images', 'tools', 'api'):
        if key not in cfg:
            raise ConfigError(f'설정에 {key} 가 없습니다')
    if cfg['layout'] not in LAYOUTS:
        raise ConfigError(f'layout 은 {LAYOUTS} 중 하나입니다: {cfg["layout"]!r}')
    need = ['single'] if cfg['layout'] == 'single' else ['planner', 'actor']
    if cfg.get('evaluator'):
        need.append('evaluator')
    for role in need:
        r = cfg['roles'].get(role)
        if not isinstance(r, dict):
            raise ConfigError(f'roles.{role} 가 없습니다')
        for key in ('model', 'max_tokens', 'prompt'):
            if not r.get(key):
                raise ConfigError(f'roles.{role}.{key} 가 없습니다')
        if not os.path.exists(resolve(r['prompt'])):
            raise ConfigError(f'roles.{role}.prompt 파일이 없습니다: {r["prompt"]}')
    for key in LIMIT_KEYS:
        value = cfg['limits'].get(key)
        if not isinstance(value, (int, float)) or isinstance(value, bool) or value <= 0:
            raise ConfigError(f'limits.{key} 는 양수여야 합니다: {value!r}')
    for key in IMAGE_KEYS:
        if key not in cfg['images']:
            raise ConfigError(f'images.{key} 가 없습니다')
    for section, keys in (('objects', OBJECT_KEYS), ('heights', HEIGHT_KEYS)):
        if not isinstance(cfg.get(section), dict):
            raise ConfigError(f'설정에 {section} 가 없습니다')
        for key in keys:
            value = cfg[section].get(key)
            pair = key in ('cup_distance_mm', 'approach_above_table_mm', 'grasp_above_table_mm')
            ok = (isinstance(value, list) and len(value) == 2 and value[0] <= value[1]) if pair \
                else isinstance(value, (int, float))
            if not ok or any(isinstance(v, bool) or not isinstance(v, (int, float)) or v < 0
                             for v in (value if isinstance(value, list) else [value])):
                raise ConfigError(f'{section}.{key} 는 {"[작은 값, 큰 값]" if pair else "0 이상 숫자"}입니다: {value!r}')
    if not isinstance(cfg['tools'], list) or not cfg['tools']:
        raise ConfigError('tools 는 도구 이름 목록입니다')


def role_names(cfg: dict) -> list[str]:
    """Roles a trial uses, in order of appearance."""
    roles = ['single'] if cfg['layout'] == 'single' else ['planner', 'actor']
    if cfg.get('evaluator'):
        roles.append('evaluator')
    return roles


def check_key_file(path: str) -> str:
    """Return the API key, or raise KeyFileError when the file is missing or not private.

    Rules: a regular file (not a link) of this user with mode 600, in a folder with mode 700,
    and not empty. The key is never part of an error message.
    """
    path = os.path.expanduser(path)
    folder = os.path.dirname(path) or '.'
    hint = 'omx/agent/README.md 「키 넣기」를 보세요'
    try:
        st = os.lstat(path)
    except FileNotFoundError:
        raise KeyFileError(f'API 키 파일이 없습니다: {path}. {hint}') from None
    except OSError as exc:
        raise KeyFileError(f'API 키 파일을 볼 수 없습니다: {path}: {exc.strerror}') from None
    if stat.S_ISLNK(st.st_mode):
        raise KeyFileError(f'API 키 파일이 링크입니다: {path}. 실제 파일을 두세요. {hint}')
    if not stat.S_ISREG(st.st_mode):
        raise KeyFileError(f'API 키 파일이 일반 파일이 아닙니다: {path}')
    if st.st_uid != os.getuid():
        raise KeyFileError(f'API 키 파일의 주인이 이 사용자가 아닙니다: {path}')
    mode = stat.S_IMODE(st.st_mode)
    if mode != 0o600:
        raise KeyFileError(f'API 키 파일 권한이 {mode:03o} 입니다. 600 이어야 합니다: chmod 600 {path}')
    folder_mode = stat.S_IMODE(os.stat(folder).st_mode)
    if folder_mode != 0o700:
        raise KeyFileError(f'API 키 폴더 권한이 {folder_mode:03o} 입니다. 700 이어야 합니다: chmod 700 {folder}')
    with open(path, encoding='utf-8') as f:
        key = f.read().strip()
    if not key or any(c.isspace() for c in key):
        raise KeyFileError(f'API 키 파일이 비었거나 한 줄 키가 아닙니다: {path}')
    return key


def default_set(cfg: dict, sets_file: str = SETS_FILE) -> str:
    """The set to use: cfg['set'], or the only set of sets.yaml."""
    if cfg.get('set'):
        return str(cfg['set'])
    try:
        with open(sets_file, encoding='utf-8') as f:
            sets = (yaml.safe_load(f) or {}).get('sets') or {}
    except (OSError, yaml.YAMLError) as exc:
        raise ConfigError(f'{sets_file} 를 읽을 수 없습니다: {exc}. --set 으로 세트를 주세요') from exc
    if len(sets) != 1:
        raise ConfigError(f'{sets_file} 에 세트가 {len(sets)}개입니다. --set 으로 하나를 고르세요: {", ".join(sets)}')
    return str(next(iter(sets)))


OBJECT_KEYS = ('cube_mm', 'cup_mouth_mm', 'cup_height_mm', 'cup_distance_mm')
HEIGHT_KEYS = ('approach_above_table_mm', 'grasp_above_table_mm', 'lift_above_table_mm', 'rim_clearance_mm',
               'release_span_mm', 'travel_above_rim_mm')


def _span(lo: float, hi: float | None = None) -> str:
    return '{:g}'.format(round(lo, 1)) if hi is None else '{:g}~{:g}'.format(round(lo, 1), round(hi, 1))


def height_values(table_z: float, objects: dict, heights: dict) -> dict[str, str]:
    """Grip point heights for the prompts, in the base frame (the z of move_to), from the table surface z.

    The cube is gripped at grasp_above_table_mm over the table, so while held its bottom is that much
    below the grip point. Released with its bottom rim_clearance_mm over the cup rim, the grip point is
    at rim + clearance + grasp height."""
    o, h = objects, heights
    rim = table_z + o['cup_height_mm']
    g_lo, g_hi = h['grasp_above_table_mm']
    a_lo, a_hi = h['approach_above_table_mm']
    rel = rim + h['rim_clearance_mm'] + g_lo
    return {
        'cube_mm': _span(o['cube_mm']), 'cup_mouth_mm': _span(o['cup_mouth_mm']),
        'cup_height_mm': _span(o['cup_height_mm']), 'cup_distance': _span(*o['cup_distance_mm']),
        'approach_z': _span(table_z + a_lo, table_z + a_hi), 'grasp_z': _span(table_z + g_lo, table_z + g_hi),
        'lift_z': _span(table_z + h['lift_above_table_mm']), 'cup_rim_z': _span(rim),
        'release_z': _span(rel, rel + h['release_span_mm']), 'travel_z': _span(rim + h['travel_above_rim_mm']),
        'grasp_above_table': _span(g_lo, g_hi), 'rim_clearance_mm': _span(h['rim_clearance_mm']),
        'travel_above_rim_mm': _span(h['travel_above_rim_mm']),
    }


def skill_values(path: str | None = None, objects: dict | None = None, heights: dict | None = None) -> dict[str, Any]:
    """Numbers of the low level tool's safety settings that the prompts quote, and (with objects and
    heights from the agent settings) the grip point heights in the base frame."""
    path = path or (SKILL_CONFIG if os.path.exists(SKILL_CONFIG) else SKILL_EXAMPLE)
    try:
        with open(path, encoding='utf-8') as f:
            s = yaml.safe_load(f) or {}
        box, move = s['box'], s['move']
        table_z = float(s['table']['z_mm'])
        out = {
            'box_x': '{:g}~{:g}'.format(*box['x_mm']), 'box_y': '{:g}~{:g}'.format(*box['y_mm']),
            'box_z': '{:g}~{:g}'.format(*box['z_mm']), 'box_r': '{:g}~{:g}'.format(*box['r_mm']),
            'box_z_base': _span(table_z + box['z_mm'][0], table_z + box['z_mm'][1]),
            'max_move_mm': '{:g}'.format(move['max_move_mm']),
            'table_z': '{:g}'.format(table_z),
        }
    except (OSError, KeyError, TypeError, IndexError, ValueError, yaml.YAMLError):
        return {}
    if objects and heights:
        try:
            out.update(height_values(table_z, objects, heights))
        except (KeyError, TypeError, ValueError):
            pass
    return out


def load_prompt(cfg: dict, role: str, extra: dict | None = None) -> str:
    """System prompt of a role: the common prompt, then the role's own, with {placeholders} filled."""
    parts = []
    if cfg.get('common_prompt'):
        with open(resolve(cfg['common_prompt']), encoding='utf-8') as f:
            parts.append(f.read().strip())
    with open(resolve(cfg['roles'][role]['prompt']), encoding='utf-8') as f:
        parts.append(f.read().strip())
    values = skill_values(objects=cfg.get('objects'), heights=cfg.get('heights'))
    values.update(extra or {})
    return PLACEHOLDER.sub(lambda m: str(values.get(m.group(1), m.group(0))), '\n\n'.join(parts))
