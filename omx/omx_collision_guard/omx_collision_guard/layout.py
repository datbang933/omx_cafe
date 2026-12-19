"""Read configs/guard.yaml: where each follower stands and what it holds.

Lengths in the file are millimetres and angles are degrees.
"""
import itertools
import math
import os

import numpy as np
import yaml

from .model import Arm, Shape, WRIST, bowl_spheres

MM = 0.001
DEFAULTS = {'clearance': 20.0, 'stop_clearance': 10.0, 'lookahead': 0.15,
            'velocity_deadband': 0.3, 'drift': 3.0}
MIN_BASE_SPACING = 0.1   # two OMX bases cannot stand closer than this


class Layout:
    """Followers and limits, in metres, radians and seconds."""

    def __init__(self, arms, clearance, stop_clearance, lookahead,
                 velocity_deadband=np.radians(DEFAULTS['velocity_deadband']),
                 drift=DEFAULTS['drift'] * MM):
        self.arms = arms
        self.clearance = clearance
        self.stop_clearance = stop_clearance
        self.lookahead = lookahead
        self.velocity_deadband = velocity_deadband
        self.drift = drift


def _number(where, value, unit):
    """value as a finite float."""
    if isinstance(value, bool):
        raise ValueError(f'{where} must be a number in {unit}.')
    try:
        number = float(value)
    except (TypeError, ValueError):
        raise ValueError(f'{where} must be a number in {unit}.') from None
    if not math.isfinite(number):
        raise ValueError(f'{where} is {value}. It must be a finite number in {unit}.')
    return number


def _vector(where, value):
    if not isinstance(value, (list, tuple)) or len(value) != 3:
        raise ValueError(f'{where} must be [x, y, z] in mm.')
    return np.array([_number(where, v, 'mm') for v in value]) * MM


def _length(where, value, minimum=1.0):
    number = _number(where, value, 'mm')
    if number < minimum:
        raise ValueError(f'{where} is {number} mm. Lengths in this file are millimetres.')
    return number * MM


def _holds(set_name, items):
    shapes = []
    for index, item in enumerate(items or []):
        where = f'sets.{set_name}.holds[{index}]'
        if not isinstance(item, dict) or not item.get('name'):
            raise ValueError(f'{where} needs a name.')
        name = str(item['name'])
        kinds = [k for k in ('capsule', 'sphere', 'bowl') if k in item]
        if len(kinds) != 1 or not isinstance(item[kinds[0]], dict):
            raise ValueError(f'{where} needs exactly one of capsule, sphere or bowl.')
        spec = item[kinds[0]]
        if kinds[0] == 'capsule':
            shapes.append(Shape(
                name, WRIST, _vector(f'{where}.capsule.from', spec.get('from')),
                _vector(f'{where}.capsule.to', spec.get('to')),
                _length(f'{where}.capsule.radius', spec.get('radius'))))
        elif kinds[0] == 'sphere':
            center = _vector(f'{where}.sphere.center', spec.get('center'))
            shapes.append(Shape(
                name, WRIST, center, center, _length(f'{where}.sphere.radius', spec.get('radius'))))
        else:
            shapes += bowl_spheres(
                name, _vector(f'{where}.bowl.center', spec.get('center')),
                _length(f'{where}.bowl.rim_radius', spec.get('rim_radius')),
                _length(f'{where}.bowl.depth', spec.get('depth')),
                _length(f'{where}.bowl.sphere_radius', spec.get('sphere_radius', 10.0)))
    return shapes


def load(path, names=None):
    """Return the Layout for the sets in names (all sets in the file if None)."""
    if not os.path.isfile(path):
        raise ValueError(f'{path} not found.')
    with open(path, encoding='utf-8') as f:
        data = yaml.safe_load(f) or {}
    sets = data.get('sets')
    if not isinstance(sets, dict) or not sets:
        raise ValueError(f'{path}: "sets" must list the followers.')
    unknown = [k for k in data if k not in ('sets', *DEFAULTS)]
    if unknown:
        raise ValueError(f'{path}: unknown keys {unknown}.')
    names = list(sets) if names is None else list(names)
    missing = [n for n in names if n not in sets]
    if missing:
        raise ValueError(f'{path}: no entry for set {", ".join(missing)}.')

    arms = {}
    for name in names:
        entry = sets[name]
        if not isinstance(entry, dict) or 'base' not in entry or 'yaw' not in entry:
            raise ValueError(f'{path}: set "{name}" needs base and yaw.')
        extra = [k for k in entry if k not in ('base', 'yaw', 'holds')]
        if extra:
            raise ValueError(f'{path}: set "{name}" has unknown keys {extra}.')
        try:
            yaw = _number(f'sets.{name}.yaw', entry['yaw'], 'degrees')
        except ValueError as error:
            raise ValueError(f'{path}: {error}') from None
        arms[name] = Arm(
            name, _vector(f'sets.{name}.base', entry['base']), yaw,
            _holds(name, entry.get('holds')))

    settings = {k: data.get(k, v) for k, v in DEFAULTS.items()}
    clearance = _length('clearance', settings['clearance'], minimum=0.0)
    stop_clearance = _length('stop_clearance', settings['stop_clearance'], minimum=0.0)
    if stop_clearance > clearance:
        raise ValueError(f'{path}: stop_clearance must not be larger than clearance.')
    try:
        lookahead = _number('lookahead', settings['lookahead'], 'seconds')
    except ValueError as error:
        raise ValueError(f'{path}: {error}') from None
    if not 0.0 <= lookahead <= 1.0:
        raise ValueError(f'{path}: lookahead must be between 0 and 1 s.')
    try:
        deadband = _number('velocity_deadband', settings['velocity_deadband'], 'degrees')
    except ValueError as error:
        raise ValueError(f'{path}: {error}') from None
    if not 0.0 <= deadband <= 5.0:
        raise ValueError(f'{path}: velocity_deadband must be between 0 and 5 degrees.')
    drift = _length('drift', settings['drift'])
    if drift >= stop_clearance:
        raise ValueError(f'{path}: drift must be smaller than stop_clearance.')

    for a, b in itertools.combinations(arms.values(), 2):
        if np.linalg.norm(a.base[:2] - b.base[:2]) < MIN_BASE_SPACING:
            raise ValueError(
                f'{path}: the bases of {a.name} and {b.name} are less than '
                f'{MIN_BASE_SPACING / MM:.0f} mm apart. Check base (mm).')
    return Layout(arms, clearance, stop_clearance, lookahead, np.radians(deadband), drift)
