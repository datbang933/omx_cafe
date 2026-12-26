"""Settings of the CafeOS node, and grams asked -> cubes. No ROS, no arm."""
from __future__ import annotations

import math
import os

import yaml

CONFIG = os.path.join(os.path.dirname(os.path.dirname(os.path.realpath(__file__))), 'configs', 'cafeos.yaml')

# Error codes sent to CafeOS (besides those of cafe_common: CANCELLED, REQUEST_TIMEOUT, ...). README.md explains them.
UNSUPPORTED_TASK = 'UNSUPPORTED_TASK'
UNSUPPORTED_MATERIAL = 'UNSUPPORTED_MATERIAL'
QTY_NOT_SUPPORTED = 'QTY_NOT_SUPPORTED'
ICE_EMPTY = 'ICE_EMPTY'
ICE_UNKNOWN = 'ICE_UNKNOWN'
CUP_NOT_FOUND = 'CUP_NOT_FOUND'
PICK_REFUSED = 'PICK_REFUSED'
GRIP_FAILED = 'GRIP_FAILED'
PLACE_UNCONFIRMED = 'PLACE_UNCONFIRMED'
ARM_NOT_READY = 'ARM_NOT_READY'
ARM_NOT_CLEAR = 'ARM_NOT_CLEAR'
ARM_STOPPED = 'ARM_STOPPED'
ARM_TIMEOUT = 'ARM_TIMEOUT'
CANCELLED = 'CANCELLED'
INTERRUPTED = 'INTERRUPTED'
RECORD_FAILED = 'RECORD_FAILED'


class Refused(Exception):
    """A failure with a code for CafeOS and words for a person."""

    def __init__(self, code: str, detail: str = ''):
        super().__init__(f'{code}: {detail}' if detail else code)
        self.code, self.detail = code, detail


def load_config(path: str = CONFIG) -> dict:
    with open(path, encoding='utf-8') as f:
        cfg = yaml.safe_load(f)
    ice = cfg['ice']
    numbers = [ice['cube_g'], ice['max_cubes'], cfg['piles']['max'], cfg['piles']['max_high'],
               *(cfg['real'][k] for k in ('cube_timeout_s', 'check_timeout_s', 'clear_rad', 'bring_timeout_s'))]
    if any(isinstance(v, bool) or not isinstance(v, (int, float)) or v <= 0 for v in numbers):
        raise ValueError(f'{path}: 0보다 큰 수여야 하는 값이 있습니다: {numbers}')
    for g, n in ice['cubes_for_g'].items():
        if type(n) is not int or not 1 <= n <= ice['max_cubes']:
            raise ValueError(f'{path}: ice.cubes_for_g {g}: {n} (1~{ice["max_cubes"]} 개)')
    if not isinstance(ice['material'], str) or not isinstance(cfg['state_dir'], str):
        raise ValueError(f'{path}: ice.material, state_dir 는 문자열입니다')
    return cfg


def cubes_for(steps: list[dict], ice: dict) -> int:
    """How many cubes the steps of ADD ask for. Refused for anything this arm cannot give."""
    other = [s['material'] for s in steps if s['material'] != ice['material']]
    if other or len(steps) != 1:
        raise Refused(UNSUPPORTED_MATERIAL, f'{ice["material"]} 한 가지만 넣을 수 있습니다: {[s["material"] for s in steps]}')
    qty = steps[0]['qty']
    n = ice['cubes_for_g'].get(qty)
    if n is None:
        n = math.floor(qty / ice['cube_g'] + 0.5)
    if not 1 <= n <= ice['max_cubes']:
        raise Refused(QTY_NOT_SUPPORTED, f'{qty} g 은 큐브 {n}개입니다(가능: 1~{ice["max_cubes"]}개, 하나 {ice["cube_g"]} g)')
    return n


def used(placed: int, ice: dict) -> list[dict]:
    """What really went into the cup."""
    return [{'material': ice['material'], 'qty': placed * ice['cube_g'], 'unit': 'g'}]
