#!/usr/bin/env python3
"""Leader gripper -> follower gripper linear map (configs/sets.yaml leader_gripper_map).

The leader trigger and the follower gripper travel over different ranges, so an offset
alone cannot match both ends: one end of the follower would keep pushing against its
mechanical stop. The leader's command broadcaster computes, per joint,
    command = (reversed? -raw : raw) * scale + offset
(scales is added by patches/open_manipulator/0001-command-broadcaster-scales.patch).
This module turns the two measured ends into that scale and offset.

    leader_gripper_map:
      leader: [0.193, -2.313]   # leader joint_states gripper value: [fully closed, fully open]
      follower: [-0.10, 1.0]    # follower gripper command:          [closed, open]

The map is applied where the leader publishes its command, so teleoperation, the
recorded action and the policy all use follower gripper values.
"""

from __future__ import annotations

import math
from collections.abc import Mapping
from typing import Any

KEY = 'leader_gripper_map'
FOLLOWER_RANGE = (-0.5, 1.5)   # rad, sane follower gripper commands
MIN_LEADER_TRAVEL = 0.2        # rad between the leader's two measured ends
MAX_SCALE = 3.0


def _pair(value: Any, label: str) -> tuple[float, float]:
    if not isinstance(value, (list, tuple)) or len(value) != 2:
        raise ValueError(f'{label} must be [closed, open], got {value!r}')
    out = []
    for v in value:
        if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v):
            raise ValueError(f'{label} must hold two finite numbers, got {value!r}')
        out.append(float(v))
    return out[0], out[1]


def scale_offset(entry: Mapping[str, Any] | None, reversed_: bool) -> tuple[float, float] | None:
    """(scale, offset) for the leader gripper, or None when the set has no map."""
    if not isinstance(entry, Mapping) or KEY not in entry:
        return None
    m = entry[KEY]
    if not isinstance(m, Mapping):
        raise ValueError(f'{KEY} must have leader: and follower:, got {m!r}')
    l_closed, l_open = _pair(m.get('leader'), f'{KEY}.leader')
    f_closed, f_open = _pair(m.get('follower'), f'{KEY}.follower')
    lo, hi = FOLLOWER_RANGE
    if not (lo <= f_closed <= hi and lo <= f_open <= hi):
        raise ValueError(f'{KEY}.follower must lie within [{lo}, {hi}] rad, got {[f_closed, f_open]}')
    if f_open <= f_closed:
        raise ValueError(f'{KEY}.follower: open ({f_open}) must be larger than closed ({f_closed}); '
                         'the follower gripper opens toward larger values')
    sign = -1.0 if reversed_ else 1.0
    v_closed, v_open = sign * l_closed, sign * l_open
    if abs(v_open - v_closed) < MIN_LEADER_TRAVEL:
        raise ValueError(f'{KEY}.leader: the two ends are less than {MIN_LEADER_TRAVEL} rad apart; '
                         'measure the leader fully closed and fully open')
    scale = (f_open - f_closed) / (v_open - v_closed)
    if not 0 < scale <= MAX_SCALE:
        raise ValueError(f'{KEY}: closing the leader would open the follower (scale {scale:.3f}); '
                         'check that leader: is [closed, open]')
    return scale, f_closed - scale * v_closed


def follower_command(raw: float, scale: float, offset: float, reversed_: bool) -> float:
    """The command the patched broadcaster sends for a leader reading (for checks and tests)."""
    return (-raw if reversed_ else raw) * scale + offset
