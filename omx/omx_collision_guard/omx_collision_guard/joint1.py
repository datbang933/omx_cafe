"""Base joint (joint1) check, run before a follower moves by itself and before a leader is connected.

A value passes only when it is a finite number within LIMIT_DEG of the
working direction (joint1 = 0). The value is used as read and is not folded
into one turn, so a base that is a full turn off fails.
"""
import json
import math

JOINT1 = 'joint1'
LIMIT_DEG = 90.0
_EPSILON = 1e-9           # rad, so that exactly +-90 degrees passes

OUT_OF_RANGE = 'out_of_range'
NOT_FINITE = 'not_finite'
MISSING = 'missing'
GUARD_NOT_READY = 'guard_not_ready'
REASONS = {
    OUT_OF_RANGE: f'outside +-{LIMIT_DEG:.0f} deg',
    NOT_FINITE: 'not a finite number',
    MISSING: 'no joint state received',
    GUARD_NOT_READY: 'collision guard not ready',
}

BEFORE_START_POSE, BEFORE_LEADER, BEFORE_READY = 1, 2, 3
POINTS = {
    BEFORE_START_POSE: 'before the start pose',
    BEFORE_LEADER: 'before connecting the leader',
    BEFORE_READY: 'before the followers are reported ready',
}


def check(value, limit_deg=LIMIT_DEG):
    """None when value (rad) passes, else the reason."""
    if value is None:
        return MISSING
    try:
        value = float(value)
    except (TypeError, ValueError):
        return NOT_FINITE
    if not math.isfinite(value):
        return NOT_FINITE
    if abs(value) > math.radians(limit_deg) + _EPSILON:
        return OUT_OF_RANGE
    return None


def joint1_of(names, positions):
    """The joint1 position in a joint state, or None when it has none."""
    for name, position in zip(names, positions):
        if name == JOINT1:
            return position
    return None


class Failure:

    def __init__(self, set_name, role, reason, value=None, detail=None):
        self.set_name = set_name
        self.role = role          # leader, follower or guard
        self.reason = reason
        self.value = value        # rad as read, or None
        self.detail = detail

    def text(self):
        if self.role == 'guard':
            what = f'[{self.set_name}] collision guard'
        else:
            shown = 'none' if self.value is None else _degrees(self.value)
            what = f'[{self.set_name}] {self.role} joint1 {shown}'
        text = f'{what}: {REASONS[self.reason]}'
        return f'{text} ({self.detail})' if self.detail else text


def _degrees(value):
    try:
        value = float(value)
    except (TypeError, ValueError):
        return repr(value)
    return f'{math.degrees(value):.1f} deg' if math.isfinite(value) else str(value)


class Report:

    def __init__(self, point, failures):
        self.point = point
        self.failures = list(failures)
        # Before the start pose and before the ready notice no follower has
        # moved by itself, so every arm is turned off. Before the leader is
        # connected the follower is lifted in the start pose: it keeps its
        # torque and the person supports it before stopping.
        self.power_off_all = point in (BEFORE_START_POSE, BEFORE_READY)
        self.exit_code = 1 if self.failures else 0

    def lines(self, scope):
        if not self.failures:
            return [f'[{scope}] joint1 check passed {POINTS[self.point]}.']
        lines = [f.text() for f in self.failures]
        if self.power_off_all:
            lines.append(
                f'[{scope}] joint1 check failed {POINTS[self.point]}. '
                'Nothing moved. Every arm is turned off.')
        else:
            lines.append(
                f'[{scope}] joint1 check failed {POINTS[self.point]}. Leader not connected. '
                'Support the follower by hand and run ./omx stop.')
        return lines


def guard_problems(text, names):
    """Followers in names that a /collision_guard/state message does not report ready."""
    try:
        state = json.loads(text)
        followers = state['followers']
    except (ValueError, KeyError, TypeError):
        return {name: 'state message is not the expected JSON' for name in names}
    problems = {}
    for name in names:
        entry = followers.get(name) if isinstance(followers, dict) else None
        if not isinstance(entry, dict):
            problems[name] = 'not watched'
        elif entry.get('has_state') is not True:
            problems[name] = 'no valid joint states'
    return problems
