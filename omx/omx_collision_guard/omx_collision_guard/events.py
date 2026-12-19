"""Pure JSON event builders for /collision_guard/events (SPEC-300 REQ-DUA-013)."""

from __future__ import annotations

import json
import math
from collections.abc import Iterable, Mapping, Sequence
from typing import Any

TOPIC = '/collision_guard/events'
REJECT = 'reject'
HOLD = 'hold'
STOP = 'stop'
KINDS: tuple[str, ...] = (REJECT, HOLD, STOP)

_KIND_SET = frozenset(KINDS)


def _validate_time(ros_time: Any) -> float:
    if isinstance(ros_time, bool) or ros_time is None:
        raise ValueError(f'event time must be a finite number: {ros_time!r}')
    try:
        t = float(ros_time)
    except (TypeError, ValueError) as exc:
        raise ValueError(f'event time must be a finite number: {ros_time!r}') from exc
    if not math.isfinite(t) or t < 0.0:
        raise ValueError(f'event time must be a finite non-negative number: {ros_time!r}')
    return t


def _normalize_arms(arms: str | Iterable[str], kind: str) -> list[str]:
    if isinstance(arms, str):
        items = [arms]
    elif isinstance(arms, bytes) or not isinstance(arms, Iterable):
        raise ValueError(f'event arms must be a set name or sequence of set names: {arms!r}')
    else:
        items = list(arms)

    cleaned: list[str] = []
    seen: set[str] = set()
    for item in items:
        if not isinstance(item, str) or not item.strip():
            raise ValueError(f'event arm name must be a non-empty string: {item!r}')
        name = item.strip()
        if name in seen:
            raise ValueError(f'duplicate arm name in event: {name!r}')
        seen.add(name)
        cleaned.append(name)

    if not cleaned:
        raise ValueError('event arms must contain at least one set name')
    if kind == STOP and len(cleaned) < 2:
        raise ValueError(f'stop event must name both arms, got: {cleaned!r}')
    return cleaned


def make_event(ros_time: float, arms: str | Iterable[str], kind: str, reason: str) -> str:
    """Serialize one collision guard event as a JSON string."""
    t = _validate_time(ros_time)
    if kind not in _KIND_SET:
        raise ValueError(f'unknown event kind {kind!r}; expected one of {KINDS}')
    if not isinstance(reason, str) or not reason.strip():
        raise ValueError(f'event reason must be a non-empty string: {reason!r}')
    arm_list = _normalize_arms(arms, kind)
    payload = {
        'time': t,
        'arms': arm_list,
        'kind': kind,
        'reason': reason.strip(),
    }
    return json.dumps(payload, ensure_ascii=False)


def events_for_verdict(ros_time: float, arm: str, verdict: Any) -> list[str]:
    """Build per-verdict JSON events regardless of Arbiter log throttling."""
    if verdict.forward:
        return []
    reason = getattr(verdict, 'reason', None) or getattr(verdict, 'message', None) or 'command rejected'
    events = [make_event(ros_time, [arm], REJECT, reason)]
    if getattr(verdict, 'hold', None) is not None:
        events.append(make_event(ros_time, [arm], HOLD, reason))
    return events


def event_for_stop(ros_time: float, stop: Any) -> str | None:
    """Build one JSON stop event covering both arms when Arbiter.monitor stops motion."""
    if stop is None:
        return None
    arms = list(stop.holds)
    return make_event(ros_time, arms, STOP, stop.message)


def parse_event(text: str) -> dict[str, Any]:
    """Parse and validate one JSON string from /collision_guard/events."""
    if not isinstance(text, str):
        raise ValueError('event payload must be a JSON string')
    try:
        data = json.loads(text)
    except ValueError as exc:
        raise ValueError(f'invalid event JSON: {exc}') from exc
    if not isinstance(data, Mapping):
        raise ValueError('event JSON must be an object')
    for key in ('time', 'arms', 'kind', 'reason'):
        if key not in data:
            raise ValueError(f'missing event field: {key}')
    arms = data['arms']
    if isinstance(arms, (str, bytes)) or not isinstance(arms, Sequence):
        raise ValueError(f'event arms must be a list of set names: {arms!r}')
    kind = data['kind']
    if kind not in _KIND_SET:
        raise ValueError(f'unknown event kind: {kind!r}')
    reason = data['reason']
    if not isinstance(reason, str) or not reason.strip():
        raise ValueError(f'event reason must be a non-empty string: {reason!r}')
    return {
        'time': _validate_time(data['time']),
        'arms': _normalize_arms(arms, kind),
        'kind': kind,
        'reason': reason.strip(),
    }
