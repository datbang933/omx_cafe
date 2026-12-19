import json
import unittest

import numpy as np

from omx_collision_guard.arbiter import Arbiter
from omx_collision_guard.events import (
    HOLD,
    REJECT,
    STOP,
    TOPIC,
    event_for_stop,
    events_for_verdict,
    make_event,
    parse_event,
)
from omx_collision_guard.layout import Layout
from omx_collision_guard.model import Arm, JOINTS

FOLDED = np.array([0, -1.57, 1.57, 1.57, 0, 0.0])
REACH = np.zeros(6)


def blend(s):
    return FOLDED + s * (REACH - FOLDED)


def make_close_arbiter():
    arms = {
        'left': Arm('left', (0.0, 0, 0), 0.0),
        'right': Arm('right', (0.5, 0, 0), 180.0),
    }
    return Arbiter(Layout(arms, clearance=0.02, stop_clearance=0.01, lookahead=0.15), 3.0)


class EventsTest(unittest.TestCase):

    def test_tc_dua_013_01_collision_guard_events(self):
        """TC-DUA-013-01: emit per-verdict reject/hold/stop JSON events independent of log throttling."""
        self.assertEqual(TOPIC, '/collision_guard/events')

        raw = make_event(12.5, ['left'], REJECT, 'would hit right')
        parsed = parse_event(raw)
        self.assertEqual(
            parsed,
            {'time': 12.5, 'arms': ['left'], 'kind': REJECT, 'reason': 'would hit right'},
        )
        with self.assertRaises(ValueError):
            make_event(1.0, ['left'], STOP, 'only one arm')

        # 1) Rapid consecutive rejections on the same arm while _say throttles log messages
        arbiter = make_close_arbiter()
        arbiter.joint_states('left', JOINTS, list(blend(0.2)), 0.0)
        arbiter.joint_states('right', JOINTS, list(REACH), 0.0)

        first = arbiter.command('left', JOINTS, [(list(blend(0.2)), 0.0)], 0.0)
        self.assertTrue(first.forward)
        self.assertIsNotNone(first.message)  # starts 1.0 s log cooldown
        self.assertEqual(events_for_verdict(100.0, 'left', first), [])

        # Second call within < 1 s transitions FOLLOW -> HELD while verdict.message is None
        hold_verdict = arbiter.command('left', JOINTS, [(list(blend(0.5)), 0.0)], 0.01)
        self.assertFalse(hold_verdict.forward)
        self.assertIsNotNone(hold_verdict.hold)
        self.assertIsNone(hold_verdict.message)

        hold_events = [json.loads(item) for item in events_for_verdict(100.01, 'left', hold_verdict)]
        self.assertEqual(len(hold_events), 2)
        self.assertEqual(hold_events[0]['kind'], REJECT)
        self.assertEqual(hold_events[1]['kind'], HOLD)
        for ev in hold_events:
            self.assertEqual(ev['time'], 100.01)
            self.assertEqual(ev['arms'], ['left'])
            self.assertTrue(ev['reason'])

        # Rapid repeated rejections of the exact same reason still produce 1 reject event each
        rapid_events = []
        for k in range(3):
            t = 0.02 + 0.01 * k
            v = arbiter.command('left', JOINTS, [(list(blend(0.5)), 0.0)], t)
            self.assertFalse(v.forward)
            self.assertIsNone(v.hold)
            self.assertIsNone(v.message)
            rapid_events.extend(events_for_verdict(100.0 + t, 'left', v))
        self.assertEqual(len(rapid_events), 3)
        self.assertTrue(all(parse_event(e)['kind'] == REJECT for e in rapid_events))

        # 2) Two-arm monitor stop produces one stop event naming both arms
        mon_arbiter = make_close_arbiter()
        stop = None
        for k in range(200):
            t = k * 0.01
            s = min(0.45, 0.25 + 0.002 * k)
            mon_arbiter.joint_states('left', JOINTS, list(blend(s)), t)
            mon_arbiter.joint_states('right', JOINTS, list(REACH), t)
            stop = mon_arbiter.monitor(t)
            if stop is not None:
                stop_time = 200.0 + t
                break
        self.assertIsNotNone(stop)
        self.assertIsNone(event_for_stop(200.0, None))
        stop_json = event_for_stop(stop_time, stop)
        stop_event = parse_event(stop_json)
        self.assertEqual(stop_event['time'], stop_time)
        self.assertEqual(stop_event['kind'], STOP)
        self.assertEqual(stop_event['arms'], ['left', 'right'])
        self.assertEqual(stop_event['reason'], stop.message)


if __name__ == '__main__':
    unittest.main()
