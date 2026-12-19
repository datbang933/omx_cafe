"""Decide which commands may reach the followers, and when to stop them.

Two checks run on every follower that is started:

* command: every trajectory for a follower is checked before it is passed on.
  The path from the follower's present pose through every point is compared
  with everything the other followers may occupy soon: their present pose,
  where they are heading, and the rest of their last accepted trajectory.
* monitor: the measured poses, carried forward by the present joint speeds,
  catch motion that did not come through the command check (the start pose
  uses the trajectory action). If the gap is about to fall below
  stop_clearance, every follower is held. Motion too slow to show up that way
  is caught once the measured gap falls drift below stop_clearance, or below
  where the last stop (or the first measurement) left it. That reference
  rises as the arms move apart.

A held follower takes commands again once a command starts within
rejoin_max_diff of its pose and passes the check, so it does not jump.

A follower whose latest joint state is not all finite numbers, or whose
joint1 is outside the range of joint1.check, takes no commands until that
clears; the other followers are still checked against its pose.

A command that never narrows the gap passes even when the arms are already
too close, so they can be held still or moved apart. Joint motion smaller than
velocity_deadband is not carried forward, so encoder noise does not stop arms
that stand still near each other.

Each set logs at most one message per LOG_PERIOD; a message that has to wait
is replaced by any newer one, so the log always ends with the present state.

clearance, stop_clearance, lookahead, velocity_deadband and drift come from
configs/guard.yaml (see layout.py).
"""
import collections
import math

import numpy as np

from . import joint1
from .distance import clearance
from .model import ARM_JOINTS, JOINTS

FOLLOW, HELD = 'follow', 'held'
SWEEP_STEP = 0.05          # rad between the poses checked along a path
APPROACH = 0.001           # m of predicted closing that counts as approaching
VELOCITY_WINDOW = 0.1      # s of joint states used to estimate joint speed
MAX_EXTRAPOLATION = 0.5    # rad a joint may be carried forward
PENDING_GRACE = 0.5        # s a trajectory is kept in full after its last point time
CONSISTENT = 0.02          # rad a follower may stray from the poses the guard passed on
STOP_REPEAT = 0.5          # s before the monitor may stop the arms again
RISE_SAMPLES = 10          # monitor samples whose smallest gap may raise that reference
LOG_PERIOD = 1.0           # s between repeated messages for one set
_ARM = len(ARM_JOINTS)


class Verdict:

    def __init__(self, forward, hold=None, message=None, reason=None):
        self.forward = forward
        self.hold = hold          # arm joint positions to hold, or None
        self.message = message    # text to log now, or None
        self.reason = reason      # why the command was not passed on


class Stop:

    def __init__(self, message, holds):
        self.message = message
        self.holds = holds        # {set name: arm joint positions}


class _Follower:

    def __init__(self):
        self.q = None
        self.time = None
        self.history = collections.deque()
        self.mode = HELD
        self.followed = False
        self.invalid = None       # why the latest joint state was not used, or None
        self.origin = None        # pose when the pending trajectory was passed on
        self.pending = []
        self.pending_until = 0.0
        self.last_log = -np.inf
        self.unsaid = None        # (warning, text) waiting for its turn to be logged


def _line(start, end):
    steps = max(1, int(np.ceil(np.max(np.abs(end - start)) / SWEEP_STEP)))
    return [start + (end - start) * k / steps for k in range(1, steps + 1)]


def path(waypoints):
    """Poses a follower passes on its way through the waypoints.

    Between two waypoints the joints may move together along a straight
    joint-space line (an interpolated trajectory), or each at the same motor
    speed until it arrives (a single point sent for immediate execution). Both
    are included.
    """
    waypoints = [np.asarray(w, float) for w in waypoints]
    poses = [waypoints[0]]
    for start, end in zip(waypoints, waypoints[1:]):
        poses += _line(start, end)
        delta = end - start
        corner = start
        for size in np.unique(np.abs(delta)):
            if size == 0:
                continue
            nxt = start + np.sign(delta) * np.minimum(np.abs(delta), size)
            poses += _line(corner, nxt)
            corner = nxt
    return np.array(poses)


class Arbiter:

    def __init__(self, layout, rejoin_max_diff, state_timeout=0.5):
        self.layout = layout
        self.arms = layout.arms
        self.rejoin_max_diff = rejoin_max_diff
        self.state_timeout = state_timeout
        self.followers = {name: _Follower() for name in self.arms}
        self.last_stop = -np.inf
        self.gap = None
        self.settled = {}         # {(a, b): measured gap below stop_clearance at the last stop}
        self.watched = set()      # pairs the monitor has measured
        self.recent = {}          # {(a, b): last RISE_SAMPLES measured gaps below stop_clearance}

    # ------------------------------------------------------------ state

    def joint_states(self, name, names, positions, now):
        """Take a joint state message. One without finite arm joint positions is ignored."""
        f = self.followers[name]
        index = {n: i for i, n in enumerate(names)}
        if any(j not in index or index[j] >= len(positions) for j in ARM_JOINTS):
            return
        q = np.array(f.q if f.q is not None else np.zeros(len(JOINTS)), float)
        for k, joint in enumerate(JOINTS):
            if joint in index and index[joint] < len(positions):
                if np.isfinite(positions[index[joint]]):
                    q[k] = positions[index[joint]]
                elif k < _ARM:
                    f.invalid = f'{joint} is not a finite number'
                    return
        f.q, f.time, f.invalid = q, now, None
        f.history.append((now, q))
        while len(f.history) > 2 and now - f.history[1][0] >= VELOCITY_WINDOW:
            f.history.popleft()

    def _stale(self, now):
        return [n for n, f in self.followers.items()
                if f.q is None or now - f.time > self.state_timeout]

    def _predicted(self, f, now):
        """Pose after lookahead seconds at the present joint speeds.

        While the follower is still within the poses of a trajectory the guard
        passed on, it is taken to stop where that trajectory ends.
        """
        q = f.q.copy()
        (t0, q0), (t1, q1) = f.history[0], f.history[-1]
        if t1 - t0 >= VELOCITY_WINDOW / 2:
            moved = np.where(np.abs(q1 - q0) > self.layout.velocity_deadband, q1 - q0, 0.0)
            step = moved / (t1 - t0) * self.layout.lookahead
            q[:_ARM] += np.clip(step[:_ARM], -MAX_EXTRAPOLATION, MAX_EXTRAPOLATION)
            if f.pending and now <= f.pending_until:
                known = np.array([f.origin] + f.pending)[:, :_ARM]
                low, high = known.min(0), known.max(0)
                if np.all((f.q[:_ARM] >= low - CONSISTENT) & (f.q[:_ARM] <= high + CONSISTENT)):
                    q[:_ARM] = np.clip(q[:_ARM], low, high)
        return q

    def _hold_here(self, f, now):
        """Record a hold at the present pose; the follower may still coast to its old targets."""
        active = f.pending and now <= f.pending_until
        if not active:
            f.origin, f.pending = f.q.copy(), []
        f.pending = f.pending + [f.q.copy()]
        f.pending_until = now + PENDING_GRACE
        f.mode = HELD

    def _envelope(self, name, now):
        """Poses a follower may occupy soon."""
        f = self.followers[name]
        poses = [path([f.q, self._predicted(f, now)])]
        if f.pending:
            ahead = f.pending if now <= f.pending_until else f.pending[-1:]
            poses.append(path([f.q] + list(ahead)))
        return np.concatenate(poses)

    # ------------------------------------------------------------ commands

    def command(self, name, joint_names, points, now):
        """Check one trajectory for follower name.

        points is a list of (positions, seconds from start) in joint_names order.
        """
        f = self.followers[name]
        stale = self._stale(now)
        if stale:
            return self._block(name, now, f'no joint states from {", ".join(stale)}')
        problem = self._joint1_problem(name)
        if problem:
            return self._block(name, now, problem)
        unknown = [j for j in joint_names if j not in JOINTS]
        if unknown or not points:
            return self._block(name, now, f'trajectory has no points or unknown joints {unknown}')

        index = [JOINTS.index(j) for j in joint_names]
        last = f.pending[-1] if f.pending else f.q
        targets = []
        for positions, _ in points:
            if len(positions) != len(index):
                return self._block(name, now, 'trajectory point does not match its joint names')
            if not np.all(np.isfinite(positions)):
                return self._block(name, now, 'trajectory point has positions that are not numbers')
            pose = np.array(targets[-1] if targets else last, float)
            pose[index] = positions
            targets.append(pose)

        if f.mode == HELD:
            diff = targets[0][:_ARM] - f.q[:_ARM]
            far = {ARM_JOINTS[k]: d for k, d in enumerate(diff) if abs(d) > self.rejoin_max_diff}
            if far:
                text = ', '.join(f'{j} {d:+.2f} rad' for j, d in far.items())
                return self._block(
                    name, now,
                    f'bring the leader back to the follower pose. Leader minus follower: {text}')

        arm = self.arms[name]
        sweep = path([f.q] + targets)
        for other in self.arms:
            if other == name:
                continue
            envelope = self._envelope(other, now)
            gap, at, mine, theirs = clearance(arm, sweep, self.arms[other], envelope)
            if gap >= self.layout.clearance:
                continue
            if gap >= clearance(arm, f.q[None], self.arms[other], envelope)[0]:
                continue                     # never closer than now: hold still or move apart
            if gap > 0:
                reason = f'{name} {mine} would come within {gap * 1000:.0f} mm of {other} {theirs}'
            else:
                reason = f'{name} {mine} would hit {other} {theirs}'
            return self._block(name, now, reason)

        resumed = f.mode == HELD
        f.mode = FOLLOW
        f.origin = f.q.copy()
        f.pending = targets
        f.pending_until = now + max(t for _, t in points) + PENDING_GRACE
        message = None
        if resumed:
            text = f'{name} follows commands again' if f.followed else f'{name} follows commands'
            message = self._say(f, now, False, text)
        f.followed = True
        return Verdict(True, message=message)

    def _joint1_problem(self, name):
        f = self.followers[name]
        if f.invalid:
            return f'latest joint state of {name}: {f.invalid}'
        reason = joint1.check(f.q[0])
        if reason:
            return f'{name} joint1 {math.degrees(f.q[0]):.1f} deg is {joint1.REASONS[reason]}'
        return None

    def _block(self, name, now, reason):
        f = self.followers[name]
        hold = None
        if f.mode == FOLLOW and f.q is not None and now - f.time <= self.state_timeout:
            hold = f.q[:_ARM].copy()
            self._hold_here(f, now)
        f.mode = HELD
        message = self._say(f, now, True, f'{name} held: {reason}')
        return Verdict(False, hold=hold, message=message, reason=reason)

    # ------------------------------------------------------------ log

    def _say(self, f, now, warning, text):
        """Text to log now, or None when it has to wait for this set's next turn."""
        f.unsaid = (warning, text)
        said = self._due(f, now)
        return said[1] if said else None

    def _due(self, f, now):
        if f.unsaid is None or now - f.last_log < LOG_PERIOD:
            return None
        said, f.unsaid, f.last_log = f.unsaid, None, now
        return said

    def messages(self, now):
        """Waiting messages whose turn has come, as (warning, text)."""
        return [m for m in (self._due(f, now) for f in self.followers.values()) if m]

    # ------------------------------------------------------------ monitor

    def monitor(self, now):
        """Return a Stop when followers are about to come too close, else None."""
        stale = self._stale(now)
        live = [n for n in self.arms if n not in stale]
        gaps, stop, low = [], None, {}
        limit = self.layout.stop_clearance
        for i, a in enumerate(live):
            for b in live[i + 1:]:
                fa, fb = self.followers[a], self.followers[b]
                measured = clearance(self.arms[a], fa.q[None], self.arms[b], fb.q[None])[0]
                gap, _, mine, theirs = clearance(
                    self.arms[a], path([fa.q, self._predicted(fa, now)]),
                    self.arms[b], path([fb.q, self._predicted(fb, now)]))
                gaps.append(measured)
                if measured >= limit:
                    self.settled.pop((a, b), None)
                    self.recent.pop((a, b), None)
                else:
                    low[(a, b)] = measured
                    if (a, b) not in self.watched:
                        self.settled[(a, b)] = measured        # already this close when first seen
                    recent = self.recent.setdefault((a, b), collections.deque(maxlen=RISE_SAMPLES))
                    recent.append(measured)
                    if (a, b) in self.settled and len(recent) == RISE_SAMPLES:
                        self.settled[(a, b)] = max(self.settled[(a, b)], min(recent))
                self.watched.add((a, b))
                closing = gap < limit and gap < measured - APPROACH
                sinking = measured < self.settled.get((a, b), limit) - self.layout.drift
                if stop is None and (closing or sinking) and now - self.last_stop >= STOP_REPEAT:
                    stop = (f'{a} {mine} and {b} {theirs} are {measured * 1000:.0f} mm apart '
                            f'and closing')
        self.gap = min(gaps) if gaps else None
        if stop is None:
            return None
        self.last_stop = now
        self.settled.update(low)
        holds = {}
        for n in live:
            f = self.followers[n]
            holds[n] = f.q[:_ARM].copy()
            self._hold_here(f, now)
            f.unsaid, f.last_log = None, now
        return Stop(stop, holds)

    def status(self, now):
        """Gap and, per follower, mode, whether valid joint states arrive, and the joint1 verdict."""
        followers = {}
        for name, f in self.followers.items():
            fresh = f.q is not None and now - f.time <= self.state_timeout and f.invalid is None
            followers[name] = {
                'mode': f.mode,
                'has_state': bool(fresh),
                'joint1_ok': None if f.q is None else self._joint1_problem(name) is None,
            }
        gap = None if self.gap is None else round(float(self.gap), 4)
        return {'gap_m': gap, 'followers': followers}
