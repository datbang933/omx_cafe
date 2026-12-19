"""Distances between the capsules of two arms."""
import numpy as np

_EPS = 1e-12
_CHUNK = 50000   # capsule pairs compared at once


def segment_distance(p1, q1, p2, q2):
    """Closest distance between segments p1-q1 and p2-q2 (broadcast over leading axes)."""
    d1 = q1 - p1
    d2 = q2 - p2
    r = p1 - p2
    a = np.einsum('...i,...i->...', d1, d1)
    e = np.einsum('...i,...i->...', d2, d2)
    f = np.einsum('...i,...i->...', d2, r)
    c = np.einsum('...i,...i->...', d1, r)
    b = np.einsum('...i,...i->...', d1, d2)
    a_ok = a > _EPS
    e_ok = e > _EPS
    safe_a = np.where(a_ok, a, 1.0)
    safe_e = np.where(e_ok, e, 1.0)
    denom = a * e - b * b
    s = np.where(denom > _EPS, np.clip((b * f - c * e) / np.where(denom > _EPS, denom, 1.0), 0, 1), 0.0)
    t = (b * s + f) / safe_e
    s = np.where(t < 0, np.clip(-c / safe_a, 0, 1), np.where(t > 1, np.clip((b - c) / safe_a, 0, 1), s))
    t = np.clip(t, 0, 1)
    # Degenerate segments (points).
    s = np.where(a_ok, np.where(e_ok, s, np.clip(-c / safe_a, 0, 1)), 0.0)
    t = np.where(e_ok, np.where(a_ok, t, np.clip(f / safe_e, 0, 1)), 0.0)
    gap = (p1 + d1 * s[..., None]) - (p2 + d2 * t[..., None])
    return np.sqrt(np.einsum('...i,...i->...', gap, gap))


def clearance(arm_a, q_a, arm_b, q_b):
    """Smallest gap between the surfaces of two arms over all pose pairs.

    q_a (Na, 6) and q_b (Nb, 6) are joint positions. Every pose of arm_a is
    compared with every pose of arm_b. Returns (gap, index into q_a, shape name
    of arm_a, shape name of arm_b). The two bases are not compared with each
    other because neither moves.
    """
    a1, a2 = arm_a.segments(q_a)            # (Na, Sa, 3)
    b1, b2 = arm_b.segments(q_b)            # (Nb, Sb, 3)
    radii = arm_a.radii[:, None] + arm_b.radii[None, :]
    both_fixed = arm_a.fixed[:, None] & arm_b.fixed[None, :]
    chunk = max(1, _CHUNK // max(1, b1.shape[0] * b1.shape[1] * a1.shape[1]))
    best = (np.inf, 0, arm_a.names[0], arm_b.names[0])
    for start in range(0, len(a1), chunk):
        d = segment_distance(
            a1[start:start + chunk, None, :, None], a2[start:start + chunk, None, :, None],
            b1[None, :, None, :], b2[None, :, None, :],
        ) - radii                           # (chunk, Nb, Sa, Sb)
        d[..., both_fixed] = np.inf
        flat = int(np.argmin(d))
        if d.flat[flat] < best[0]:
            ia, _, sa, sb = np.unravel_index(flat, d.shape)
            best = (float(d.flat[flat]), start + int(ia), arm_a.names[sa], arm_b.names[sb])
    return best
