"""Automatic lap segmentation from a MotionInput (no track names: generic, traceable labels).

Rules (all thresholds are arguments, defaults documented here):
  * corner  : smoothed |yaw rate| rises above `enter_dps` (10 deg/s) and stays above `exit_dps` (6 deg/s) for >= `min_corner_s`
  * S-curve : consecutive corners of opposite sign separated by < `merge_gap_s` (1.5 s) merge into one segment,
              as long as the merged segment stays within `max_group_s` (10 s)
  * braking : longitudinal specific force below `brake_mps2` (-10 m/s^2) for >= `min_brake_s` outside corners
  * straight: everything else; pieces shorter than `min_piece_s` join the preceding segment
Corner speed class uses the minimum speed in the corner: slow < 130 km/h, medium < 200 km/h, else fast.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from ..motion_input import MotionInput


@dataclass
class Segment:
    t0: float
    t1: float
    kind: str      # "straight" | "braking" | "corner" | "s-curve"
    label: str


def _smooth(x, n):
    n = max(1, int(n))
    k = np.ones(n) / n
    return np.convolve(np.pad(x, (n // 2, n - 1 - n // 2), mode="edge"), k, mode="valid")


def _runs(mask):
    idx = np.flatnonzero(np.diff(np.concatenate([[0], mask.astype(int), [0]])))
    return list(zip(idx[0::2], idx[1::2]))


def segment_lap(mi: MotionInput, enter_dps=10.0, exit_dps=6.0, min_corner_s=0.8, merge_gap_s=1.5,
                max_group_s=10.0, brake_mps2=-10.0, min_brake_s=0.4, min_piece_s=1.0, slow_kmh=130.0, medium_kmh=200.0) -> list[Segment]:
    fs = mi.rate_hz
    r = np.degrees(_smooth(mi.r, 0.3 * fs))
    a = np.abs(r)
    # corners with hysteresis
    active = np.zeros(len(a), bool); on = False
    for i, v in enumerate(a):
        on = (v > enter_dps) or (on and v > exit_dps)
        active[i] = on
    corners = [(i0, i1) for i0, i1 in _runs(active) if (i1 - i0) / fs >= min_corner_s]
    # merge opposite-sign neighbours into S-curves
    groups: list[list[tuple[int, int]]] = []
    for c in corners:
        sign = np.sign(r[c[0]:c[1]].sum())
        if groups and (c[0] - groups[-1][-1][1]) / fs < merge_gap_s and (c[1] - groups[-1][0][0]) / fs <= max_group_s and sign != np.sign(r[groups[-1][-1][0]:groups[-1][-1][1]].sum()):
            groups[-1].append(c)
        else:
            groups.append([c])
    segs: list[tuple[int, int, str, str]] = []
    k = 0
    for g in groups:
        i0, i1 = g[0][0], g[-1][1]
        vmin = mi.v[i0:i1].min() * 3.6
        cls = "slow" if vmin < slow_kmh else "medium" if vmin < medium_kmh else "fast"
        k += 1
        if len(g) > 1:
            segs.append((i0, i1, "s-curve", f"Turns {k}-{k + len(g) - 1} S-curve, {cls}")); k += len(g) - 1
        else:
            segs.append((i0, i1, "corner", f"Turn {k} {cls}"))
    # fill the gaps: braking zones and straights
    out: list[tuple[int, int, str, str]] = []
    pos = 0
    def fill(a0, a1):
        if a1 <= a0: return
        brk = _runs(_smooth(mi.f_x[a0:a1], 0.2 * fs) < brake_mps2)
        brk = [(b0 + a0, b1 + a0) for b0, b1 in brk if (b1 - b0) / fs >= min_brake_s]
        p = a0
        for b0, b1 in brk:
            if b0 > p: out.append((p, b0, "straight", "Straight"))
            out.append((b0, b1, "braking", "Braking")); p = b1
        if a1 > p: out.append((p, a1, "straight", "Straight"))
    for s in segs:
        fill(pos, s[0]); out.append(s); pos = s[1]
    fill(pos, len(mi.t))
    # absorb very short pieces into the previous segment (keep corners)
    merged: list[list] = []
    for s in out:
        s = list(s)
        if merged and (s[1] - s[0]) / fs < min_piece_s and s[2] in ("straight", "braking"):
            merged[-1][1] = s[1]
        else:
            merged.append(s)
    # merge adjacent equal-kind straights/braking; first segment starts at t[0], last ends at t[-1]
    fin: list[list] = []
    for s in merged:
        if fin and fin[-1][2] == s[2] and s[2] in ("straight", "braking"):
            fin[-1][1] = s[1]
        else:
            fin.append(s)
    fin[0][0] = 0; fin[-1][1] = len(mi.t) - 1
    for a, b in zip(fin[:-1], fin[1:]): b[0] = a[1]
    return [Segment(float(mi.t[s[0]]), float(mi.t[min(s[1], len(mi.t) - 1)]), s[2], s[3]) for s in fin]
