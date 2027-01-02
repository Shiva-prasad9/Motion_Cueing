"""Manoeuvre measures, comparing the simulator signal with the target (the scaled car signal), and the
signals behind them. All in physical units at the driver.

  peak ratio   largest simulator value / largest target value (1 = full peak reproduced)
  time shift   lag of best match within +-2 s; positive = the simulator is late
  correlation  Pearson correlation without any shift (1 = same shape, below 0 = opposite direction)
"""
from __future__ import annotations

import numpy as np

from ..motion_input import MotionInput
from .perception import simulator_motion, vehicle_motion

AXES = ("surge", "sway", "heave", "roll", "pitch", "yaw")
UNITS = ("m/s²", "m/s²", "m/s²", "°/s", "°/s", "°/s")
# below this target peak the car counts as not moving on that axis and no measures are given (ours)
NEGLIGIBLE = (0.1, 0.1, 0.1, 0.5, 0.5, 0.5)
# a jerk (ours, not a perception standard): the simulator signal changes faster than JERK_RATIO x the fastest change
# of the target on that axis, and faster than the floor (m/s³, then °/s²)
JERK_RATIO, JERK_FLOOR = 1.5, (3.0, 3.0, 3.0, 20.0, 20.0, 20.0)
# platform columns (cueing AXES order) that move each axis: (tripod, hexapod)
PLATFORM_COLUMNS = {"surge": (0, 3), "sway": (1, 4), "heave": (None, 5), "roll": (None, 6), "pitch": (None, 7), "yaw": (2, 8)}


def signals(mi: MotionInput, out: dict, target_scale: float) -> tuple[np.ndarray, np.ndarray]:
    """(target, simulator), each (N, 6) in AXES order; heave without gravity, rates in deg/s."""
    ft, wt = vehicle_motion(mi, np.full(3, target_scale), np.ones(3))
    fs, ws = simulator_motion(out, 1.0 / mi.rate_hz)
    offset = np.array([0.0, 0.0, 9.80665])
    return (np.column_stack([ft - offset, np.degrees(wt)]), np.column_stack([fs - offset, np.degrees(ws)]))


def jerk_limits(target: np.ndarray, fs: float) -> np.ndarray:
    """Per axis, the rate of change above which the simulator signal counts as a jerk."""
    return np.maximum(JERK_RATIO * np.abs(np.gradient(target, axis=0)).max(axis=0) * fs, JERK_FLOOR)


def compare(target: np.ndarray, sim: np.ndarray, fs: float, max_lag_s: float = 2.0, floor: float = 1e-3) -> dict:
    """Measures for one axis; None where the car does not move on that axis."""
    peak = float(np.abs(target).max())
    if peak < floor:
        return dict(peak_ratio=None, shift_s=None, corr=None)
    if sim.std() < 1e-9:
        return dict(peak_ratio=0.0, shift_s=None, corr=None)
    n = int(max_lag_s * fs)
    a, b = target - target.mean(), sim - sim.mean()
    lags = np.arange(-n, n + 1)
    score = [np.dot(a[max(0, -k):len(a) - max(0, k)], b[max(0, k):len(b) - max(0, -k)]) for k in lags]
    return dict(peak_ratio=float(np.abs(sim).max() / peak), shift_s=float(lags[int(np.argmax(score))] / fs),
                corr=float(np.corrcoef(target, sim)[0, 1]))


def detail(mi: MotionInput, out: dict, settings: dict, limits: np.ndarray, target_scale: float) -> dict:
    """Per axis, the three panels of a manoeuvre view plus the measures.

    signal : target and simulator (force or rate)
    motion : platform travel, with end stops. Rotations also show the car's angle (scaled); translations do not,
             because the car's path over the ground is not comparable with platform travel.
    gain   : effective input gain over time. Constant in a classical washout except for soft scaling (surge, sway).
    `limits` is the (9, 3) array from mcue.cueing.limit_array; `settings` the profile dict used for the run.
    """
    target, sim = signals(mi, out, target_scale)
    pos = np.column_stack([out["tripod"], out["hexapod"]])
    gains = list(settings["scale"]["translational"]) + list(settings["scale"]["rotational"])
    result = {}
    for i, axis in enumerate(AXES):
        tri, hexa = PLATFORM_COLUMNS[axis]
        angle = i >= 3
        conv = np.degrees if angle else (lambda x: x)
        cols = [c for c in (tri, hexa) if c is not None]
        motion = [dict(name=("tripod" if c < 3 else "hexapod"), y=conv(pos[:, c]), limit=float(conv(limits[c, 0]))) for c in cols]
        car_angle = None
        if angle:
            rate = (mi.p, mi.q, mi.r)[i - 3] * gains[i]
            car_angle = np.degrees(np.cumsum(rate) / mi.rate_hz)
            if len(motion) == 2:     # both platforms turn the driver: show their sum, limited by the sum of the strokes
                motion = [dict(name="platform (tripod + hexapod)", y=motion[0]["y"] + motion[1]["y"],
                               limit=motion[0]["limit"] + motion[1]["limit"])]
        gain = gains[i] * (out["soft_gain"] if axis in ("surge", "sway") else np.ones(len(mi.t)))
        result[axis] = dict(unit=UNITS[i], target=target[:, i], sim=sim[:, i], motion=motion, car_angle=car_angle,
                            gain=gain, **compare(target[:, i], sim[:, i], mi.rate_hz, floor=NEGLIGIBLE[i]))
    return result
