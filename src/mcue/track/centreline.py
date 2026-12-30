"""Track centreline from one lap of OpenF1 location samples.

The lap is treated as a closed periodic curve. Low-pass filtering is done by keeping the first
`harmonics` Fourier harmonics, so heading and curvature are analytic derivatives of the smoothed
curve (no finite-difference noise). Units: metres (OpenF1 location is in decimetres).
"""
from __future__ import annotations

from dataclasses import dataclass
from datetime import datetime, timedelta, timezone

import numpy as np

from ..data import openf1

SCALE = 0.1  # OpenF1 location units are decimetres


def _parse(s: str) -> datetime:
    return datetime.fromisoformat(s.replace("Z", "+00:00"))


def _iso(d: datetime) -> str:
    return d.astimezone(timezone.utc).strftime("%Y-%m-%dT%H:%M:%S.%f")


def fetch_lap_location(session_key: int, driver: int, lap_number: int, pad_s: float = 3.0):
    """Return (t, x, y, z, lap_duration); t in seconds from lap start (padded by pad_s each side)."""
    lap = next(l for l in openf1.get("laps", session_key=session_key, driver_number=driver)
               if l["lap_number"] == lap_number)
    T = float(lap["lap_duration"])
    t0 = _parse(lap["date_start"])
    rows = openf1.get("location", f"date>={_iso(t0 - timedelta(seconds=pad_s))}",
                      f"date<={_iso(t0 + timedelta(seconds=T + pad_s))}",
                      session_key=session_key, driver_number=driver)
    rows = sorted((r for r in rows if r.get("x") is not None), key=lambda r: r["date"])
    t = np.array([(_parse(r["date"]) - t0).total_seconds() for r in rows])
    x, y, z = (np.array([r[k] for r in rows], float) * SCALE for k in "xyz")
    return t, x, y, z, T


def _lowpass_derivs(v: np.ndarray, keep: int, period: float, orders=(0, 1, 2)):
    """Fourier low-pass of a periodic uniformly sampled signal; returns requested derivatives."""
    n = len(v)
    F = np.fft.rfft(v)
    F[keep + 1:] = 0
    w = 2j * np.pi * np.fft.rfftfreq(n, d=period / n)
    return [np.fft.irfft(F * w ** k, n=n) for k in orders]


@dataclass
class Centreline:
    s: np.ndarray          # arc length, m (uniform grid, 0..length)
    x: np.ndarray
    y: np.ndarray
    z: np.ndarray
    heading: np.ndarray    # rad, direction of travel
    curvature: np.ndarray  # 1/m, signed (left turn positive in x-y plane)
    slope: np.ndarray      # dz/ds
    length: float
    closure_error_m: float

    def save(self, path):
        np.savez_compressed(path, **{k: getattr(self, k) for k in
                                     ("s", "x", "y", "z", "heading", "curvature", "slope", "length", "closure_error_m")})

    @classmethod
    def load(cls, path):
        d = np.load(path)
        return cls(**{k: (d[k] if d[k].ndim else float(d[k])) for k in d.files})


def build_centreline(t, x, y, z, T, harmonics_xy: int = 45, harmonics_z: int = 12,
                     ds: float = 2.0, n: int = 4096) -> Centreline:
    tu = np.linspace(0, T, n, endpoint=False)
    xu, yu, zu = (np.interp(tu, t, v) for v in (x, y, z))
    # close the loop: spread the start/end mismatch linearly over the lap
    ramp = tu / T
    ends = [np.interp(T, t, v) - u[0] for v, u in ((x, xu), (y, yu), (z, zu))]
    closure = float(np.hypot(ends[0], ends[1]))
    xu, yu, zu = xu - ramp * ends[0], yu - ramp * ends[1], zu - ramp * ends[2]

    xs, xd, xdd = _lowpass_derivs(xu, harmonics_xy, T)
    ys, yd, ydd = _lowpass_derivs(yu, harmonics_xy, T)
    zs, zd, _ = _lowpass_derivs(zu, harmonics_z, T, orders=(0, 1, 2))
    speed_xy = np.hypot(xd, yd)
    kappa = (xd * ydd - yd * xdd) / speed_xy ** 3
    heading = np.unwrap(np.arctan2(yd, xd))
    slope = zd / speed_xy

    seg = np.hypot(np.diff(np.append(xs, xs[0])), np.diff(np.append(ys, ys[0])))
    sc = np.concatenate([[0], np.cumsum(seg)])
    L = float(sc[-1])
    sg = np.linspace(0, L, int(round(L / ds)) + 1)
    s_nodes = sc[:-1]
    f = lambda v: np.interp(sg, np.append(s_nodes, L), np.append(v, v[0]))
    return Centreline(s=sg, x=f(xs), y=f(ys), z=f(zs), heading=f(heading), curvature=f(kappa),
                      slope=f(slope), length=L, closure_error_m=closure)
