"""Reconstruct body-frame motion of one lap from OpenF1 car_data + location + track centreline.

Signals (all on a uniform time grid, t from lap start):
  v        speed, m/s (smoothing spline of car_data speed)
  s        arc-length position along the centreline, m (from projecting location samples)
  a_long   longitudinal acceleration = dv/dt, m/s^2
  a_lat    lateral acceleration = v^2 * curvature(s), m/s^2 (left positive)
  yaw_rate v * curvature(s), rad/s
  pitch    road slope angle from centreline z, rad (gravity contribution to longitudinal specific force)
"""
from __future__ import annotations

from dataclasses import dataclass
from datetime import timedelta

import numpy as np
from scipy.interpolate import make_smoothing_spline

from ..data import openf1
from ..track.centreline import Centreline, _iso, _parse, SCALE

G = 9.80665


@dataclass
class LapSignals:
    t: np.ndarray
    v: np.ndarray
    s: np.ndarray
    a_long: np.ndarray
    a_lat: np.ndarray
    yaw_rate: np.ndarray
    pitch: np.ndarray
    throttle: np.ndarray
    brake: np.ndarray
    raw_rate_hz: dict


def fetch_car_data(session_key: int, driver: int, lap_number: int):
    lap = next(l for l in openf1.get("laps", session_key=session_key, driver_number=driver)
               if l["lap_number"] == lap_number)
    T = float(lap["lap_duration"])
    t0 = _parse(lap["date_start"])
    kw = dict(session_key=session_key, driver_number=driver)
    f = (f"date>={_iso(t0 - timedelta(seconds=3))}", f"date<={_iso(t0 + timedelta(seconds=T + 3))}")
    car = sorted(openf1.get("car_data", *f, **kw), key=lambda r: r["date"])
    loc = sorted((r for r in openf1.get("location", *f, **kw) if r.get("x") is not None), key=lambda r: r["date"])
    tc = np.array([(_parse(r["date"]) - t0).total_seconds() for r in car])
    tl = np.array([(_parse(r["date"]) - t0).total_seconds() for r in loc])
    return dict(T=T, tc=tc, tl=tl,
                speed=np.array([r["speed"] for r in car], float) / 3.6,
                throttle=np.array([r["throttle"] for r in car], float),
                brake=np.array([r["brake"] for r in car], float),
                x=np.array([r["x"] for r in loc], float) * SCALE,
                y=np.array([r["y"] for r in loc], float) * SCALE)


def project_s(cl: Centreline, x, y, s_hint=None):
    """Nearest centreline arc length for each point, made monotonic along the lap."""
    idx = np.array([np.argmin((cl.x - xi) ** 2 + (cl.y - yi) ** 2) for xi, yi in zip(x, y)])
    s = cl.s[idx]
    # unwrap the start/finish jump so s increases monotonically
    ds = np.diff(s)
    wraps = np.where(ds < -0.5 * cl.length)[0]
    s = s.astype(float)
    for w in wraps:
        s[w + 1:] += cl.length
    return s


def reconstruct(d: dict, cl: Centreline, lam: float = 0.5, rate_hz: float = 20.0) -> LapSignals:
    T = d["T"]
    t = np.arange(0.0, T, 1.0 / rate_hz)
    spl = make_smoothing_spline(d["tc"], d["speed"], lam=lam)
    v = np.clip(spl(t), 0.0, None)
    a_long = spl.derivative()(t)

    s_loc = project_s(cl, d["x"], d["y"])
    # s(t) from projected positions, monotone, then lap-relative to the lap start
    s_loc = np.maximum.accumulate(s_loc)
    s = np.interp(t, d["tl"], s_loc)
    sw = np.mod(s, cl.length)
    kappa = np.interp(sw, cl.s, cl.curvature)
    slope = np.interp(sw, cl.s, cl.slope)
    return LapSignals(t=t, v=v, s=s - s[0], a_long=a_long, a_lat=v ** 2 * kappa, yaw_rate=v * kappa,
                      pitch=np.arctan(slope),
                      throttle=np.interp(t, d["tc"], d["throttle"]), brake=np.interp(t, d["tc"], d["brake"]),
                      raw_rate_hz={"car_data": len(d["tc"]) / (d["tc"][-1] - d["tc"][0]),
                                   "location": len(d["tl"]) / (d["tl"][-1] - d["tl"][0])})
