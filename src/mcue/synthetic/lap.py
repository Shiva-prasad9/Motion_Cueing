"""Synthetic ground-truth lap: point-mass lap simulation on a known track, degraded like OpenF1.

All vehicle parameters are ASSUMED round numbers for a generic F1-class car (not any team's data).
Banking is an input profile (inside-bank angle vs s); default is flat.
"""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np
from scipy.ndimage import gaussian_filter1d

from ..track.centreline import Centreline

G = 9.80665


@dataclass
class VehicleParams:
    mass: float = 800.0
    mu: float = 1.8              # mechanical grip (g) at zero speed
    c_down: float = 0.0065       # extra lateral/brake grip, (m/s^2) per (m/s)^2 (aero)
    k_drag: float = 0.0014       # drag decel, (m/s^2) per (m/s)^2
    power_w: float = 700e3
    max_drive_g: float = 1.6
    max_brake_g: float = 4.8
    v_max: float = 100.0
    ramp_sigma_s: float = 0.08   # brake/throttle onset smoothing (10-90% rise ~0.2 s), ASSUMED


@dataclass
class TruthLap:
    s: np.ndarray; t: np.ndarray; v: np.ndarray
    a_long: np.ndarray; a_lat: np.ndarray; yaw_rate: np.ndarray
    pitch: np.ndarray; bank: np.ndarray
    f_x: np.ndarray; f_y: np.ndarray      # body-frame specific force (m/s^2)
    T: float


def banking_profile(cl: Centreline, kind: str = "flat") -> np.ndarray:
    """Inside-bank angle (rad) vs s. 'assumed' = 3 deg only where sources describe banking
    (Turn 1 region and the final turn); the angle is an ASSUMPTION, not surveyed data."""
    b = np.zeros_like(cl.s)
    if kind == "assumed":
        tight = np.abs(cl.curvature) > 0.008
        zone = ((cl.s > 250) & (cl.s < 520)) | (cl.s > cl.length - 350)
        b[tight & zone] = np.radians(3.0)
    return b


def simulate(cl: Centreline, p: VehicleParams = VehicleParams(), bank_kind: str = "flat") -> TruthLap:
    s, ds, n = cl.s, np.diff(cl.s), len(cl.s)
    k = np.abs(cl.curvature) + 1e-9
    bank = banking_profile(cl, bank_kind)
    # grip with banking helping lateral capacity (inside bank adds g*sin(bank))
    def ay_max(v, i): return p.mu * G + p.c_down * v * v + G * np.sin(bank[i])
    # corner speed limit: v^2 k = ay_max(v)  ->  v^2 (k - c_down) = mu g + g sin(b)
    num = p.mu * G + G * np.sin(bank)
    den = np.maximum(k - p.c_down, 1e-9)
    v = np.minimum(np.sqrt(num / den), p.v_max)
    def long_cap(vi, i, accel):
        aly = (vi * vi * k[i]) / max(ay_max(vi, i), 1e-6)
        scale = np.sqrt(max(1.0 - min(aly, 1.0) ** 2, 0.0))   # friction-circle share left for longitudinal
        if accel:
            a = min(p.power_w / (p.mass * max(vi, 5.0)), p.max_drive_g * G) * scale - p.k_drag * vi * vi
        else:
            a = min(p.max_brake_g * G, p.mu * G + p.c_down * vi * vi) * scale + p.k_drag * vi * vi
        return a
    for _ in range(2):  # two passes around the closed lap
        for i in range(n - 1):                                  # forward (acceleration limit)
            a = long_cap(v[i], i, True)
            v[i + 1] = min(v[i + 1], np.sqrt(max(v[i] ** 2 + 2 * a * ds[i], 0)))
        v[0] = min(v[0], v[-1])
        for i in range(n - 2, -1, -1):                          # backward (braking limit)
            a = long_cap(v[i + 1], i + 1, False)
            v[i] = min(v[i], np.sqrt(v[i + 1] ** 2 + 2 * a * ds[i]))
        v[-1] = min(v[-1], v[0])
    vm = 0.5 * (v[:-1] + v[1:])
    t_s = np.concatenate([[0], np.cumsum(ds / vm)])
    # time domain at 100 Hz; smooth speed so brake/throttle onsets have a finite ramp
    dt = 0.01
    t = np.arange(0.0, t_s[-1], dt)
    vt = gaussian_filter1d(np.interp(t, t_s, v), p.ramp_sigma_s / dt, mode="wrap")
    st = np.concatenate([[0], np.cumsum(0.5 * (vt[1:] + vt[:-1]) * dt)])
    st = st * (cl.length / (st[-1] + vt[-1] * dt))
    a_long = np.gradient(vt, dt)
    kap = np.interp(st, cl.s, cl.curvature)
    slope = np.interp(st, cl.s, cl.slope)
    bnk = np.interp(st, cl.s, bank)
    pitch = np.arctan(slope)
    a_lat = vt * vt * kap
    f_x = a_long + G * np.sin(pitch)
    f_y = a_lat * np.cos(bnk) - np.sign(kap) * G * np.sin(bnk)
    return TruthLap(s=st, t=t, v=vt, a_long=a_long, a_lat=a_lat, yaw_rate=vt * kap,
                    pitch=pitch, bank=bnk, f_x=f_x, f_y=f_y, T=float(len(t) * dt))


def degrade(truth: TruthLap, cl: Centreline, real: dict, pos_sigma_m: float = 1.0, z_sigma_m: float = 1.0,
            speed_sigma_ms: float = 0.0, seed: int = 0) -> dict:
    """OpenF1-like measurements of the truth lap: real time-stamp pattern (gaps included, scaled to the
    synthetic lap time), speed rounded to whole km/h, Gaussian position noise (ASSUMED sigma)."""
    rng = np.random.default_rng(seed)
    scale = truth.T / real["T"]
    tc, tl = real["tc"] * scale, real["tl"] * scale
    inside_c, inside_l = (tc >= 0) & (tc <= truth.T), (tl >= 0) & (tl <= truth.T)
    tc, tl = tc[inside_c], tl[inside_l]
    v = np.interp(tc, truth.t, truth.v) + rng.normal(0, speed_sigma_ms, len(tc))
    speed = np.round(v * 3.6) / 3.6
    sl = np.interp(tl, truth.t, truth.s)
    x = np.interp(sl, cl.s, cl.x) + rng.normal(0, pos_sigma_m, len(tl))
    y = np.interp(sl, cl.s, cl.y) + rng.normal(0, pos_sigma_m, len(tl))
    z = np.interp(sl, cl.s, cl.z) + rng.normal(0, z_sigma_m, len(tl))
    return dict(T=truth.T, tc=tc, tl=tl, speed=speed, x=x, y=y, z=z,
                throttle=np.zeros_like(tc), brake=np.zeros_like(tc))
