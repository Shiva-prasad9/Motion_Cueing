"""Road-car test manoeuvres as MotionInput records: ideal path kinematics on a flat road, plus body roll and pitch.

Each builder returns phases: a list of (label, duration_s, curvature(tau), acceleration(tau)) with tau from 0.
Positive curvature = left turn. Dimensions and speeds are in config/road/manoeuvres.yaml.
"""
from __future__ import annotations

import numpy as np
import yaml

from ...motion_input import G, MotionInput, from_kinematics
from ...paths import CONFIG

DT = 0.01
_zero = lambda tau: 0.0 * tau


def _straight(label, duration):
    return (label, duration, _zero, _zero)


def _lane(label, offset, duration, v, sign=1.0):
    """One sine period of lateral acceleration: shifts the car sideways by `offset` and ends parallel."""
    peak = 2 * np.pi * offset / duration ** 2
    return (label, duration, lambda tau: sign * peak * np.sin(2 * np.pi * tau / duration) / v ** 2, _zero)


def _ramp(tau, duration, ramp):
    """0 -> 1 -> 0 with raised-cosine edges; area = duration - ramp."""
    edge = np.clip(np.minimum(tau, duration - tau) / ramp, 0.0, 1.0)
    return 0.5 - 0.5 * np.cos(np.pi * edge)


def _corner(label, angle_rad, radius, v, ramp, sign=1.0):
    duration = angle_rad * radius / v + ramp        # heading change = v / radius * area
    return (label, duration, lambda tau: sign * _ramp(tau, duration, ramp) / radius, _zero)


def single_lane_change(p, v):
    return [_lane("lane change", p["offset_m"], p["duration_s"], v)]


def double_lane_change(p, v):
    return [_lane("move left", p["offset_m"], p["duration_s"], v), _straight("hold", p["hold_s"]),
            _lane("move back", p["offset_m"], p["duration_s"], v, -1.0)]


def slalom(p, v):
    half = p["cone_spacing_m"] / v
    n = int(p["half_waves"])
    phases = []
    for i in range(n):
        amp = p["peak_lat_mps2"] * (0.5 if i in (0, n - 1) else 1.0) * (1 if i % 2 == 0 else -1)   # half waves at the ends keep the path centred
        phases.append((f"cone {i + 1}", half, lambda tau, a=amp: a * np.sin(np.pi * tau / half) / v ** 2, _zero))
    return phases


def u_turn(p, v):
    return [_corner("U-turn", np.pi, p["radius_m"], v, p["ramp_s"])]


def chicane(p, v):
    angle = np.radians(p["angle_deg"])
    return [_corner("turn left", angle, p["radius_m"], v, p["ramp_s"]), _straight("gap", p["gap_s"]),
            _corner("turn right", angle, p["radius_m"], v, p["ramp_s"], -1.0)]


def braking(p, v):
    decel, ramp = p["decel_mps2"], p["ramp_s"]
    duration = v / decel + ramp                     # speed lost = decel x (duration - ramp) = v, so the car stops
    return [("braking", duration, _zero, lambda tau: -decel * _ramp(tau, duration, ramp))]


MANOEUVRES = {f.__name__: f for f in (single_lane_change, double_lane_change, slalom, u_turn, chicane, braking)}


def _spring(target: np.ndarray, natural_hz: float, damping: float) -> np.ndarray:
    """Second-order response of the sprung body to its steady-state angle."""
    w = 2 * np.pi * natural_hz
    angle, rate, out = 0.0, 0.0, np.empty_like(target)
    for i, goal in enumerate(target):
        rate += (w * w * (goal - angle) - 2 * damping * w * rate) * DT
        angle += rate * DT
        out[i] = angle
    return out


def add_body_motion(mi: MotionInput, body: dict) -> MotionInput:
    """Add roll and pitch of the car body to a flat-road record (a_x, a_y = f_x, f_y on input).

    Signs (body frame x forward, y left, z up): a left turn lifts the left side (positive roll); braking puts the
    nose down (positive pitch). Gravity then shows up in the tilted body axes. Roll-centre offsets are ignored.
    """
    ax, ay = mi.f_x.copy(), mi.f_y.copy()
    roll = _spring(np.radians(body["roll_deg_per_g"]) * ay / G, body["natural_hz"], body["damping"])
    pitch = _spring(-np.radians(body["pitch_deg_per_g"]) * ax / G, body["natural_hz"], body["damping"])
    mi.f_x = ax * np.cos(pitch) - G * np.sin(pitch)
    mi.f_y = ay * np.cos(roll) + G * np.sin(roll)
    mi.f_z = G * np.cos(roll) * np.cos(pitch) - ay * np.sin(roll) + ax * np.sin(pitch)
    mi.p = np.gradient(roll, 1.0 / mi.rate_hz)
    mi.q = np.gradient(pitch, 1.0 / mi.rate_hz)
    return mi.validate()


def load_parameters() -> dict:
    return yaml.safe_load((CONFIG / "road" / "manoeuvres.yaml").read_text())


def build(name: str, parameters: dict | None = None) -> MotionInput:
    cfg = parameters or load_parameters()
    p = cfg[name]
    v0 = p["speed_kmh"] / 3.6
    phases = [_straight("rest", cfg["lead_in_s"])] + MANOEUVRES[name](p, v0) + [_straight("settle", cfg["tail_s"])]
    kappa, acc, segments, start = [], [], [], 0.0
    for label, duration, k, a in phases:
        n = int(round(duration / DT))
        tau = np.arange(n) * DT
        kappa.append(k(tau))
        acc.append(a(tau))
        segments.append([round(start, 2), round(start + n * DT, 2), label])
        start += n * DT
    kappa, acc = np.concatenate(kappa), np.concatenate(acc)
    v = np.maximum(v0 + np.cumsum(acc) * DT, 0.0)
    acc = np.gradient(v, DT)
    t = np.arange(len(v)) * DT
    zero = np.zeros_like(t)
    meta = {"source": "road_manoeuvre", "version": "1", "name": name, "parameters": p, "segments": segments,
            "body": cfg["body"], "limits": "ideal path kinematics, flat road, assumed body roll and pitch"}
    return add_body_motion(from_kinematics(t, v, acc, kappa, zero, zero, meta=meta), cfg["body"])
