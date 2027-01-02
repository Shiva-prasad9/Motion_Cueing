"""Perceived motion incongruence (PMI) between the virtual vehicle and the simulator.

Method (sole reference: Ellensohn 2019, TUM):
  * perceived specific force and angular velocity come from the vestibular model (otolith + semicircular
    canals, thesis eq. 5.10), applied identically to the vehicle and to the simulator motion;
  * the perceived error is normalised by the perception thresholds (0.17 m/s^2, 3 deg/s; thesis 2.7.2, eq. 5.39);
  * PMI(t) = || normalised 6-axis error ||_2, i.e. the square root of the thesis' cost term with all weights = 1.
    Unit: multiples of the perception threshold.  PMI is NOT a human rating; the thesis' CR/PR are human ratings
    and its fitted rating model generalised poorly across algorithms (section 6.6.4), so none is fitted here.
"""
from __future__ import annotations

import math
from pathlib import Path

import numpy as np
import yaml

from . import _core
from .motion_input import G, MotionInput

ROOT = Path(__file__).resolve().parents[2]
AXES6 = ("f_x", "f_y", "f_z", "w_roll", "w_pitch", "w_yaw")


def load_perception_config(path: Path | None = None) -> dict:
    return yaml.safe_load((path or ROOT / "config" / "perception.yaml").read_text())


def vestibular_params(cfg: dict | None = None) -> "_core.VestibularParams":
    v = (cfg or load_perception_config())["vestibular"]
    p = _core.VestibularParams()
    p.semi_tau_long, p.semi_tau_adapt = v["semi_tau_long_s"], v["semi_tau_adapt_s"]
    p.oto_kappa, p.oto_tau_a, p.oto_tau_l, p.oto_tau_s = v["oto_kappa"], v["oto_tau_a_s"], v["oto_tau_l_s"], v["oto_tau_s_s"]
    return p


def _rot(x, y, psi):
    c, s = np.cos(psi), np.sin(psi)
    return c * x - s * y, s * x + c * y


def simulator_motion(out: dict, dt: float) -> tuple[np.ndarray, np.ndarray]:
    """Specific force (N,3) [m/s^2] and angular velocity (N,3) [rad/s] at the driver, in the cabin frame.

    Same mechanics as the plots: tripod acceleration rotated into the tripod frame, plus hexapod acceleration,
    rotated into the cabin frame; tilt adds g*sin(angle) (positive pitch = nose down: f_x = a_x - g sin(pitch),
    f_y = a_y + g sin(roll)); f_z = g cos(pitch) cos(roll) + hexapod heave acceleration.
    """
    tri, hx = out["tripod"], out["hexapod"]
    psi_it, psi_th = tri[:, 2], hx[:, 5]
    d1 = lambda x: np.gradient(x, dt, axis=0)
    a_tri, a_hx = d1(d1(tri[:, :2])), d1(d1(hx[:, :3]))
    ax, ay = _rot(a_tri[:, 0], a_tri[:, 1], -psi_it)
    ax, ay = ax + a_hx[:, 0], ay + a_hx[:, 1]
    ax, ay = _rot(ax, ay, -psi_th)
    roll, pitch = hx[:, 3], hx[:, 4]
    f = np.column_stack([ax - G * np.sin(pitch), ay + G * np.sin(roll),
                         G * np.cos(pitch) * np.cos(roll) + a_hx[:, 2]])
    w = np.column_stack([d1(roll), d1(pitch), d1(psi_it + psi_th)])
    return f, w


def vehicle_motion(mi: MotionInput, scale_f: np.ndarray | None = None, scale_w: np.ndarray | None = None):
    f = np.column_stack([mi.f_x, mi.f_y, mi.f_z])
    w = np.column_stack([mi.p, mi.q, mi.r])
    if scale_f is not None:   # scale the dynamic part only (gravity stays 1 g)
        f = f.copy(); f[:, :2] *= np.asarray(scale_f)[:2]; f[:, 2] = G + (f[:, 2] - G) * scale_f[2]
    if scale_w is not None:
        w = w * np.asarray(scale_w)
    return f, w


def perceived(f: np.ndarray, w: np.ndarray, fs: float, cfg: dict | None = None) -> np.ndarray:
    """(N, 6) perceived [f_hat(3), w_hat(3)] from the C++ vestibular model."""
    cfg = cfg or load_perception_config()
    return _core.vestibular_run(vestibular_params(cfg), fs, np.ascontiguousarray(f), np.ascontiguousarray(w))


def moving_average(x: np.ndarray, window_s: float, fs: float) -> np.ndarray:
    """Causal moving average (display smoothing); the first samples average what is available."""
    n = max(1, int(round(window_s * fs)))
    c = np.cumsum(np.insert(x, 0, 0.0, axis=0), axis=0)
    idx = np.arange(1, len(x) + 1)
    lo = np.maximum(idx - n, 0)
    cnt = (idx - lo).reshape((-1,) + (1,) * (x.ndim - 1))
    return (c[idx] - c[lo]) / cnt


def incongruence(mi: MotionInput, out: dict | None, cfg: dict | None = None,
                 scale_f=None, scale_w=None) -> dict:
    """PMI of one cueing result `out` (from run_washout) against the vehicle motion in `mi`.

    out=None evaluates a platform at rest (specific force = gravity only): a scale reference, not an algorithm.
    """
    cfg = cfg or load_perception_config()
    # the reference scale is fixed in config/perception.yaml, NOT taken from the washout being scored:
    # otherwise lowering a washout gain also shrinks the reference and always looks better
    ref = cfg["reference_scale"]
    scale_f = ref["translational"] if scale_f is None else scale_f
    scale_w = ref["rotational"] if scale_w is None else scale_w
    fs, dt = mi.rate_hz, 1.0 / mi.rate_hz
    fv, wv = vehicle_motion(mi, scale_f if cfg.get("reference_scaled") else None, scale_w if cfg.get("reference_scaled") else None)
    if out is None:
        fs_, ws_ = np.tile([0.0, 0.0, G], (len(mi.t), 1)), np.zeros((len(mi.t), 3))
    else:
        fs_, ws_ = simulator_motion(out, dt)
    pv, ps = perceived(fv, wv, fs, cfg), perceived(fs_, ws_, fs, cfg)
    thr = np.array([cfg["thresholds"]["translational_mps2"]] * 3 + [math.radians(cfg["thresholds"]["rotational_dps"])] * 3)
    e = (ps - pv) / thr                                   # (N, 6), in multiples of the perception threshold
    pmi = np.sqrt((e ** 2).sum(axis=1))
    sm = cfg.get("smoothing_s", 0.0)
    return dict(t=mi.t, e=e, pmi=pmi, pmi_smooth=moving_average(pmi, sm, fs) if sm else pmi,
                e_smooth=moving_average(np.abs(e), sm, fs) if sm else np.abs(e),
                perceived_vehicle=pv, perceived_sim=ps, mean=float(pmi.mean()), rms=float(np.sqrt((pmi ** 2).mean())),
                frac_above_threshold=float((pmi > 1.0).mean()))
