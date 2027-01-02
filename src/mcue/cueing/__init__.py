"""Python glue for the C++ washout: config loading and running on MotionInput files."""
from __future__ import annotations

import math
from pathlib import Path

import numpy as np
import yaml

from .. import _core
from ..motion_input import MotionInput

from ..paths import CONFIG, ROOT
AXES = ("tri_x", "tri_y", "tri_yaw", "hex_x", "hex_y", "hex_z", "hex_roll", "hex_pitch", "hex_yaw")


def load_platform(derate: float | None = None, path: Path | None = None) -> "_core.PlatformLimits":
    """Generic platform by default; the git-ignored config/platform.local.yaml overrides it if present."""
    cfgdir = CONFIG
    path = path or (cfgdir / "platform.local.yaml" if (cfgdir / "platform.local.yaml").exists() else cfgdir / "platform.generic.yaml")
    d = yaml.safe_load(path.read_text())
    rad = math.radians
    t, h = d["tripod"], d["hexapod"]
    L = _core.AxisLimit
    p = _core.PlatformLimits()
    p.tripod = [L(t["stroke_m"]["x"], t["vel_mps"]["x"], t["acc_mps2"]["x"]),
                L(t["stroke_m"]["y"], t["vel_mps"]["y"], t["acc_mps2"]["y"]),
                L(rad(t["yaw_deg"]), rad(t["yaw_vel_dps"]), rad(t["yaw_acc_dps2"]))]
    ax = ("x", "y", "z")
    an = ("roll", "pitch", "yaw")
    p.hexapod = [L(h["stroke_m"][a], h["vel_mps"][a], h["acc_mps2"][a]) for a in ax] + \
                [L(rad(h["angle_deg"][a]), rad(h["ang_vel_dps"][a]), rad(h["ang_acc_dps2"][a])) for a in an]
    derate = derate if derate is not None else d.get("derate_combined", 0.75)
    return p.derated(derate) if derate < 1.0 else p


def load_profile(profile: str = "road", path: Path | None = None) -> dict:
    """Settings of one vehicle profile (config/<profile>/washout.yaml) as a dict, including target_scale."""
    d = yaml.safe_load((path or CONFIG / profile / "washout.yaml").read_text())
    d.setdefault("tilt_acc_max_dps2", 6.0)      # keys added later: files saved earlier do not have them
    d.setdefault("limit_smooth_s", 0.15)
    return d


def load_washout_config(path: Path | None = None, profile: str = "road", **overrides) -> "_core.WashoutConfig":
    return washout_config_from_dict(load_profile(profile, path), **overrides)


def washout_config_from_dict(d: dict, **overrides) -> "_core.WashoutConfig":
    c = _core.WashoutConfig()
    c.limit_brake_fraction = d.get("limit_brake_fraction", 0.9)
    c.k_f, c.k_w = d["scale"]["translational"], d["scale"]["rotational"]
    dv, wo = d["divider"], d["washout"]
    soft = d.get("soft_scaling", {})
    c.soft_scaling, c.soft_knee = soft.get("enabled", False), soft.get("knee_mps2", 1.85)
    c.divider_order, c.complementary = dv["order"], dv["complementary"]
    c.f_low_hz, c.f_high_hz, c.f_heave_hz = dv["f_low_hz"], dv["f_high_hz"], dv["f_heave_hz"]
    c.washout_order, c.wo_tripod_hz, c.wo_hexapod_hz, c.wo_rot_hz = wo["order"], wo["tripod_hz"], wo["hexapod_hz"], wo["rotational_hz"]
    c.centring, c.wo_zeta = wo.get("centring", False), wo.get("zeta", math.sqrt(0.5))
    c.f_yaw_hz = d["yaw_divider_hz"]
    c.k_tilt, c.tilt_soft_limit = d["tilt"]["gain"], d["tilt"]["soft_limit"]
    c.tilt_rate_max = math.radians(d["tilt_rate_max_dps"])
    c.tilt_acc_max = math.radians(d.get("tilt_acc_max_dps2", 6.0))
    c.limit_smooth_s = d.get("limit_smooth_s", 0.15)
    c.tripod_enabled = d["tripod_enabled"]
    for k, v in overrides.items():
        setattr(c, k, v)
    return c


def run_washout(mi: MotionInput, cfg: "_core.WashoutConfig", limits: "_core.PlatformLimits") -> dict:
    """Run the C++ washout over a whole MotionInput (sets fs from the file)."""
    cfg.fs_hz = mi.rate_hz
    w = _core.ClassicalWashout(cfg, limits)
    f = np.column_stack([mi.f_x, mi.f_y, mi.f_z])
    r = np.column_stack([mi.p, mi.q, mi.r])
    out = w.run(f, r, 1.0 / mi.rate_hz)
    out["t"] = mi.t
    return out


def limit_array(limits) -> np.ndarray:
    """(9, 3) array of stroke, vel, acc in AXES order."""
    lim = list(limits.tripod) + list(limits.hexapod)
    return np.array([[a.stroke, a.vel, a.acc] for a in lim])
