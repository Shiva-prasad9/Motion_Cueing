"""Data-gate runner: per circuit, synthetic ground-truth error + real-lap sanity checks vs thresholds."""
from __future__ import annotations

from datetime import timedelta
from pathlib import Path

import numpy as np
import yaml

from .data import openf1
from .reconstruct.kinematics import G, fetch_car_data, reconstruct
from .synthetic.lap import degrade, simulate
from .track.centreline import Centreline, _parse, build_centreline, fetch_lap_location

ROOT = Path(__file__).resolve().parents[2]


def load_yaml(name):
    return yaml.safe_load((ROOT / "config" / name).read_text())


def _neutralised_windows(session_key):
    wins, start = [], None
    for m in sorted(openf1.get("race_control", session_key=session_key), key=lambda m: m["date"]):
        txt = (m.get("message") or "").upper()
        if start is None and ("DEPLOYED" in txt or m.get("flag") == "RED"):
            start = _parse(m["date"])
        elif start is not None and ("IN THIS LAP" in txt or "ENDING" in txt or m.get("flag") == "GREEN"):
            wins.append((start, _parse(m["date"]) + timedelta(seconds=60))); start = None
    if start is not None:
        wins.append((start, start + timedelta(hours=3)))
    return wins


def clean_laps(session_key, n_drivers=2):
    """Fastest clean lap per driver (no pit in/out, not lap 1, not under SC/VSC/red), best first."""
    laps = openf1.get("laps", session_key=session_key)
    pits = {(p["driver_number"], p["lap_number"]) for p in openf1.get("pit", session_key=session_key)}
    win = _neutralised_windows(session_key)
    best = {}
    for l in laps:
        if not l.get("lap_duration") or not l.get("date_start") or l.get("is_pit_out_lap") or l["lap_number"] <= 1:
            continue
        if (l["driver_number"], l["lap_number"]) in pits or (l["driver_number"], l["lap_number"] - 1) in pits:
            continue
        t0 = _parse(l["date_start"]); t1 = t0 + timedelta(seconds=l["lap_duration"])
        if any(a < t1 and t0 < b for a, b in win):
            continue
        d = l["driver_number"]
        if d not in best or l["lap_duration"] < best[d]["lap_duration"]:
            best[d] = l
    ranked = sorted(best.values(), key=lambda l: l["lap_duration"])[:n_drivers]
    return [(l["driver_number"], l["lap_number"], l["lap_duration"]) for l in ranked]


def _rms_pct(a, b):
    return float(np.sqrt(np.mean((a - b) ** 2)) / np.abs(b).max() * 100)


def synthetic_check(truth_cl, real, cfg, bank_kind="flat"):
    rows = []
    for seed in range(cfg["seeds"]):
        tr = simulate(truth_cl, bank_kind=bank_kind)
        meas = degrade(tr, truth_cl, real, pos_sigma_m=cfg["position_noise_sigma_m"], z_sigma_m=cfg["z_noise_sigma_m"], seed=seed)
        cl = build_centreline(meas["tl"], meas["x"], meas["y"], meas["z"], meas["T"])
        r = reconstruct(meas, cl, lam=cfg["smoothing_lambda"])
        ti = lambda a: np.interp(r.t, tr.t, a)
        o = {}
        for k, rec, tru in (("long", r.a_long, ti(tr.a_long)), ("lat", r.a_lat, ti(tr.a_lat)), ("yaw", r.yaw_rate, ti(tr.yaw_rate))):
            o[k + "_rms"] = _rms_pct(rec, tru); o[k + "_peak"] = float(np.abs(rec).max() / np.abs(tru).max())
        o["dist_err"] = 100 * (np.trapezoid(r.v, r.t) / np.trapezoid(tr.v, tr.t) - 1)
        rows.append(o)
    return {k: float(np.mean([r[k] for r in rows])) for k in rows[0]} | {"truth_lap_s": float(tr.T)}


def real_checks(cl_primary, real_a, real_b, cl_b, cfg):
    ra = reconstruct(real_a, cl_primary, lam=cfg["smoothing_lambda"])
    rb = reconstruct(real_b, cl_b, lam=cfg["smoothing_lambda"])
    grid = np.linspace(0, min(cl_primary.length, cl_b.length) - 5, 2000)
    la = np.interp(grid, ra.s, ra.a_lat); lb = np.interp(grid, rb.s, rb.a_lat)
    return {"dist_vs_track_pct": 100 * (np.trapezoid(ra.v, ra.t) / cl_primary.length - 1),
            "peak_lat_g": float(np.abs(ra.a_lat).max() / G), "peak_brake_g": float(-ra.a_long.min() / G),
            "lap_consistency_corr": float(np.corrcoef(la, lb)[0, 1]),
            "raw_rate_hz": ra.raw_rate_hz,
            "max_gap_s": float(max(np.diff(real_a["tc"]).max(), np.diff(real_a["tl"]).max()))}


def run_circuit(name, spec, cfg):
    sk = spec["session_key"]
    auto = clean_laps(sk)
    (da, la), (db, lb) = (spec.get("primary") or auto[0][:2]), (spec.get("truth_geometry") or auto[1][:2])
    if da == db:
        raise RuntimeError("primary and truth-geometry laps must be different drivers")
    tracks = ROOT / "data" / "tracks"
    cls = {}
    for tag, (d, l) in (("", (da, la)), ("_truth", (db, lb))):
        t, x, y, z, T = fetch_lap_location(sk, d, l)
        cls[tag] = build_centreline(t, x, y, z, T); cls[tag].save(tracks / f"{name}{tag}.npz")
    real_a, real_b = fetch_car_data(sk, da, la), fetch_car_data(sk, db, lb)
    syn = synthetic_check(cls["_truth"], real_a, cfg)
    real = real_checks(cls[""], real_a, real_b, cls["_truth"], cfg)
    g = load_yaml("gate.yaml")
    lo, hi = g["lateral_peak_ratio_range"]
    checks = {
        "distance integrates to track length": (abs(real["dist_vs_track_pct"]) <= g["speed_integration_tol_pct"], f"{real['dist_vs_track_pct']:+.2f}%"),
        "synthetic distance error": (abs(syn["dist_err"]) <= g["speed_integration_tol_pct"], f"{syn['dist_err']:+.2f}%"),
        "lateral RMS": (syn["lat_rms"] <= g["lateral_rms_pct"], f"{syn['lat_rms']:.1f}%"),
        "yaw RMS": (syn["yaw_rms"] <= g["yaw_rms_pct"], f"{syn['yaw_rms']:.1f}%"),
        "longitudinal RMS": (syn["long_rms"] <= g["longitudinal_rms_pct"], f"{syn['long_rms']:.1f}%"),
        "braking peak recovery": (syn["long_peak"] >= g["longitudinal_peak_recovery_min"], f"x{syn['long_peak']:.2f}"),
        "lateral peak ratio": (lo <= syn["lat_peak"] <= hi, f"x{syn['lat_peak']:.2f}"),
        "lap consistency (2 drivers)": (real["lap_consistency_corr"] >= g["lap_consistency_corr_min"], f"r={real['lap_consistency_corr']:.3f}"),
        "peak lateral g plausible": (real["peak_lat_g"] <= g["plausible_peak_g"]["lateral"], f"{real['peak_lat_g']:.1f} g"),
        "peak braking g plausible": (real["peak_brake_g"] <= g["plausible_peak_g"]["longitudinal"], f"{real['peak_brake_g']:.1f} g"),
    }
    return {"circuit": name, "laps": {"primary": [da, la], "truth_geometry": [db, lb]}, "synthetic": syn, "real": real, "checks": checks}


def print_result(res):
    print(f"\n=== {res['circuit']}  primary {res['laps']['primary']}  truth-geometry {res['laps']['truth_geometry']} ===")
    for k, (ok, val) in res["checks"].items():
        print(f"  {'PASS' if ok else 'FAIL'}  {k:<38} {val}")
    print("  raw rates (Hz):", {k: round(v, 2) for k, v in res["real"]["raw_rate_hz"].items()}, "| max gap %.2fs" % res["real"]["max_gap_s"])
