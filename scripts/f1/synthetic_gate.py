"""Synthetic ground-truth check: simulate lap on the truth track, degrade like OpenF1, reconstruct on the
independent (other driver) centreline, report error vs truth."""
import sys
import numpy as np
from pathlib import Path
from mcue.sources.f1.centreline import Centreline
from mcue.sources.f1.synthetic import simulate, degrade, G
from mcue.sources.f1.reconstruct import fetch_car_data, reconstruct
from mcue.sources.f1.centreline import build_centreline

root = Path(__file__).resolve().parents[2]
truth_cl = Centreline.load(root / "data/tracks/interlagos_truth.npz")
recon_cl = Centreline.load(root / "data/tracks/interlagos.npz")
real = fetch_car_data(9869, 4, 9)

def rms(a, b): return float(np.sqrt(np.mean((a - b) ** 2)))

def evaluate(kind="flat", lam=0.5, pos_sigma=1.0, seed=0, own_track=False):
    tr = simulate(truth_cl, bank_kind=kind)
    meas = degrade(tr, truth_cl, real, pos_sigma_m=pos_sigma, seed=seed)
    cl = build_centreline(meas["tl"], meas["x"], meas["y"], meas["z"], meas["T"]) if own_track else recon_cl
    r = reconstruct(meas, cl, lam=lam)
    ti = lambda arr: np.interp(r.t, tr.t, arr)
    out = {}
    for name, rec, tru in (("a_long", r.a_long, ti(tr.a_long)), ("a_lat", r.a_lat, ti(tr.a_lat)),
                           ("yaw", r.yaw_rate, ti(tr.yaw_rate))):
        pk = np.abs(tru).max()
        out[name] = (rms(rec, tru) / pk * 100, float(np.corrcoef(rec, tru)[0, 1]), np.abs(rec).max() / pk)
    # specific force lateral if banking ignored: reconstruction's f_y = a_lat
    out["f_y(bank ignored)"] = (rms(r.a_lat, ti(tr.f_y)) / np.abs(ti(tr.f_y)).max() * 100,
                                float(np.corrcoef(r.a_lat, ti(tr.f_y))[0, 1]), np.abs(r.a_lat).max() / np.abs(ti(tr.f_y)).max())
    out["_dist_err_%"] = 100 * (np.trapezoid(r.v, r.t) / np.trapezoid(tr.v, tr.t) - 1)
    return tr, out

if __name__ == "__main__":
    for kind in ("flat", "assumed"):
        for lam in (0.05, 0.2, 0.5, 2.0):
            tr, o = evaluate(kind, lam)
            if lam == 0.05: print(f"\n== banking={kind}: truth lap {tr.T:.1f}s, vmax {tr.v.max()*3.6:.0f} km/h, a_long [{tr.a_long.min()/G:.1f},{tr.a_long.max()/G:.1f}] g, |a_lat| {abs(tr.a_lat).max()/G:.1f} g")
            print(f"lam {lam:<5}" + " | ".join(f"{k}: rmse {v[0]:.1f}% r={v[1]:.3f} pk×{v[2]:.2f}" for k, v in o.items() if not k.startswith("_")) + f" | dist {o['_dist_err_%']:+.1f}%")
