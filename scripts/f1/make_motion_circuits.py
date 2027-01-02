"""Reconstruct the primary real lap of each gate circuit into a MotionInput file: data/motion/openf1_<circuit>.npz
python scripts/f1/make_motion_circuits.py [circuit ...]"""
import sys
import numpy as np
from mcue.sources.f1.gate import ROOT, load_yaml, clean_laps
from mcue.motion_input import from_kinematics
from mcue.sources.f1.centreline import fetch_lap_location, build_centreline
from mcue.sources.f1.reconstruct import fetch_car_data, reconstruct

circuits = load_yaml("circuits.yaml")
out = ROOT / "data" / "motion"; out.mkdir(exist_ok=True)
for name in sys.argv[1:] or ["interlagos", "monza", "spa"]:
    sk = circuits[name]["session_key"]
    drv, lap = circuits[name].get("primary") or clean_laps(sk)[0][:2]
    t, x, y, z, T = fetch_lap_location(sk, drv, lap)
    cl = build_centreline(t, x, y, z, T)
    r = reconstruct(fetch_car_data(sk, drv, lap), cl, lam=0.03)
    sw = np.mod(r.s, cl.length)
    ds = lambda s: np.interp(s, cl.s, np.gradient(cl.slope, cl.s))
    m = from_kinematics(r.t, r.v, r.a_long, np.interp(sw, cl.s, cl.curvature), np.interp(sw, cl.s, cl.slope), ds(sw),
                        meta=dict(source="openf1-reconstruction", version="1", circuit=name, session_key=sk, driver=int(drv), lap=int(lap),
                                  smoothing_lambda=0.03, banking="none (unavailable)"))
    m.save(out / f"openf1_{name}.npz")
    print(f"{name}: driver {drv} lap {lap}, {m.t[-1]:.1f} s, |f_x| {abs(m.f_x).max()/9.81:.1f} g, |f_y| {abs(m.f_y).max()/9.81:.1f} g")
