"""Write MotionInput files (the contract for cueing) from (a) the synthetic truth lap and (b) the
reconstruction of the real lap. Cueing code reads only these files."""
import numpy as np
from pathlib import Path
from mcue.motion_input import from_kinematics
from mcue.sources.f1.centreline import Centreline, fetch_lap_location, build_centreline
from mcue.sources.f1.synthetic import simulate
from mcue.sources.f1.reconstruct import fetch_car_data, reconstruct

root = Path(__file__).resolve().parents[2]
out = root / "data" / "motion"; out.mkdir(exist_ok=True)

def dslope(cl, sw):
    return np.interp(sw, cl.s, np.gradient(cl.slope, cl.s))

# (a) synthetic truth
tcl = Centreline.load(root / "data/tracks/interlagos_truth.npz")
for kind in ("flat", "assumed"):
    tr = simulate(tcl, bank_kind=kind)
    m = from_kinematics(tr.t, tr.v, tr.a_long, np.interp(tr.s, tcl.s, tcl.curvature), np.interp(tr.s, tcl.s, tcl.slope),
                        dslope(tcl, tr.s), bank=tr.bank,
                        meta=dict(source="synthetic-truth", version="1", track="interlagos", banking=kind,
                                  note="point-mass sim, ASSUMED vehicle params; banking angle ASSUMED"))
    m.save(out / f"synthetic_truth_{kind}.npz")

# (b) reconstruction of a real lap, centreline from the lap's own positions
sk, drv, lap = 9869, 4, 9
t, x, y, z, T = fetch_lap_location(sk, drv, lap)
cl = build_centreline(t, x, y, z, T)
r = reconstruct(fetch_car_data(sk, drv, lap), cl, lam=0.03)
sw = np.mod(r.s, cl.length)
m = from_kinematics(r.t, r.v, r.a_long, np.interp(sw, cl.s, cl.curvature), np.interp(sw, cl.s, cl.slope), dslope(cl, sw),
                    meta=dict(source="openf1-reconstruction", version="1", session_key=sk, driver=drv, lap=lap,
                              smoothing_lambda=0.03, banking="none (unavailable)",
                              limits="bandwidth <~2 Hz; braking peaks underestimated; no kerb/vibration content"))
m.save(out / "openf1_interlagos_NOR_lap9.npz")
for f in sorted(out.glob("*.npz")):
    from mcue.motion_input import MotionInput
    q = MotionInput.load(f); print(f.name, f"{q.rate_hz:.0f} Hz, {q.t[-1]:.1f} s, |f_x| max {abs(q.f_x).max()/9.81:.1f} g, |f_y| max {abs(q.f_y).max()/9.81:.1f} g, f_z [{q.f_z.min()/9.81:.2f},{q.f_z.max()/9.81:.2f}] g, |r| max {np.degrees(abs(q.r).max()):.0f} deg/s")
