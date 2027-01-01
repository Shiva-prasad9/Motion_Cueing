"""Untuned first look: washout on the motion files. Not a benchmark."""
import sys, numpy as np
from mcue.motion_input import MotionInput
from mcue.cueing import *

lim = load_platform(); L = limit_array(lim)
names = sys.argv[1:] or ["synthetic_truth_flat", "openf1_interlagos_NOR_lap9"]
for name in names:
    mi = MotionInput.load(f"data/motion/{name}.npz"); print("\n", name)
    for label, tri in (("9-DoF   ", True), ("hex-only", False)):
        o = run_washout(load_washout_config(tripod_enabled=tri), mi, lim) if False else run_washout(mi, load_washout_config(tripod_enabled=tri), lim)
        pos = np.hstack([o["tripod"], o["hexapod"]])
        sat = o["saturated"].mean(0) * 100
        print(f" {label} peak/limit %:", {a: int(100 * abs(pos[:, i]).max() / L[i, 0]) for i, a in enumerate(AXES) if abs(pos[:, i]).max() > 0})
        print(f"          saturated % of time:", {a: round(float(sat[i]), 1) for i, a in enumerate(AXES) if sat[i] > 0},
              "| tilt-rate limiter active %:", [round(float(x), 1) for x in o["tilt_rate_limited"].mean(0) * 100])
