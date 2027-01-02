"""Why does horizontal platform translation not lower PMI? Analysis only; no cueing code involved beyond running it.

Usage: python scripts/f1/translation_analysis.py [circuit]   (default interlagos, generic platform)

For surge and sway, in perceived threshold units:
  need  = perceived vehicle - perceived simulator WITHOUT horizontal translation (what translation should supply)
  given = perceived simulator with translation - without (what it does supply)
Error without translation is -need, with translation given - need.
"""
import sys
from pathlib import Path

import numpy as np

from mcue import _core
from mcue.cueing import load_platform, load_washout_config, run_washout
from mcue.motion_input import MotionInput
from mcue.evaluation.perception import incongruence, load_perception_config

ROOT = Path(__file__).resolve().parents[2]
BANDS = ((0.0, 0.1), (0.1, 0.25), (0.25, 0.5), (0.5, 1.0), (1.0, 5.0), (5.0, 1e9))
name = sys.argv[1] if len(sys.argv) > 1 else "interlagos"
mi = MotionInput.load(ROOT / "data" / "motion" / f"openf1_{name}.npz")
pcfg = load_perception_config()
generic = ROOT / "config" / "platform.generic.yaml"


def unlimited():
    lim = load_platform(path=generic)
    big = _core.AxisLimit(1e6, 1e6, 1e6)
    t, h = list(lim.tripod), list(lim.hexapod)
    t[0] = t[1] = h[0] = h[1] = big          # only horizontal translation is freed; tilt limits stay
    lim.tripod, lim.hexapod = t, h
    return lim


def run(lim=None, drop=(), **kw):
    cfg = load_washout_config(profile="f1", **kw)
    out = run_washout(mi, cfg, lim or load_platform(path=generic))
    if "tripod" in drop:
        out["tripod"][:, :2] = 0.0
    if "hexapod" in drop:
        out["hexapod"][:, :2] = 0.0
    return incongruence(mi, out, pcfg)


base = run(centring=True, soft_scaling=True, soft_knee=1e-6)
need = -base["e"][:, :2]
freq = np.fft.rfftfreq(len(mi.t), 1.0 / mi.rate_hz)


def band(x, lo, hi):
    X = np.fft.rfft(x, axis=0)
    X[(freq < lo) | (freq >= hi)] = 0
    return np.fft.irfft(X, n=len(x), axis=0)


def rms(x):
    return float(np.sqrt((x ** 2).mean()))


def with_horizontal_error(e_h):
    e = base["e"].copy()
    e[:, :2] = e_h
    return float(np.linalg.norm(e, axis=1).mean())


CASES = (("step 2 (centring)", dict(centring=True)),
         ("step 3 (+soft scaling)", dict(centring=True, soft_scaling=True)),
         ("no platform limits", dict(lim=unlimited(), centring=True)),
         ("no limits, tripod only", dict(lim=unlimited(), centring=True, drop=("hexapod",))),
         ("no limits, hexapod only", dict(lim=unlimited(), centring=True, drop=("tripod",))))

print(f"{name}: PMI without horizontal translation {base['mean']:.2f}")
print("mean |error| per axis without translation:", np.abs(base["e"]).mean(axis=0).round(2))
for label, kw in CASES:
    r = run(**kw)
    given = r["e"][:, :2] - base["e"][:, :2]
    print(f"\n{label}: PMI {r['mean']:.2f}")
    print("  band (Hz)    | axis  | need rms | given rms | corr  | phase | best gain | error rms off -> on")
    for lo, hi in BANDS[:-1]:
        for i, ax in enumerate(("surge", "sway")):
            n, g = band(need[:, i], lo, hi), band(given[:, i], lo, hi)
            cross = np.vdot(np.fft.rfft(n), np.fft.rfft(g))       # conj(need) * given
            corr = float(np.dot(n, g) / (np.linalg.norm(n) * np.linalg.norm(g) + 1e-30))
            gain = float(np.dot(n, g) / (np.dot(g, g) + 1e-30))
            print(f"  {lo:4.2f} - {hi:4.2f}  | {ax:5s} | {rms(n):8.2f} | {rms(g):9.2f} | {corr:+.2f} | {np.degrees(np.angle(cross)):+5.0f} "
                  f"| {gain:+9.2f} | {rms(n):.2f} -> {rms(g - n):.2f}")

print("\nWhat a PERFECT horizontal platform could gain on this metric (supplies `need` exactly above a cut-off):")
for fc in (0.0, 0.1, 0.25, 0.5, 1.0):
    print(f"  perfect above {fc:4.2f} Hz: PMI {with_horizontal_error(-(need - band(need, fc, 1e9))):.2f}")
