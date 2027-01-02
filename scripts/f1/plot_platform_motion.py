"""Combined platform motion (tripod + hexapod) in the cabin frame: acceleration and position, centre-return check.
python scripts/f1/plot_platform_motion.py [motion_stem] [k_f_lap]
Fig A: one isolated manoeuvre per axis (input vs platform).  Fig B: the whole lap."""
import sys
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from pathlib import Path
from mcue import _core
from mcue.motion_input import MotionInput, G
from mcue.cueing import load_platform, load_washout_config, run_washout

root = Path(__file__).resolve().parents[2]
stem = sys.argv[1] if len(sys.argv) > 1 else "synthetic_truth_flat"
kf_lap = float(sys.argv[2]) if len(sys.argv) > 2 else 0.2
out_dir = root / "docs" / "f1" / "figures"
lim = load_platform(path=Path(__file__).resolve().parents[2] / "config" / "platform.generic.yaml")
S_comb = np.array([lim.tripod[0].stroke + lim.hexapod[0].stroke, lim.tripod[1].stroke + lim.hexapod[1].stroke])
K = dict(inp="#222222", plat="#d62728", felt="#2ca02c", tri="#8c8c8c", hexa="#ff7f0e", lim="#888888")

def rot(x, y, psi):
    c, s = np.cos(psi), np.sin(psi); return c * x - s * y, s * x + c * y

def combined(o, dt):
    """Cabin-frame combined (tripod+hexapod) position and acceleration, plus felt specific force incl. tilt."""
    tri, hx = o["tripod"], o["hexapod"]; psi_it, psi_th = tri[:, 2], hx[:, 5]
    d1 = lambda x: np.gradient(x, dt, axis=0)
    # positions: inertial tripod -> tripod frame, add hexapod, -> cabin frame
    px, py = rot(tri[:, 0], tri[:, 1], -psi_it); px, py = px + hx[:, 0], py + hx[:, 1]; px, py = rot(px, py, -psi_th)
    a_tri, a_hx = d1(d1(tri[:, :2])), d1(d1(hx[:, :3]))
    ax_, ay_ = rot(a_tri[:, 0], a_tri[:, 1], -psi_it); ax_, ay_ = ax_ + a_hx[:, 0], ay_ + a_hx[:, 1]; ax_, ay_ = rot(ax_, ay_, -psi_th)
    felt_x = ax_ - G * np.sin(hx[:, 4]); felt_y = ay_ + G * np.sin(hx[:, 3])
    tri_c = np.column_stack(rot(tri[:, 0], tri[:, 1], -(psi_it + psi_th))); hex_c = np.column_stack(rot(hx[:, 0], hx[:, 1], -psi_th))
    return dict(pos=np.column_stack([px, py]), acc=np.column_stack([ax_, ay_]), felt=np.column_stack([felt_x, felt_y]), tri=tri_c, hex=hex_c)

# ---------------- Fig A: isolated manoeuvres (same style as the reference figure)
fs, T = 100.0, 24.0
t = np.arange(0, T, 1 / fs); dt = 1 / fs
A, P, t0 = 1.7, 3.0, 7.0
a_in = np.where((t > t0) & (t < t0 + P), A * np.sin(2 * np.pi * (t - t0) / P), 0.0)
v_in = np.cumsum(a_in) * dt; x_in = np.cumsum(v_in) * dt
cfgA = load_washout_config(profile="f1", **{"k_f": [0.5] * 3, "centring": True}); cfgA.fs_hz = fs
fig, ax = plt.subplots(2, 2, figsize=(13, 7.5), sharex=True)
for j, (axis, name) in enumerate(((0, "Surge (braking/accelerating)"), (1, "Sway (cornering)"))):
    f = np.zeros((len(t), 3)); f[:, 2] = G; f[:, axis] = a_in
    o = _core.ClassicalWashout(cfgA, lim).run(f, np.zeros((len(t), 3)), dt); c = combined(o, dt)
    ax[0, j].plot(t, a_in, "--", c=K["inp"], label="Input"); ax[0, j].plot(t, c["acc"][:, axis], c=K["plat"], label="Platform motion (tripod + hexapod)")
    ax[0, j].plot(t, c["felt"][:, axis], c=K["felt"], label="Felt (motion + tilt)")
    ax[1, j].plot(t, x_in, "--", c=K["inp"], label="Input (double-integrated)"); ax[1, j].plot(t, c["pos"][:, axis], c=K["plat"], lw=2, label="Platform combined")
    ax[1, j].plot(t, c["tri"][:, axis], c=K["tri"], lw=.9, label="  tripod"); ax[1, j].plot(t, c["hex"][:, axis], c=K["hexa"], lw=.9, label="  hexapod")
    ax[1, j].axhline(0, c=K["lim"], lw=.6)
    ax[0, j].set_title(f"({'ab'[j]}) {name}: acceleration, input scaled k=0.5", fontsize=10); ax[1, j].set_xlabel("time (s)")
    ax[0, j].set_ylabel("acceleration (m/s²)"); ax[1, j].set_ylabel("displacement (m)")
    for a in ax[:, j]: a.grid(alpha=.3); a.legend(fontsize=8, loc="upper right")
fig.suptitle("One sine manoeuvre: does the platform come back to centre?  (centring on, untuned parameters)", fontsize=10)
fig.tight_layout(); fig.savefig(out_dir / "platform_A_manoeuvre.png", dpi=110); plt.close(fig)

# ---------------- Fig B: whole lap
mi = MotionInput.load(root / "data" / "motion" / f"{stem}.npz"); dtl = 1 / mi.rate_hz
cfgB = load_washout_config(profile="f1", **{"k_f": [kf_lap] * 3, "k_w": [0.3] * 3, "centring": True})
o = run_washout(mi, cfgB, lim); c = combined(o, dtl); t = mi.t
fig, ax = plt.subplots(4, 1, figsize=(14, 11), sharex=True)
rows = ((0, "Surge"), (1, "Sway"))
for r, (axis, name) in enumerate(rows):
    dem = kf_lap * (mi.f_x if axis == 0 else mi.f_y)
    a = ax[2 * r]; a.plot(t, dem, "--", c=K["inp"], lw=1.1, label=f"Demand (scaled k={kf_lap})"); a.plot(t, c["acc"][:, axis], c=K["plat"], lw=1, label="Platform motion (tripod + hexapod)")
    a.plot(t, c["felt"][:, axis], c=K["felt"], lw=1, label="Felt (motion + tilt)"); a.set_ylabel(f"{name}\nacceleration (m/s²)"); a.legend(ncol=3, fontsize=8, loc="lower left", bbox_to_anchor=(0, 1.0), frameon=False); a.grid(alpha=.3)
    b = ax[2 * r + 1]; b.plot(t, c["pos"][:, axis], c=K["plat"], lw=1.8, label="Platform combined")
    b.plot(t, c["tri"][:, axis], c=K["tri"], lw=.8, label="  tripod"); b.plot(t, c["hex"][:, axis], c=K["hexa"], lw=.8, label="  hexapod")
    b.axhline(S_comb[axis], c=K["lim"], ls="--", lw=.9, label="combined stroke limit (derated)"); b.axhline(-S_comb[axis], c=K["lim"], ls="--", lw=.9); b.axhline(0, c="k", lw=.5)
    b.set_ylabel(f"{name}\nposition (m)"); b.legend(ncol=4, fontsize=8, loc="lower left", bbox_to_anchor=(0, 1.0), frameon=False); b.grid(alpha=.3)
ax[3].set_xlabel("time in lap (s)"); fig.suptitle(f"Combined platform motion over the lap  ({stem}; k_f={kf_lap}; centring on; untuned)", fontsize=11)
fig.tight_layout(); fig.savefig(out_dir / "platform_B_lap.png", dpi=110); plt.close(fig)

# ---------------- centre-return metrics
print(f"Centre-return check, {stem}, k_f={kf_lap} (combined position vs combined stroke)")
for axis, name in enumerate(("surge", "sway")):
    p = c["pos"][:, axis]; v = np.gradient(p, dtl); S = S_comb[axis]
    beyond = np.abs(p) > 0.5 * S; runs = np.diff(np.concatenate([[0], beyond.astype(int), [0]])); dw = (np.flatnonzero(runs == -1) - np.flatnonzero(runs == 1)) * dtl
    print(f"  {name}: within 10% of centre {np.mean(np.abs(p) < .1 * S) * 100:3.0f}% of time | beyond 50% of stroke {np.mean(beyond) * 100:3.0f}% | beyond 80% {np.mean(np.abs(p) > .8 * S) * 100:4.1f}% | "
          f"longest stay beyond 50% {dw.max() if len(dw) else 0:4.1f} s | mean |pos| {np.mean(np.abs(p)) / S * 100:3.0f}% of stroke")
