"""Washout verification plots. python scripts/f1/plot_washout.py [motion_file_stem] [k_f] [k_w]
Uses a gentler 'demo' scaling by default so motion is visible instead of pinned at the limits (NOT tuned)."""
import sys
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from pathlib import Path
from mcue.motion_input import MotionInput, G
from mcue.sources.f1.centreline import Centreline
from mcue.cueing import load_platform, load_washout_config, run_washout, limit_array
from mcue import _core

root = Path(__file__).resolve().parents[2]
stem = sys.argv[1] if len(sys.argv) > 1 else "synthetic_truth_flat"
kf = float(sys.argv[2]) if len(sys.argv) > 2 else 0.2
kw = float(sys.argv[3]) if len(sys.argv) > 3 else 0.3
fig_dir = root / "docs" / "f1" / "figures"; fig_dir.mkdir(exist_ok=True)
C = dict(demand="#222222", felt="#d62728", tilt="#1f77b4", tri="#2ca02c", hex="#ff7f0e", lim="#888888", sat="#ffb3b3")

mi = MotionInput.load(root / "data" / "motion" / f"{stem}.npz")
lim = load_platform(path=Path(__file__).resolve().parents[2] / "config" / "platform.generic.yaml"); L = limit_array(lim)
cfg = load_washout_config(profile="f1", **{"k_f": [kf] * 3, "k_w": [kw] * 3, "centring": True})
o = run_washout(mi, cfg, lim)
t, dt = mi.t, 1.0 / mi.rate_hz
d1 = lambda x: np.gradient(x, dt, axis=0)
tri, hexp, sat = o["tripod"], o["hexapod"], o["saturated"]
title_tag = f"{stem}   (demo scaling k_f={kf}, k_w={kw}, centring on; untuned)"

def shade(ax, flag):
    on = np.flatnonzero(np.diff(np.concatenate([[0], flag.astype(int), [0]])))
    for a, b in zip(on[::2], on[1::2]):
        ax.axvspan(t[a], t[min(b, len(t) - 1)], color=C["sat"], alpha=.6, lw=0)

# ---------- 1. track map coloured by speed, time ticks every 10 s
tc = Centreline.load(root / "data" / "tracks" / "interlagos_truth.npz")
s = np.cumsum(mi.v) * dt; s *= tc.length / s[-1]
px, py = np.interp(s, tc.s, tc.x), np.interp(s, tc.s, tc.y)
fig, ax = plt.subplots(figsize=(8.5, 7))
sc = ax.scatter(px, py, c=mi.v * 3.6, s=6, cmap="viridis"); plt.colorbar(sc, label="speed (km/h)")
for k in range(0, int(t[-1]), 10):
    i = int(k / dt); ax.plot(px[i], py[i], "o", c="k", ms=4); ax.annotate(f"{k}s", (px[i], py[i]), textcoords="offset points", xytext=(5, 5), fontsize=9)
ax.annotate("start / finish", (px[0], py[0]), textcoords="offset points", xytext=(-60, -14), fontsize=9, color="red"); ax.plot(px[0], py[0], "r*", ms=12)
ax.set_aspect("equal"); ax.set_xlabel("x (m)"); ax.set_ylabel("y (m)"); ax.set_title("Track (Interlagos) with lap time marks"); ax.grid(alpha=.25)
fig.tight_layout(); fig.savefig(fig_dir / "washout_1_track.png", dpi=110); plt.close(fig)

# ---------- helpers: platform accelerations into the cabin frame, felt specific force
psi_it, psi_th = tri[:, 2], hexp[:, 5]
def rot(x, y, psi): c, s_ = np.cos(psi), np.sin(psi); return c * x - s_ * y, s_ * x + c * y
a_tri = d1(d1(tri[:, :2])); a_hex = d1(d1(hexp[:, :3]))
tx, ty = rot(a_tri[:, 0], a_tri[:, 1], -psi_it)                     # inertial -> tripod frame
tx, ty = tx + a_hex[:, 0], ty + a_hex[:, 1]                          # add hexapod (tripod frame)
cx, cy = rot(tx, ty, -psi_th)                                        # -> cabin frame
felt_x_tr, felt_y_tr = cx, cy
pitch, roll = hexp[:, 4], hexp[:, 3]
felt_x = cx - G * np.sin(pitch)                                      # f_x = a_x - g sin(pitch about +y)
felt_y = cy + G * np.sin(roll)                                       # f_y = a_y + g sin(roll about +x)
felt_z = a_hex[:, 2]

# ---------- 2. demand vs felt
fig, ax = plt.subplots(3, 1, figsize=(13, 9), sharex=True)
for a, dem, fl, tr_only, name in ((ax[0], kf * mi.f_x, felt_x, felt_x_tr, "Surge (forward)"), (ax[1], kf * mi.f_y, felt_y, felt_y_tr, "Sway (left)")):
    a.plot(t, dem, c=C["demand"], lw=1.6, label="demand (scaled)"); a.plot(t, fl, c=C["felt"], lw=1.1, label="felt = platform motion + tilt")
    a.plot(t, tr_only, c=C["tilt"], lw=.8, ls="--", label="platform motion only (no tilt)"); a.set_ylabel(f"{name}\nspecific force (m/s²)"); a.grid(alpha=.3)
ax[2].plot(t, kf * (mi.f_z - G), c=C["demand"], lw=1.6, label="demand (scaled)"); ax[2].plot(t, felt_z, c=C["felt"], lw=1.1, label="felt (hexapod heave)")
ax[2].set_ylabel("Heave (m/s²)"); ax[2].legend(loc="lower right", ncol=2, fontsize=8); ax[2].grid(alpha=.3); ax[2].set_xlabel("time in lap (s)")
ax[0].set_title("Is the driver getting the demanded force?  " + title_tag, fontsize=10)
fig.legend(*ax[0].get_legend_handles_labels(), loc="lower center", ncol=3, frameon=False, fontsize=9)
fig.tight_layout(rect=(0, 0.03, 1, 1)); fig.savefig(fig_dir / "washout_2_demand_vs_felt.png", dpi=150); plt.close(fig)

# ---------- generic 3-row (acc, vel, pos) grid
def kinematic_grid(cols, fname, title, unit_scale=1.0, unit="m"):
    """cols: list of (name, position series, limit row index, sat col index, colour)"""
    fig, ax = plt.subplots(3, len(cols), figsize=(4.6 * len(cols) + 1, 8.5), sharex=True, squeeze=False)
    for j, (name, pos, li, si, colr) in enumerate(cols):
        v = d1(pos); a = d1(v); lm = L[li]
        for r, (y, lab, lv) in enumerate(((a, "acceleration", lm[2]), (v, "velocity", lm[1]), (pos, "position", lm[0]))):
            ax[r, j].plot(t, y * unit_scale, c=colr, lw=1.1, label=name)
            if np.abs(y).max() > 0.2 * lv:       # a limit far above the data would flatten the curve
                ax[r, j].axhline(lv * unit_scale, c=C["lim"], ls="--", lw=.9, label="limit (derated)"); ax[r, j].axhline(-lv * unit_scale, c=C["lim"], ls="--", lw=.9)
            else:
                ax[r, j].text(0.01, 0.95, f"limit ±{lv * unit_scale:.0f} not reached", transform=ax[r, j].transAxes, va="top", fontsize=8, color=C["lim"])
            shade(ax[r, j], sat[:, si])
            ax[r, j].grid(alpha=.3)
            if j == 0: ax[r, j].set_ylabel(f"{lab}\n({unit}{'/s²' if r == 0 else '/s' if r == 1 else ''})")
        ax[0, j].set_title(name, fontsize=10); ax[2, j].set_xlabel("time in lap (s)")
    ax[0, 0].legend(loc="upper right", fontsize=8)
    fig.suptitle(title.replace(title_tag, "\n" + title_tag) + "\npink = axis at a limit", fontsize=10); fig.tight_layout(); fig.savefig(fig_dir / fname, dpi=110); plt.close(fig)

kinematic_grid([("Tripod X", tri[:, 0], 0, 0, C["tri"]), ("Tripod Y", tri[:, 1], 1, 1, C["tri"])], "washout_3_tripod.png", "Tripod (low frequency)  " + title_tag)
kinematic_grid([("Hexapod X", hexp[:, 0], 3, 3, C["hex"]), ("Hexapod Y", hexp[:, 1], 4, 4, C["hex"]), ("Hexapod Z (heave)", hexp[:, 2], 5, 5, C["hex"])],
               "washout_4_hexapod_translation.png", "Hexapod translation (high frequency)  " + title_tag)
deg = 180 / np.pi
kinematic_grid([("Hexapod roll", hexp[:, 3], 6, 6, C["tilt"]), ("Hexapod pitch", hexp[:, 4], 7, 7, C["tilt"])], "washout_5_tilt.png",
               "Hexapod roll / pitch (tilt coordination + rotation)  " + title_tag, unit_scale=deg, unit="°")
kinematic_grid([("Tripod yaw", tri[:, 2], 2, 2, C["tri"]), ("Hexapod yaw", hexp[:, 5], 8, 8, C["hex"])], "washout_6_yaw.png",
               "Yaw split: tripod (low) and hexapod (high)  " + title_tag, unit_scale=deg, unit="°")

# ---------- 7. isolated washout check: sustained push vs short pulse
fs = mi.rate_hz; N = int(60 * fs); tt = np.arange(N) / fs
cfg1 = load_washout_config(profile="f1", **{"k_f": [1, 1, 1], "k_tilt": [1, 1], "tilt_soft_limit": False, "centring": True})
def case(fx):
    f = np.zeros((N, 3)); f[:, 2] = G; f[:, 0] = fx
    w = _core.ClassicalWashout(cfg1, lim); cfg1.fs_hz = fs
    return w.run(f, np.zeros((N, 3)), 1 / fs)
fig, ax = plt.subplots(3, 2, figsize=(12, 8), sharex=True)
for j, (fx, name) in enumerate(((np.where((tt > 5) & (tt < 35), 2.0, 0.0), "Sustained 2 m/s² surge for 30 s"), (np.where((tt > 5) & (tt < 5.6), 3.0, 0.0), "Short 0.6 s pulse of 3 m/s²"))):
    r = case(fx)
    ax[0, j].plot(tt, fx, c=C["demand"], label="demand"); ax[0, j].set_ylabel("surge demand (m/s²)"); ax[0, j].legend(loc="upper right", fontsize=8)
    ax[1, j].plot(tt, r["tripod"][:, 0], c=C["tri"], label="tripod X"); ax[1, j].plot(tt, r["hexapod"][:, 0], c=C["hex"], label="hexapod X"); ax[1, j].axhline(0, c=C["lim"], lw=.6)
    ax[1, j].set_ylabel("position (m)"); ax[1, j].legend(loc="upper right", fontsize=8)
    ax[2, j].plot(tt, r["hexapod"][:, 4] * deg, c=C["tilt"], label="hexapod pitch (negative = nose up)"); ax[2, j].axhline(0, c=C["lim"], lw=.6)
    ax[2, j].set_ylabel("pitch (°)"); ax[2, j].legend(loc="upper right", fontsize=8); ax[2, j].set_xlabel("time (s)"); ax[0, j].set_title(name, fontsize=10)
    for a in ax[:, j]: a.grid(alpha=.3)
fig.suptitle("Washout mechanics check (centring on): sustained push -> platforms return to centre, tilt holds; pulse -> moves then returns", fontsize=10)
fig.tight_layout(); fig.savefig(fig_dir / "washout_7_mechanics_check.png", dpi=110); plt.close(fig)
print("done", sorted(p.name for p in fig_dir.glob("washout_*.png")))
