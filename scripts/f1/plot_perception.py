"""First perception result: classical washout on the real Interlagos lap, scored by perceived motion incongruence (PMI).

Usage: python scripts/f1/plot_perception.py [circuit]   (default interlagos)
Writes docs/f1/figures/perception_{1_track,2_timeline,3_axes}.png and docs/f1/classical_baseline.md.
Published outputs use the GENERIC platform file only.
"""
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.colors import LinearSegmentedColormap

from mcue.cueing import load_platform, load_washout_config, run_washout
from mcue.motion_input import MotionInput
from mcue.evaluation.perception import AXES6, incongruence, load_perception_config
from mcue.evaluation.segments import segment_lap
from mcue.sources.f1.centreline import Centreline

ROOT = Path(__file__).resolve().parents[2]
name = sys.argv[1] if len(sys.argv) > 1 else "interlagos"
fig_dir = ROOT / "docs" / "f1" / "figures"

# palette: reference instance (light surface), validated slots 1-3; sequential blue ramp
INK, INK2, GRID = "#191919", "#666666", "#e7e7e7"
BLUE, ORANGE, AQUA = "#257de0", "#f47230", "#00b894"
RAMP = ["#cce3fd", "#9dc8f7", "#6aabf1", "#338ced", "#1b64be", "#0e3d7e"]
plt.rcParams.update({"font.size": 9, "axes.edgecolor": INK2, "axes.labelcolor": INK, "text.color": INK, "xtick.color": INK2,
                     "ytick.color": INK2, "axes.grid": True, "grid.color": GRID, "grid.linewidth": 0.6, "axes.axisbelow": True,
                     "axes.spines.top": False, "axes.spines.right": False, "figure.facecolor": "white", "axes.facecolor": "white"})

mi = MotionInput.load(ROOT / "data" / "motion" / f"openf1_{name}.npz")
cfg = load_washout_config(profile="f1")
lim = load_platform(path=ROOT / "config" / "platform.generic.yaml")
out = run_washout(mi, cfg, lim)
pcfg = load_perception_config()
res, rest = incongruence(mi, out, pcfg), incongruence(mi, None, pcfg)
segs = segment_lap(mi)
t, pmi = res["t"], res["pmi_smooth"]

# ---------------- figure 2: timeline in the style of the reference (segments, one curve, dashed lap mean)
fig, ax = plt.subplots(figsize=(13, 5.2))
ax.plot(t, pmi, color=BLUE, lw=2)
ax.axhline(1.0, color=INK2, lw=0.8)
ax.text(t[-1], 1.0, " 1 = perception threshold", va="bottom", ha="right", fontsize=8, color=INK2)
ax.axhline(res["mean"], color=BLUE, lw=1.4, ls=(0, (4, 3)))
ymax = max(pmi.max() * 1.18, 2.0)
ax.text(t[-1], res["mean"], f" lap mean {res['mean']:.1f}", va="bottom", ha="right", fontsize=8, color=INK)
for s in segs:
    ax.axvline(s.t0, color=INK2, lw=0.8, ls=(0, (4, 3)))
    ax.text((s.t0 + s.t1) / 2, ymax * 0.985, s.label, rotation=90, va="top", ha="center", fontsize=8, color=INK2)
ax.axvline(segs[-1].t1, color=INK2, lw=0.8, ls=(0, (4, 3)))
ax.set_xlim(0, t[-1]); ax.set_ylim(0, ymax)
ax.set_xlabel("Time (s)"); ax.set_ylabel("Perceived motion incongruence (threshold multiples)")
ax.set_title(f"{name.capitalize()} lap, classical washout (neutral starting values): predicted perceived incongruence, 2 s moving average",
             fontsize=10, loc="left")
fig.text(0.01, 0.005, "Model prediction, not a human rating. Reconstructed OpenF1 lap: supports comparing algorithms, not claims about what a driver feels.",
         fontsize=7.5, color=INK2)
fig.tight_layout(rect=(0, 0.02, 1, 1)); fig.savefig(fig_dir / "perception_2_timeline.png", dpi=120); plt.close(fig)

# ---------------- figure 1: track coloured by PMI
tc = Centreline.load(ROOT / "data" / "tracks" / f"{name}.npz")
s = np.cumsum(mi.v) / mi.rate_hz; s *= tc.length / s[-1]
px, py = np.interp(s, tc.s, tc.x), np.interp(s, tc.s, tc.y)
fig, ax = plt.subplots(figsize=(9.5, 7.2))
ax.grid(False)
sc = ax.scatter(px, py, c=pmi, s=9, cmap=LinearSegmentedColormap.from_list("blue", RAMP), vmin=0, vmax=pmi.max())
cb = plt.colorbar(sc, ax=ax, shrink=0.75, orientation="horizontal", pad=0.07); cb.set_label("Perceived motion incongruence (threshold multiples)")
for k, sg in enumerate(segs, 1):
    i = min(int(sg.t0 * mi.rate_hz), len(px) - 1)
    ax.plot(px[i], py[i], "o", ms=9, mfc="white", mec=INK, mew=1)
    ax.text(px[i], py[i], str(k), ha="center", va="center", fontsize=6.5, color=INK)
ax.plot(px[0], py[0], marker="*", ms=24, color=INK, ls="none", zorder=2.5)   # under the segment circles, which overlap it
ax.set_aspect("equal"); ax.set_xlabel("x (m)"); ax.set_ylabel("y (m)")
ax.set_title(f"{name.capitalize()}: where the classical washout differs from the vehicle (star = start; numbers = segment starts)", fontsize=10, loc="left")
ax.text(1.03, 0.98, "\n".join(f"{k:2d}  {sg.label}" for k, sg in enumerate(segs, 1)), transform=ax.transAxes, va="top", fontsize=8, color=INK)
fig.tight_layout(); fig.savefig(fig_dir / "perception_1_track.png", dpi=120, bbox_inches="tight"); plt.close(fig)

# ---------------- figure 3: which axes contribute (threshold-normalised |error|, smoothed)
fig, axs = plt.subplots(2, 1, figsize=(13, 6.2), sharex=True)
groups = (("Specific force error (translation)", (0, 1, 2), ("surge  f_x", "sway  f_y", "heave  f_z")),
          ("Angular velocity error (rotation)", (3, 4, 5), ("roll rate", "pitch rate", "yaw rate")))
for a, (title, cols, labels) in zip(axs, groups):
    for col, lab, c in zip(cols, labels, (BLUE, ORANGE, AQUA)):
        a.plot(t, res["e_smooth"][:, col], color=c, lw=2, label=lab)
    a.axhline(1.0, color=INK2, lw=0.8)
    a.set_ylabel("|error| (threshold multiples)"); a.set_title(title, fontsize=9, loc="left")
    a.legend(loc="upper right", frameon=False, ncol=3, fontsize=8)
    for sg in segs: a.axvline(sg.t0, color=INK2, lw=0.6, ls=(0, (4, 3)))
    a.set_xlim(0, t[-1]); a.set_ylim(bottom=0)
axs[1].set_xlabel("Time (s)")
fig.tight_layout(); fig.savefig(fig_dir / "perception_3_axes.png", dpi=120); plt.close(fig)

# ---------------- numbers
rows = []
for sg in segs:
    m = (t >= sg.t0) & (t < sg.t1) if sg is not segs[-1] else (t >= sg.t0)
    rows.append((sg.label, sg.t0, sg.t1, res["pmi"][m].mean(), rest["pmi"][m].mean()))
print(f"{name}: lap mean PMI {res['mean']:.2f}  rms {res['rms']:.2f}  time above 1 threshold {100*res['frac_above_threshold']:.0f}%  "
      f"| platform at rest (scale reference): mean {rest['mean']:.2f}")
print("per-axis mean |error| (threshold multiples):", {a: round(float(np.abs(res['e'][:, i]).mean()), 2) for i, a in enumerate(AXES6)})
for r in rows: print("  %-28s %5.1f-%5.1f s  PMI %.2f   (at rest %.2f)" % r)
lines = [f"# Classical washout baseline: {name}", "",
         "Generated by `scripts/f1/plot_perception.py`. PMI = perceived motion incongruence in multiples of the perception threshold "
         "(`docs/f1/design_log.md`, section 12). Model prediction, not a human rating.", "",
         f"Settings: `config/f1/washout.yaml` (divider: complementary, order {cfg.divider_order}; washout order {cfg.washout_order}), neutral frequency values (k_f {list(cfg.k_f)}), generic platform, vehicle reference {'scaled by the fixed reference_scale' if pcfg.get('reference_scaled') else 'unscaled'}.", "",
         f"Lap mean PMI **{res['mean']:.2f}**, rms {res['rms']:.2f}, time above 1 threshold {100*res['frac_above_threshold']:.0f} %. "
         f"A platform that does not move gives {rest['mean']:.2f} (scale reference only).", "",
         "| # | Segment | from (s) | to (s) | mean PMI | platform at rest |", "|---|---|---|---|---|---|"]
lines += [f"| {k} | {r[0]} | {r[1]:.1f} | {r[2]:.1f} | {r[3]:.2f} | {r[4]:.2f} |" for k, r in enumerate(rows, 1)]
(ROOT / "docs" / "f1" / "classical_baseline.md").write_text("\n".join(lines) + "\n")
