"""One figure per road manoeuvre with all six axes: car, classical (hand-tuned) and optimised classical.

Usage: python scripts/plot_comparison.py      (generic platform) writes, per manoeuvre:
  docs/road/comparison/<manoeuvre>.png   physical signals at the driver
  docs/road/perceived/<manoeuvre>.png    the same after the vestibular model, with the PMI over time
Jerks (defined in evaluation/metrics.py) are marked where the simulator signal changes much faster than the car's.
"""
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.lines import Line2D
from matplotlib.patches import Patch

from mcue.cueing import load_platform, load_profile, run_washout, washout_config_from_dict
from mcue.evaluation.metrics import AXES, NEGLIGIBLE, UNITS, compare, jerk_limits, signals
from mcue.evaluation.perception import incongruence
from mcue.paths import CONFIG, DOCS
from mcue.sources.road import manoeuvres

CAR, CLASSICAL, OPTIMISED, JERK = "#3a3a38", "#2a78d6", "#eb6834", "#e34948"
SETS = (("classical", "washout.tuned.yaml", CLASSICAL), ("optimised", "optimised/shared.yaml", OPTIMISED))
MIN_SPAN = (0.01, 0.01, 0.01, 0.1, 0.1, 0.1)   # every panel fits its own data; this only keeps a zero signal from showing rounding noise
THRESHOLD = (0.17, 0.17, 0.17, 3.0, 3.0, 3.0)   # perception thresholds (config/perception.yaml)


def spans(mask, t, pad=0.08):
    """Merged (start, end) times of the True runs."""
    result = []
    for i in np.flatnonzero(mask):
        a, b = t[i] - pad, t[i] + pad
        if result and a <= result[-1][1]:
            result[-1][1] = b
        else:
            result.append([a, b])
    return result


def perceived_figure(name, mi, runs, path):
    """Perceived signals in multiples of the perception threshold, and the PMI over time.

    `runs` maps label -> (colour, incongruence result). The steady response to gravity is taken out of both the car
    and the simulator (the model is linear), so heave shows changes only.
    """
    rest = runs["rest"][1]
    thr = np.array([0.17] * 3 + [np.radians(3.0)] * 3)
    steady = rest["perceived_sim"]                      # platform at rest: gravity only
    car = (rest["perceived_vehicle"] - steady) / thr
    sims = {k: (c, (r["perceived_sim"] - steady) / thr, r) for k, (c, r) in runs.items() if k != "rest"}
    fig = plt.figure(figsize=(18, 16))
    grid = fig.add_gridspec(4, 2, height_ratios=[1, 1, 1, 1.15])
    t = mi.t
    for i, axis in enumerate(AXES):
        a = fig.add_subplot(grid[i % 3, i // 3])
        a.plot(t, car[:, i], "--", color=CAR, lw=1.8, zorder=3)
        for colour, sim, _ in sims.values():
            a.plot(t, sim[:, i], color=colour, lw=2.0)
        values = np.concatenate([car[:, i], *(v[1][:, i] for v in sims.values())])
        lo, hi = min(values.min(), 0.0), max(values.max(), 0.0)
        pad = max(0.08 * (hi - lo), 0.05)
        a.set_ylim(lo - pad, hi + pad)
        note = "  |  ".join(f"{k}: mean error {np.abs(r['e'][:, i]).mean():.2f}" for k, (_, _, r) in sims.items())
        if np.abs(values).max() < 1.0:
            note += "   (all below threshold: magnified)"
        else:
            for sign in (1, -1):
                if lo - pad < sign < hi + pad:
                    a.axhline(sign, color="#8a8a86", lw=0.9, ls=":", zorder=1)
        a.set_title(f"perceived {axis}", loc="left", fontweight="bold", fontsize=15, pad=24)
        a.text(0, 1.02, note, transform=a.transAxes, fontsize=11.5, color="#555552")
        a.set_ylabel("x threshold")
        a.grid(alpha=0.25)
    a = fig.add_subplot(grid[3, :])
    a.plot(t, rest["pmi"], "--", color="#8a8a86", lw=1.6)
    for colour, _, r in sims.values():
        a.plot(t, r["pmi"], color=colour, lw=2.2)
    a.set_ylim(0, None)
    a.set_title("PMI over time: size of the six-axis perceived error (lower is better)", loc="left", fontweight="bold", fontsize=15)
    a.set_ylabel("x threshold"); a.set_xlabel("time (s)"); a.grid(alpha=0.25)
    fig.suptitle(f"{name.replace('_', ' ').title()}: what the vestibular model predicts the driver perceives\nmean PMI:  "
                 + "   |   ".join(f"{k} {r['mean']:.2f}" for k, (_, _, r) in sims.items())
                 + f"   |   platform at rest {rest['mean']:.2f}", fontsize=18)
    handles = [Line2D([], [], color=CAR, ls="--", lw=2, label="car"),
               Line2D([], [], color=CLASSICAL, lw=3, label="classical (hand-tuned)"),
               Line2D([], [], color=OPTIMISED, lw=3, label="optimised classical (one set)"),
               Line2D([], [], color="#8a8a86", ls="--", lw=1.6, label="platform at rest (PMI panel)"),
               Line2D([], [], color="#8a8a86", ls=":", lw=1.2, label="perception threshold")]
    fig.legend(handles=handles, loc="lower center", bbox_to_anchor=(0.5, 0.018), ncol=5, frameon=False, fontsize=13)
    fig.text(0.5, 0.005, "Model prediction (vestibular model after Ellensohn 2019, eq. 5.10), not a driver's report. "
             "Generic platform, idealised manoeuvres.", ha="center", fontsize=11, color="#555552")
    fig.tight_layout(rect=(0, 0.045, 1, 0.975), h_pad=1.8, w_pad=2.5)
    fig.savefig(path, dpi=200)
    plt.close(fig)


def main():
    lim = load_platform(path=CONFIG / "platform.generic.yaml")
    sets = [(label, load_profile("road", CONFIG / "road" / path), colour) for label, path, colour in SETS]
    scale = sets[0][1]["target_scale"]
    assert all(s["target_scale"] == scale for _, s, _ in sets), "sets use different target scales"
    out_dir = DOCS / "road" / "comparison"
    out_dir.mkdir(parents=True, exist_ok=True)
    seen_dir = DOCS / "road" / "perceived"
    seen_dir.mkdir(exist_ok=True)
    plt.rcParams.update({"font.size": 13, "axes.spines.top": False, "axes.spines.right": False})

    for name in manoeuvres.MANOEUVRES:
        mi = manoeuvres.build(name)
        runs, pmi, scored = [], {}, {}
        for label, s, colour in sets:
            out = run_washout(mi, washout_config_from_dict(s), lim)
            target, sim = signals(mi, out, scale)
            runs.append((label, colour, sim))
            result = incongruence(mi, out, None, [scale] * 3)
            scored[label], pmi[label] = (colour, result), result["mean"]
        still = incongruence(mi, None, None, [scale] * 3)
        rest = still["mean"]
        perceived_figure(name, mi, dict(scored, rest=(None, still)), seen_dir / f"{name}.png")

        fig, ax = plt.subplots(3, 2, figsize=(18, 13), sharex=True)
        count = dict.fromkeys(pmi, 0)
        for i, axis in enumerate(AXES):
            a = ax[i % 3, i // 3]
            limit = jerk_limits(target, mi.rate_hz)[i]
            notes = []
            for label, colour, sim in runs:
                found = spans(np.abs(np.gradient(sim[:, i])) * mi.rate_hz > limit, mi.t)
                count[label] += len(found)
                for x0, x1 in found:
                    if label == "classical":
                        a.axvspan(x0, x1, color=JERK, alpha=0.22, lw=0)
                    else:      # strip along the bottom edge, so the two sets stay distinguishable
                        a.axvspan(x0, x1, ymin=0, ymax=0.06, color=OPTIMISED, lw=0)
                m = compare(target[:, i], sim[:, i], mi.rate_hz, floor=NEGLIGIBLE[i])
                if m["corr"] is not None:
                    notes.append(f"{label}: correlation {m['corr']:.2f}, peak ratio {m['peak_ratio']:.2f}")
            a.plot(mi.t, target[:, i], "--", color=CAR, lw=1.8, zorder=3)
            for label, colour, sim in runs:
                a.plot(mi.t, sim[:, i], color=colour, lw=2.0)
            values = np.concatenate([target[:, i], *(r[2][:, i] for r in runs)])
            lo, hi = min(values.min(), 0.0), max(values.max(), 0.0)
            pad = max(0.08 * (hi - lo), MIN_SPAN[i])
            a.set_ylim(lo - pad, hi + pad)
            if np.abs(values).max() < THRESHOLD[i]:
                if np.abs(values).max() > MIN_SPAN[i]:
                    notes.append(f"all below the perception threshold (±{THRESHOLD[i]:g}): magnified")
            else:
                for sign in (1, -1):
                    if lo - pad < sign * THRESHOLD[i] < hi + pad:
                        a.axhline(sign * THRESHOLD[i], color="#8a8a86", lw=0.9, ls=":", zorder=1)
            a.set_title(f"{axis}  ({UNITS[i]})", loc="left", fontweight="bold", fontsize=15, pad=24)
            a.text(0, 1.02, "    |    ".join(notes) if notes else "car signal is zero or negligible on this axis",
                   transform=a.transAxes, fontsize=11.5, color="#555552")
            a.grid(alpha=0.25)
        for a in ax[2]:
            a.set_xlabel("time (s)")

        fig.suptitle(f"{name.replace('_', ' ').title()}\nPMI (lower is better):  classical {pmi['classical']:.2f}   |   "
                     f"optimised {pmi['optimised']:.2f}   |   platform at rest {rest:.2f}", fontsize=18)
        handles = [Line2D([], [], color=CAR, ls="--", lw=2, label=f"car (forces x{scale:g}, rotation x1)"),
                   Line2D([], [], color=CLASSICAL, lw=3, label="classical (hand-tuned)"),
                   Line2D([], [], color=OPTIMISED, lw=3, label="optimised classical (one set)"),
                   Patch(color=JERK, alpha=0.3, label=f"jerk, classical ({count['classical']})"),
                   Patch(color=OPTIMISED, label=f"jerk, optimised: strip at bottom ({count['optimised']})"),
                   Line2D([], [], color="#8a8a86", ls=":", lw=1.2, label="perception threshold")]
        fig.legend(handles=handles, loc="lower center", bbox_to_anchor=(0.5, 0.02), ncol=3, frameon=False, fontsize=13)
        fig.text(0.5, 0.006, "Generic platform (not a real product), idealised manoeuvres. PMI is a model prediction, not a "
                 "human rating. Jerk: change far faster than the car's (project definition).", ha="center", fontsize=11, color="#555552")
        fig.tight_layout(rect=(0, 0.075, 1, 0.97), h_pad=1.6, w_pad=2.5)
        fig.savefig(out_dir / f"{name}.png", dpi=200)
        plt.close(fig)
        print(f"{name:20s} jerks {count}")


if __name__ == "__main__":
    main()
