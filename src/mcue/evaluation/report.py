"""Record manoeuvre results: one figure per manoeuvre (white background, for slides) and a results table.

Always uses the generic platform, so the records can be published.
"""
from __future__ import annotations

from datetime import date
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from ..cueing import limit_array, load_platform, load_washout_config, run_washout, washout_config_from_dict
from ..paths import CONFIG, DOCS
from ..sources.road import manoeuvres
from .metrics import detail
from .perception import incongruence

CAR, SIM, SECOND, STOP = "#444444", "#257de0", "#00b894", "#dc3c3d"


def _figure(name, mi, axes, data, path):
    fig, ax = plt.subplots(3, len(axes), figsize=(6.4 * len(axes), 8), sharex=True, squeeze=False)
    for j, axis in enumerate(axes):
        d, a = data[axis], ax[:, j]
        a[0].plot(mi.t, d["target"], "--", color=CAR, label="car (target)")
        a[0].plot(mi.t, d["sim"], color=SIM, label="simulator")
        a[0].set_title(f"{axis}   peak ratio {_fmt(d['peak_ratio'])}, shift {_fmt(d['shift_s'], '+.2f')} s, correlation {_fmt(d['corr'])}", fontsize=10)
        a[0].set_ylabel(d["unit"])
        if d["car_angle"] is not None:
            a[1].plot(mi.t, d["car_angle"], "--", color=CAR, label="car angle (scaled)")
        curves = [m["y"] for m in d["motion"]] + ([] if d["car_angle"] is None else [d["car_angle"]])
        reach = max(np.abs(c).max() for c in curves)
        for m, colour in zip(d["motion"], (SIM, SECOND)):
            # an end stop far outside the data would flatten the curves: then give its value in the legend instead
            near = m["limit"] <= 2.0 * reach
            a[1].plot(mi.t, m["y"], color=colour, label=m["name"] if near else f"{m['name']} (end stop ±{m['limit']:.2f})")
            if near:
                for sign in (1, -1):
                    a[1].axhline(sign * m["limit"], color=colour, lw=0.9, ls=":")
        a[1].set_ylabel("angle (°), dotted = end stop" if d["car_angle"] is not None else "travel (m), dotted = end stop")
        a[2].plot(mi.t, d["gain"], color=SIM)
        a[2].set_ylim(0, 1.1); a[2].set_ylabel("effective gain"); a[2].set_xlabel("time (s)")
        for x in a:
            x.grid(alpha=0.3)
        a[0].legend(fontsize=8, loc="upper right"); a[1].legend(fontsize=8, loc="upper right")
    fig.suptitle(name.replace("_", " "), fontsize=12)
    fig.tight_layout(); fig.savefig(path, dpi=110); plt.close(fig)


def _fmt(v, f=".2f"):
    return "-" if v is None else format(v, f)


def export(settings: dict, out_dir: Path | None = None, source: str = "config/road/washout.yaml") -> Path:
    """Run every manoeuvre with `settings` (a profile dict) and write figures and docs/road/results.md."""
    out_dir = out_dir or DOCS / "road"
    (out_dir / "figures").mkdir(parents=True, exist_ok=True)
    limits = load_platform(path=CONFIG / "platform.generic.yaml")
    scale = [settings["target_scale"]] * 3
    rows = []
    for name in manoeuvres.MANOEUVRES:
        mi = manoeuvres.build(name)
        out = run_washout(mi, washout_config_from_dict(settings), limits)
        data = detail(mi, out, settings, limit_array(limits), settings["target_scale"])
        axes = [a for a in ("surge", "sway", "roll", "pitch", "yaw") if data[a]["peak_ratio"] is not None]
        _figure(name, mi, axes, data, out_dir / "figures" / f"{name}.png")
        pmi = incongruence(mi, out, None, scale)["mean"]
        rest = incongruence(mi, None, None, scale)["mean"]
        for a in axes:
            d = data[a]
            rows.append(f"| {name.replace('_', ' ')} | {a} | {_fmt(d['peak_ratio'])} | {_fmt(d['shift_s'], '+.2f')} | "
                        f"{_fmt(d['corr'])} | {pmi:.2f} | {rest:.2f} | [figure](figures/{name}.png) |")
    text = ["# Road-car manoeuvre results (classical washout)", "",
            f"Written {date.today()} by `scripts/run_manoeuvres.py` with `{source}`, target scale {settings['target_scale']}, generic platform.",
            "Manoeuvres are ideal path kinematics on a flat road with assumed body roll and pitch, so these results test",
            "the algorithm, not what a driver would feel. PMI is a model prediction, not a human rating (see `docs/architecture.md`).", "",
            "Peak ratio: share of the target peak reproduced. Shift: positive = simulator late. Correlation: 1 = same shape.",
            "PMI is over the whole manoeuvre and all axes; compare it with the platform at rest.", "",
            "| Manoeuvre | Axis | Peak ratio | Shift (s) | Correlation | PMI | PMI at rest | Figure |",
            "|---|---|---|---|---|---|---|---|", *rows]
    (out_dir / "results.md").write_text("\n".join(text) + "\n")
    return out_dir / "results.md"
