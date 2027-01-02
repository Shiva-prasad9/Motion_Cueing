"""Drive the road manoeuvres one after another, with only a short straight between them, and compare parameter sets.

Usage: python scripts/back_to_back.py [--gap 1.0]      writes docs/road/back_to_back.md
Braking comes last because it ends at a standstill. Every order of the five other manoeuvres is run.
"""
import argparse
import itertools

import numpy as np

from mcue.cueing import limit_array, load_platform, load_profile, run_washout, washout_config_from_dict
from mcue.evaluation.perception import incongruence
from mcue.motion_input import CHANNELS, MotionInput
from mcue.paths import CONFIG, DOCS
from mcue.sources.road import manoeuvres

TRANSLATION_AND_YAW = (0, 1, 2, 3, 4, 8)      # tripod x, y, yaw; hexapod x, y, yaw (cueing AXES order)


def chain(pieces):
    data = {c: np.concatenate([getattr(m, c) for m in pieces]) for c in CHANNELS}
    t = np.arange(len(data["v"])) / pieces[0].rate_hz
    return MotionInput(t=t, meta={"source": "road_chain", "version": "1"}, **data).validate()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--gap", type=float, default=1.0, help="straight driving between manoeuvres, s")
    gap = ap.parse_args().gap
    lim = load_platform(path=CONFIG / "platform.generic.yaml")
    table = limit_array(lim)[:, 0]
    sets = {"start": load_profile("road")}
    for label, path in (("hand-tuned", "washout.tuned.yaml"), ("optimised, shared", "optimised/shared.yaml")):
        if (CONFIG / "road" / path).exists():
            sets[label] = load_profile("road", CONFIG / "road" / path)
    scale = [sets["start"]["target_scale"]] * 3

    base = manoeuvres.load_parameters()
    tight = dict(base, lead_in_s=0.0, tail_s=gap)
    pieces = {n: manoeuvres.build(n, tight) for n in manoeuvres.MANOEUVRES}
    isolated = {n: manoeuvres.build(n) for n in manoeuvres.MANOEUVRES}
    lead = int(round(base["lead_in_s"] * 100))
    first = [n for n in pieces if n != "braking"]
    orders = [list(o) + ["braking"] for o in itertools.permutations(first)]

    rows = []
    for label, s in sets.items():
        cfg = washout_config_from_dict(s)
        alone = {}      # same time window (manoeuvre + gap) when driven on its own, from a centred platform
        for n, mi in isolated.items():
            e = incongruence(mi, run_washout(mi, cfg, lim), None, scale)["pmi"]
            alone[n] = e[lead:lead + len(pieces[n].t)].mean()
        pmi, extra, offset, stop, worst_stop = [], [], [], [], []
        for order in orders:
            mi = chain([pieces[n] for n in order])
            out = run_washout(mi, cfg, lim)
            e = incongruence(mi, out, None, scale)["pmi"]
            share = np.abs(np.column_stack([out["tripod"], out["hexapod"]]) / table)[:, TRANSLATION_AND_YAW]
            start = 0
            for k, n in enumerate(order):
                end = start + len(pieces[n].t)
                extra.append(e[start:end].mean() - alone[n])
                if k:
                    offset.append(100 * share[start].max())
                start = end
            pmi.append(e.mean())
            near = 100 * (share > 0.95).mean(axis=0)
            stop.append(near.max())
        rest = np.mean([incongruence(chain([pieces[n] for n in o]), None, None, scale)["pmi"].mean() for o in orders[:1]])
        rows.append(f"| {label} | {np.mean(pmi):.2f} | {rest:.2f} | {np.mean(extra):+.2f} | {max(extra):+.2f} | "
                    f"{np.mean(offset):.0f} | {max(offset):.0f} | {np.mean(stop):.1f} | {max(stop):.1f} |")
    text = ["# Back-to-back manoeuvres (road)", "",
            f"Written by `scripts/back_to_back.py` with {gap:g} s of straight driving between manoeuvres; {len(orders)} orders, "
            "braking always last. Generic platform, translation and yaw axes.", "",
            "Added PMI: each manoeuvre inside the chain minus the same manoeuvre driven alone from a centred platform.",
            "Offset: largest axis position at the moment a manoeuvre starts. End stop: share of time the worst axis is",
            "within 5 % of its limit.", "",
            "| Parameters | PMI, whole chain | PMI at rest | added PMI, mean | added PMI, worst | offset at start %, mean | "
            "offset %, worst | end stop %, mean | end stop %, worst order |", "|---" * 9 + "|", *rows]
    (DOCS / "road" / "back_to_back.md").write_text("\n".join(text) + "\n")
    print("\n".join(rows))


if __name__ == "__main__":
    main()
