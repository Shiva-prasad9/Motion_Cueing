"""Optimise the road washout offline: one set for all manoeuvres, then one set per manoeuvre.

Usage: python scripts/optimise.py          (weights and bounds: config/road/cost.yaml; generic platform)
Writes config/road/optimised/*.yaml, docs/road/optimisation.md and figures of the shared set.
"""
from datetime import date

import numpy as np
import yaml

from mcue.cueing import limit_array, load_platform, load_profile, run_washout, washout_config_from_dict
from mcue.evaluation.metrics import detail
from mcue.evaluation.perception import incongruence
from mcue.evaluation.report import export
from mcue.optimisation.cost import ManoeuvreCost, load_cost_config, weights_for
from mcue.optimisation.search import Objective, optimise, read
from mcue.paths import CONFIG, DOCS
from mcue.sources.road import manoeuvres


def main():
    cfg = load_cost_config()
    start = load_profile("road")
    hand_path = CONFIG / "road" / "washout.tuned.yaml"
    hand = load_profile("road", hand_path) if hand_path.exists() else start
    lim = load_platform(path=CONFIG / "platform.generic.yaml")
    scale = start["target_scale"]
    mis = {n: manoeuvres.build(n) for n in manoeuvres.MANOEUVRES}
    costs = {n: ManoeuvreCost(mi, weights_for(cfg, n), lim, scale) for n, mi in mis.items()}
    space, search = cfg["parameters"], cfg["search"]
    out_dir = CONFIG / "road" / "optimised"
    out_dir.mkdir(exist_ok=True)

    def save(name, settings):
        head = f"# Optimised offline ({name}), {date.today()}, scripts/optimise.py, weights in config/road/cost.yaml\n"
        (out_dir / f"{name}.yaml").write_text(head + yaml.safe_dump(settings, sort_keys=False))

    print("shared set ...", flush=True)
    objective = Objective(list(costs.values()), start, space)
    info, check_info = {}, {}
    shared = optimise(objective, search, [start, hand], info=info)
    print("shared set, second seed ...", flush=True)      # an unseeded-by-hand repeat, to see how repeatable the search is
    check = optimise(objective, dict(search, seed=search["seed"] + 1), [start], info=check_info)
    if check_info["cost"] < info["cost"]:
        shared, check, info, check_info = check, shared, check_info, info
    save("shared", shared)
    own = {}
    for n in mis:
        print(n, "...", flush=True)
        own[n] = optimise(Objective([costs[n]], start, space), search, [start, hand, shared])
        save(n, own[n])

    cases = lambda n: (("start", start), ("hand-tuned", hand), ("optimised, shared", shared), ("optimised, own", own[n]))
    rows, sums = [], {}
    for n, mi in mis.items():
        rest = incongruence(mi, None, None, [scale] * 3)["mean"]
        axis, second = ("surge", "pitch") if n == "braking" else ("sway", "yaw")
        for label, s in cases(n):
            t = costs[n].terms(s)
            out = run_washout(mi, washout_config_from_dict(s), lim)
            d = detail(mi, out, s, limit_array(lim), scale)
            pmi = incongruence(mi, out, None, [scale] * 3)["mean"]
            stop = t["end_stop"] / costs[n].weights["end_stop"] * 100 if costs[n].weights["end_stop"] else float("nan")
            sums.setdefault(label, []).append(t["total"])
            rows.append(f"| {n.replace('_', ' ')} | {label} | {t['total']:.2f} | {t['error']:.2f} | {pmi:.2f} | {rest:.2f} | "
                        f"{axis} {d[axis]['corr']:.2f} / {d[axis]['peak_ratio']:.2f} | "
                        f"{second} {d[second]['corr']:.2f} / {d[second]['peak_ratio']:.2f} | {stop:.0f} |")
    table = ["| Parameter | range | start | hand-tuned | shared | shared, other seed | " + " | ".join(n.replace("_", " ") for n in mis) + " |",
             "|---" * (len(mis) + 6) + "|"]
    table += [f"| `{k}` | {space[k][0]:g}-{space[k][1]:g} | " +
              " | ".join(f"{read(s, k):.3g}" for s in (start, hand, shared, check, *own.values())) + " |" for k in space]
    means = ", ".join(f"{k} {np.mean(v):.2f}" for k, v in sums.items())
    text = ["# Offline optimisation of the classical washout (road)", "",
            f"Written {date.today()} by `scripts/optimise.py`; weights and bounds in `config/road/cost.yaml`, generic platform, "
            f"target scale {scale}.", "",
            "Cost J: perceived error relative to a platform at rest (1 = no better than rest) plus penalties for travel,",
            "velocity and end stops (`src/mcue/optimisation/cost.py`). Correlation / peak ratio per axis; a low peak ratio",
            "means the optimiser lowered the error by muting that motion.", "",
            "**Limits:** manoeuvres are idealised and the same six are used to optimise and to report, so nothing here shows",
            "how a set performs on a manoeuvre it has not seen. Scores are model predictions, not human ratings.", "",
            f"Mean J over the six manoeuvres: {means}.", "",
            f"Repeatability: two searches for the shared set with different random seeds reached J = {info['cost']:.3f} "
            f"and {check_info['cost']:.3f} ({info['generations']} and {check_info['generations']} generations, "
            f"limit {search['generations']}). The better one is used. Parameter differences between them show which values "
            "the cost barely depends on.", "",
            "| Manoeuvre | Parameters | J | error / rest | PMI | PMI at rest | main axis corr / peak | second axis corr / peak | end stop % |",
            "|---" * 9 + "|", *rows, "", "## Parameter values", "", *table]
    (DOCS / "road" / "optimisation.md").write_text("\n".join(text) + "\n")
    export(shared, DOCS / "road" / "optimised_shared", source="config/road/optimised/shared.yaml")
    print("mean J:", means)


if __name__ == "__main__":
    main()
