"""Local tuning UI for the classical washout.

Usage: python scripts/tune_ui.py [circuit] [--port 8050] [--local]
then open http://127.0.0.1:8050. Serves on this machine only.

--local uses config/platform.local.yaml (private). Values are then saved to the git-ignored
config/washout.local.yaml; otherwise to config/f1/washout.tuned.yaml. config/f1/washout.yaml is never overwritten.
"""
from __future__ import annotations

import argparse
import copy
import json
from datetime import date
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import numpy as np
import yaml

from mcue.cueing import limit_array, load_platform, run_washout, washout_config_from_dict
from mcue.motion_input import MotionInput
from mcue.evaluation.perception import incongruence, load_perception_config
from mcue.evaluation.segments import segment_lap

ROOT = Path(__file__).resolve().parents[1]
PAGE = Path(__file__).with_suffix(".html")
STEP = 4       # plot every 4th sample (25 Hz); all numbers are computed at full rate


def P(path, group, label, lo, hi, step, text, index=None):
    key = path if index is None else f"{path}.{index}"
    return dict(key=key, path=path.split("."), index=index, group=group, label=label, min=lo, max=hi, step=step, text=text)


def T(path, group, label, text):
    return dict(key=path, path=path.split("."), index=None, group=group, label=label, toggle=True, text=text)


PARAMS = [
    P("scale.translational", "Input scaling", "Surge gain k_f x", 0.0, 1.0, 0.01, "Share of the car's forward/braking force sent to the platforms. Higher: stronger cues, more stroke.", 0),
    P("scale.translational", "Input scaling", "Sway gain k_f y", 0.0, 1.0, 0.01, "Share of the cornering force sent to the platforms. Higher: stronger cues, more stroke.", 1),
    P("scale.translational", "Input scaling", "Heave gain k_f z", 0.0, 1.0, 0.01, "Share of the vertical force change (above 1 g).", 2),
    P("scale.rotational", "Input scaling", "Yaw-rate gain k_w z", 0.0, 1.0, 0.01, "Share of the car's yaw rate. Both yaw axes have little travel.", 2),
    P("tilt.gain", "Tilt coordination", "Surge tilt gain", 0.0, 0.5, 0.005, "Sustained braking/traction shown by pitching the cabin (gravity). Limited by tilt rate and angle.", 0),
    P("tilt.gain", "Tilt coordination", "Sway tilt gain", 0.0, 0.5, 0.005, "Sustained cornering shown by rolling the cabin.", 1),
    T("tilt.soft_limit", "Tilt coordination", "Soft tilt-angle limit", "Compress the tilt smoothly towards the angle limit instead of clipping."),
    P("divider.f_low_hz", "Frequency split", "Lower crossover (Hz)", 0.05, 1.0, 0.01, "Below this goes to tilt, above it to the platforms. Must be below the upper crossover."),
    P("divider.f_high_hz", "Frequency split", "Upper crossover (Hz)", 0.2, 3.0, 0.01, "Below this goes to the tripod, above it to the hexapod."),
    P("divider.f_heave_hz", "Frequency split", "Heave high-pass (Hz)", 0.05, 2.0, 0.01, "Heave below this is dropped (hexapod only)."),
    P("yaw_divider_hz", "Frequency split", "Yaw crossover (Hz)", 0.05, 3.0, 0.01, "Slow yaw to the tripod, fast yaw to the hexapod."),
    P("washout.tripod_hz", "Washout (return to centre)", "Tripod washout (Hz)", 0.02, 1.0, 0.005, "Higher: less travel, but the cue fades sooner and can reverse."),
    P("washout.hexapod_hz", "Washout (return to centre)", "Hexapod washout (Hz)", 0.02, 1.5, 0.005, "Higher: less travel. Too close to the upper crossover and the hexapod moves against the car at low frequency."),
    P("washout.rotational_hz", "Washout (return to centre)", "Yaw / rotation washout (Hz)", 0.02, 1.5, 0.005, "Return-to-centre for rotation rates. On this lap it matters for yaw only."),
    T("washout.centring", "Washout (return to centre)", "Centring (ours)", "Washout acts on the real platform position, so it returns to centre after hitting a limit."),
    P("washout.zeta", "Washout (return to centre)", "Damping ratio", 0.3, 2.0, 0.01, "Used only with centring. 0.707 equals the plain washout; higher returns more slowly, without overshoot."),
    T("soft_scaling.enabled", "Stroke protection", "Soft scaling (ours)", "Compress large horizontal demand before the frequency split."),
    P("soft_scaling.knee_mps2", "Stroke protection", "Soft-scaling ceiling (m/s2)", 0.1, 6.0, 0.05, "Only with soft scaling. Demand never exceeds this; small demand passes unchanged."),
    P("limit_brake_fraction", "Stroke protection", "End-stop braking strength", 0.1, 0.9, 0.01, "Share of the acceleration limit used to stop before an end stop. Lower: starts earlier and brakes more gently."),
]


class App:
    def __init__(self, circuit: str, local: bool):
        self.circuit, self.local = circuit, local
        self.mi = MotionInput.load(ROOT / "data" / "motion" / f"openf1_{circuit}.npz")
        self.platform_name = "platform.local.yaml" if local else "platform.generic.yaml"
        self.lim = load_platform(path=ROOT / "config" / self.platform_name)
        self.limits = limit_array(self.lim)
        self.pcfg = load_perception_config()
        # factory = washout.yaml with both stroke protections on (ladder step 3); base = the saved values if there are any
        self.factory = yaml.safe_load((ROOT / "config" / "f1" / "washout.yaml").read_text())
        self.factory["washout"]["centring"] = True
        self.factory["soft_scaling"]["enabled"] = True
        saved = self.save_path()
        self.base = yaml.safe_load(saved.read_text()) if saved.exists() else self.factory
        self.loaded_from = saved.name if saved.exists() else "washout.yaml"
        self.segments = segment_lap(self.mi)
        th = self.pcfg["thresholds"]
        self.thr = np.array([th["translational_mps2"]] * 3 + [np.radians(th["rotational_dps"])] * 3)
        self.rest_cache = {}

    def target(self, values: dict) -> float:
        """Share of the car's forces the simulator is asked to reproduce (the PMI reference scale)."""
        t = float(values.get("target_scale", self.base.get("target_scale", self.pcfg["reference_scale"]["translational"][0])))
        if not 0.0 < t <= 1.0:
            raise ValueError("target scale must be in (0, 1]")
        return t

    def rest(self, target: float) -> dict:
        if target not in self.rest_cache:
            self.rest_cache[target] = incongruence(self.mi, None, self.pcfg, [target] * 3)
        return self.rest_cache[target]

    def config_dict(self, values: dict) -> dict:
        d = copy.deepcopy(self.base)
        for p in PARAMS:
            if p["key"] not in values:
                continue
            node = d
            for k in p["path"][:-1]:
                node = node.setdefault(k, {})
            v = bool(values[p["key"]]) if p.get("toggle") else float(values[p["key"]])
            if p["index"] is None:
                node[p["path"][-1]] = v
            else:
                node[p["path"][-1]][p["index"]] = v
        return d

    def defaults(self, source: dict | None = None) -> dict:
        out = {"target_scale": self.target({})}
        if source is not None:
            out["target_scale"] = self.pcfg["reference_scale"]["translational"][0]
        for p in PARAMS:
            node = self.base if source is None else source
            for k in p["path"]:
                node = node[k]
            out[p["key"]] = node if p["index"] is None else node[p["index"]]
        return out

    def score(self, d: dict, target: float | None = None):
        out = run_washout(self.mi, washout_config_from_dict(d), self.lim)
        return out, incongruence(self.mi, out, self.pcfg, None if target is None else [target] * 3)

    def stops(self, out) -> list[float]:
        """Percent of the lap within 5 % of the end stop, for tripod x, y and hexapod x, y, z."""
        pos = np.column_stack([out["tripod"], out["hexapod"]])
        return [float(100 * (np.abs(pos[:, i]) > 0.95 * self.limits[i, 0]).mean()) for i in (0, 1, 3, 4, 5)]

    def meta(self) -> dict:
        return dict(circuit=self.circuit, platform=self.platform_name, params=PARAMS, defaults=self.defaults(),
                    factory=self.defaults(self.factory), loaded_from=self.loaded_from,
                    segments=[dict(t0=s.t0, t1=s.t1, label=s.label) for s in self.segments],
                    save_name=self.save_path().name,
                    # stroke of the nine platform axes (AXES order), metres or degrees, for the limit lines
                    strokes=[float(np.degrees(v)) if i in (2, 6, 7, 8) else float(v) for i, v in enumerate(self.limits[:, 0])])

    def run(self, values: dict) -> dict:
        d, target = self.config_dict(values), self.target(values)
        rest = self.rest(target)
        out, r = self.score(d, target)
        still = copy.deepcopy(d)
        still["soft_scaling"] = {"enabled": True, "knee_mps2": 1e-6}     # horizontal translation switched off
        _, no_trans = self.score(still, target)
        pos = np.column_stack([out["tripod"], out["hexapod"]]) / self.limits[:, 0] * 100
        cut = lambda x: np.round(x[::STEP], 3).tolist()
        seg_mean = [float(r["pmi"][(r["t"] >= s.t0) & (r["t"] < s.t1)].mean()) for s in self.segments]
        seg_rest = [float(rest["pmi"][(r["t"] >= s.t0) & (r["t"] < s.t1)].mean()) for s in self.segments]
        table = []
        for i, name in enumerate(("surge", "sway", "heave", "roll", "pitch", "yaw")):
            v, s = r["perceived_vehicle"][:, i], r["perceived_sim"][:, i]
            corr = float(np.corrcoef(v, s)[0, 1]) if v.std() > 1e-9 and s.std() > 1e-9 else None
            table.append(dict(axis=name, err=float(np.abs(r["e"][:, i]).mean()),
                              rest=float(np.abs(rest["e"][:, i]).mean()), corr=corr))
        tilt = dict(rate=[float(100 * x) for x in out["tilt_rate_limited"].mean(axis=0)],
                    angle=[float(100 * x) for x in out["saturated"][:, 6:8].mean(axis=0)])
        axes = {}
        # axis name: (perceived column, platform position columns)
        for name, (col, cols) in {"surge": (0, (0, 3)), "sway": (1, (1, 4)), "heave": (2, (None, 5)),
                                  "roll": (3, (None, 6)), "pitch": (4, (None, 7)), "yaw": (5, (2, 8))}.items():
            axes[name] = dict(vehicle=cut(r["perceived_vehicle"][:, col] / self.thr[col] - (9.80665 / self.thr[col] if col == 2 else 0) * self.pcfg["vestibular"]["oto_kappa"]),
                              sim=cut(r["perceived_sim"][:, col] / self.thr[col] - (9.80665 / self.thr[col] if col == 2 else 0) * self.pcfg["vestibular"]["oto_kappa"]),
                              tripod=None if cols[0] is None else cut(pos[:, cols[0]]), hexapod=cut(pos[:, cols[1]]))
        return dict(t=cut(r["t"]), pmi=cut(r["pmi_smooth"]), rest=cut(rest["pmi_smooth"]),
                    mean=r["mean"], rms=r["rms"], rest_mean=rest["mean"], no_trans_mean=no_trans["mean"],
                    segments=seg_mean, segments_rest=seg_rest, stops=self.stops(out), axes=axes, table=table, tilt=tilt)

    def sweep(self, values: dict, key: str) -> dict:
        p = next(p for p in PARAMS if p["key"] == key and not p.get("toggle"))
        xs = np.linspace(p["min"], p["max"], 25)
        rows = []
        for x in xs:
            try:
                out, r = self.score(self.config_dict({**values, key: float(x)}), self.target(values))
                rows.append(dict(x=float(x), pmi=r["mean"], stop=max(self.stops(out))))
            except ValueError:      # combination not allowed (e.g. lower crossover above upper)
                rows.append(dict(x=float(x), pmi=None, stop=None))
        return dict(key=key, rows=rows)

    def save_path(self) -> Path:
        return ROOT / "config" / "f1" / ("washout.local.yaml" if self.local else "washout.tuned.yaml")

    def save(self, values: dict) -> dict:
        d, target = self.config_dict(values), self.target(values)
        d["target_scale"] = target
        _, r = self.score(d, target)
        head = (f"# Hand-tuned classical washout, saved {date.today()} by scripts/tune_ui.py\n"
                f"# circuit {self.circuit}, {self.platform_name}, tilt rate {d['tilt_rate_max_dps']} deg/s: lap-mean PMI {r['mean']:.2f} (platform at rest {self.rest(target)['mean']:.2f}), target scale {target}\n")
        self.save_path().write_text(head + yaml.safe_dump(d, sort_keys=False))
        self.base, self.loaded_from = d, self.save_path().name
        return dict(saved=str(self.save_path().relative_to(ROOT)))


def handler(app: App, port: int):
    hosts = {f"127.0.0.1:{port}", f"localhost:{port}"}

    class H(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def _send(self, code, body, kind="application/json"):
            self.send_response(code)
            self.send_header("Content-Type", kind + "; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def _json(self, obj, code=200):
            self._send(code, json.dumps(obj, allow_nan=False).encode())

        def do_GET(self):
            if self.headers.get("Host") not in hosts:
                return self._json({"error": "bad host"}, 403)
            if self.path == "/":
                return self._send(200, PAGE.read_bytes(), "text/html")
            if self.path == "/meta":
                return self._json(app.meta())
            self._json({"error": "not found"}, 404)

        def do_POST(self):
            # host and content-type checks stop other web pages from driving this local server
            if self.headers.get("Host") not in hosts or self.headers.get("Content-Type") != "application/json":
                return self._json({"error": "rejected"}, 403)
            try:
                req = json.loads(self.rfile.read(int(self.headers["Content-Length"])))
                if self.path == "/run":
                    return self._json(app.run(req["values"]))
                if self.path == "/sweep":
                    return self._json(app.sweep(req["values"], req["key"]))
                if self.path == "/save":
                    return self._json(app.save(req["values"]))
                self._json({"error": "not found"}, 404)
            except (ValueError, KeyError, StopIteration) as e:
                self._json({"error": str(e)}, 400)

    return H


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("circuit", nargs="?", default="interlagos")
    ap.add_argument("--port", type=int, default=8050)
    ap.add_argument("--local", action="store_true", help="use the private platform.local.yaml")
    a = ap.parse_args()
    app = App(a.circuit, a.local)
    print(f"Washout tuning UI: http://127.0.0.1:{a.port}  ({a.circuit}, {app.platform_name}). Ctrl+C to stop.")
    ThreadingHTTPServer(("127.0.0.1", a.port), handler(app, a.port)).serve_forever()


if __name__ == "__main__":
    main()
