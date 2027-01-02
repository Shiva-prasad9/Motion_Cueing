"""Cost of one manoeuvre run with one parameter set (ours; the error term follows the thesis' eq. 5.37/5.39).

    J = E / E_rest  +  w_travel * mean(position/stroke)^2  +  w_velocity * mean(velocity/limit)^2  +  w_stop * t_stop
        + w_jerk * mean over time of sum over axes of max(0, |ds/dt| / L - 1)^2

s is the simulator signal and L the jerk limit of that axis (evaluation/metrics.py), so only changes far faster than
anything the car does are penalised.

E is the time mean of the weighted squared perceived error over the six axes (threshold units), E_rest the same for a
platform that does not move. So the first term is 1 for no motion, below 1 when the motion helps, and every manoeuvre
counts on the same scale. Weights are set per manoeuvre in config/road/cost.yaml.
"""
from __future__ import annotations

import numpy as np
import yaml

from .. import _core
from ..cueing import limit_array, run_washout, washout_config_from_dict
from ..evaluation.metrics import AXES, jerk_limits, signals
from ..evaluation.perception import incongruence
from ..motion_input import MotionInput
from ..paths import CONFIG


def load_cost_config() -> dict:
    return yaml.safe_load((CONFIG / "road" / "cost.yaml").read_text())


def weights_for(cfg: dict, manoeuvre: str) -> dict:
    base, own = cfg["default"], cfg.get("manoeuvres", {}).get(manoeuvre, {})
    return {**base, **own, "axes": {**base["axes"], **own.get("axes", {})}}


class ManoeuvreCost:
    """Holds what does not change between evaluations (record, weights, platform-at-rest error)."""

    def __init__(self, mi: MotionInput, weights: dict, limits, target_scale: float):
        self.mi, self.limits, self.scale = mi, limits, [target_scale] * 3
        self.weights = weights
        self.axis_w = np.array([weights["axes"][a] for a in AXES])
        self.table = limit_array(limits)
        self.rest_error = self._error(None)
        still = {"tripod": np.zeros((len(mi.t), 3)), "hexapod": np.zeros((len(mi.t), 6))}
        self.jerk_limit = jerk_limits(signals(mi, still, target_scale)[0], mi.rate_hz)

    # the C++ limits object cannot be pickled for the worker processes: send its numbers and rebuild it
    def __getstate__(self):
        return {k: v for k, v in self.__dict__.items() if k != "limits"}

    def __setstate__(self, state):
        self.__dict__.update(state)
        axes = [_core.AxisLimit(*row) for row in self.table]
        self.limits = _core.PlatformLimits()
        self.limits.tripod, self.limits.hexapod = axes[:3], axes[3:]

    def _error(self, out) -> float:
        e = incongruence(self.mi, out, None, self.scale)["e"]
        return float((self.axis_w * e ** 2).sum(axis=1).mean())

    def terms(self, settings: dict) -> dict:
        """The cost and its five parts for a profile dict."""
        out = run_washout(self.mi, washout_config_from_dict(settings), self.limits)
        pos = np.column_stack([out["tripod"], out["hexapod"]])
        share = pos / self.table[:, 0]
        vel = np.diff(pos, axis=0) * self.mi.rate_hz / self.table[:, 1]
        w = self.weights
        change = np.abs(np.gradient(signals(self.mi, out, self.scale[0])[1], axis=0)) * self.mi.rate_hz
        excess = np.maximum(change / self.jerk_limit - 1.0, 0.0)
        parts = dict(error=self._error(out) / self.rest_error,
                     travel=w["travel"] * float((share ** 2).mean(axis=0).sum()),
                     velocity=w["velocity"] * float((vel ** 2).mean(axis=0).sum()),
                     end_stop=w["end_stop"] * float((np.abs(share) > 0.95).mean(axis=0).max()),
                     jerk=w["jerk"] * float((excess ** 2).sum(axis=1).mean()))
        return dict(parts, total=sum(parts.values()))

    def __call__(self, settings: dict) -> float:
        return self.terms(settings)["total"]
