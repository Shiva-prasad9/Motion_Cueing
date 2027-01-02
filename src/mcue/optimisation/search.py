"""Global search (differential evolution) for the washout parameters listed in config/road/cost.yaml.

Offline: the whole manoeuvre is known and the parameters stay fixed while it runs. A set optimised for one manoeuvre
is therefore an upper reference for that manoeuvre, not something a driver-in-the-loop system could select in advance.
"""
from __future__ import annotations

import copy
import math

import numpy as np
from scipy.optimize import differential_evolution

from .cost import ManoeuvreCost

INFEASIBLE = 1e6


def _node(settings: dict, key: str):
    """(container, index) of a dotted parameter key such as 'tilt.gain.1'."""
    *path, last = key.split(".")
    if last.isdigit():
        *path, name = path
        node = settings
        for k in path:
            node = node[k]
        return node[name], int(last)
    node = settings
    for k in path:
        node = node[k]
    return node, last


def read(settings: dict, key: str) -> float:
    node, i = _node(settings, key)
    return float(node[i])


def apply(base: dict, keys: list[str], x) -> dict:
    d = copy.deepcopy(base)
    for key, value in zip(keys, x):
        node, i = _node(d, key)
        node[i] = float(value)
    return d


class Objective:
    """Mean cost over the given manoeuvres; a class so that worker processes can receive it."""

    def __init__(self, costs: list[ManoeuvreCost], base: dict, space: dict):
        self.costs, self.base, self.keys = costs, base, list(space)
        self.log = [len(space[k]) > 2 and space[k][2] == "log" for k in self.keys]
        self.bounds = [tuple(math.log(v) if lg else v for v in space[k][:2]) for k, lg in zip(self.keys, self.log)]

    def settings(self, x) -> dict:
        return apply(self.base, self.keys, [math.exp(v) if lg else v for v, lg in zip(x, self.log)])

    def encode(self, settings: dict) -> np.ndarray:
        """A known parameter set as a search point (clipped to the bounds)."""
        x = [read(settings, k) for k in self.keys]
        x = [math.log(max(v, 1e-9)) if lg else v for v, lg in zip(x, self.log)]
        return np.array([min(max(v, lo), hi) for v, (lo, hi) in zip(x, self.bounds)])

    def __call__(self, x) -> float:
        try:
            d = self.settings(x)
            return float(np.mean([c(d) for c in self.costs]))
        except ValueError:          # combination the washout rejects, e.g. lower crossover above upper
            return INFEASIBLE


def optimise(objective: Objective, search: dict, seeds: list[dict], workers: int = -1, info: dict | None = None) -> dict:
    """Best profile dict found. `seeds` are known parameter sets put into the first generation, so the result is
    never worse than the best of them."""
    rng = np.random.default_rng(search["seed"])
    n = search["population_per_parameter"] * len(objective.keys)
    lo, hi = np.array(objective.bounds).T
    population = lo + rng.random((n, len(lo))) * (hi - lo)
    for i, s in enumerate(seeds):
        population[i] = objective.encode(s)
    result = differential_evolution(objective, objective.bounds, init=population, maxiter=search["generations"],
                                    seed=search["seed"], workers=workers, updating="deferred", polish=False, tol=1e-6)
    if info is not None:
        info.update(cost=float(result.fun), generations=int(result.nit), converged=bool(result.success))
    return objective.settings(result.x)
