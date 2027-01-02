import pickle

import pytest

from mcue.cueing import load_platform, load_profile
from mcue.optimisation.cost import ManoeuvreCost, load_cost_config, weights_for
from mcue.optimisation.search import Objective, apply, optimise, read
from mcue.paths import CONFIG
from mcue.sources.road import manoeuvres


@pytest.fixture(scope="module")
def lane():
    cfg = load_cost_config()
    lim = load_platform(path=CONFIG / "platform.generic.yaml")
    return ManoeuvreCost(manoeuvres.build("single_lane_change"), weights_for(cfg, "single_lane_change"), lim, 0.5), cfg


def test_weights_can_differ_per_manoeuvre():
    cfg = load_cost_config()
    cfg["manoeuvres"] = {"u_turn": {"axes": {"yaw": 0.25}, "end_stop": 7.0}}
    u, other = weights_for(cfg, "u_turn"), weights_for(cfg, "slalom")
    assert u["axes"]["yaw"] == 0.25 and u["axes"]["sway"] == other["axes"]["sway"] and u["end_stop"] == 7.0
    assert other == weights_for(load_cost_config(), "slalom")


def test_platform_without_motion_costs_one(lane):
    cost, _ = lane
    still = apply(load_profile("road"), ["scale.translational.0", "scale.translational.1", "scale.rotational.2",
                                         "tilt.gain.0", "tilt.gain.1"], [0, 0, 0, 0, 0])
    still["scale"]["rotational"] = [0.0, 0.0, 0.0]
    assert cost.terms(still)["total"] == pytest.approx(1.0, abs=1e-3)


def test_search_is_never_worse_than_its_seed_and_respects_bounds(lane):
    cost, cfg = lane
    base = load_profile("road")
    obj = Objective([cost], base, cfg["parameters"])
    best = optimise(obj, {"population_per_parameter": 2, "generations": 3, "seed": 0}, [base], workers=1)
    assert cost(best) <= cost(base) + 1e-9
    for key, (lo, hi, *_) in cfg["parameters"].items():
        assert lo - 1e-9 <= read(best, key) <= hi + 1e-9


def test_cost_survives_being_sent_to_a_worker(lane):
    cost, _ = lane
    base = load_profile("road")
    assert pickle.loads(pickle.dumps(cost))(base) == pytest.approx(cost(base), rel=1e-12)
