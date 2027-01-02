import numpy as np
import pytest

from mcue.evaluation.metrics import compare
from mcue.sources.road import manoeuvres


@pytest.mark.parametrize("name", list(manoeuvres.MANOEUVRES))
def test_manoeuvre_starts_and_ends_straight(name):
    mi = manoeuvres.build(name)
    assert mi.meta["segments"][0][2] == "rest" and mi.meta["segments"][-1][2] == "settle"
    for x in (mi.f_x, mi.f_y, mi.r):
        assert np.abs(x[:100]).max() < 1e-9 and np.abs(x[-100:]).max() < 1e-6


def test_manoeuvre_geometry():
    heading = lambda mi: np.degrees(mi.r.sum() / mi.rate_hz)
    assert heading(manoeuvres.build("u_turn")) == pytest.approx(180, abs=1)
    for name in ("single_lane_change", "double_lane_change", "slalom", "chicane"):
        assert heading(manoeuvres.build(name)) == pytest.approx(0, abs=1)
    mi = manoeuvres.build("single_lane_change")                  # lateral shift = the requested offset
    psi = np.cumsum(mi.r) / mi.rate_hz
    assert np.sum(mi.v * np.sin(psi)) / mi.rate_hz == pytest.approx(3.5, rel=0.03)
    assert manoeuvres.build("braking").v[-1] == pytest.approx(0, abs=0.05)


def test_measures_find_gain_and_delay():
    t = np.arange(0, 20, 0.01)
    x = np.exp(-((t - 8) ** 2))
    late = 0.5 * np.exp(-((t - 8.3) ** 2))
    c = compare(x, late, 100.0)
    assert c["peak_ratio"] == pytest.approx(0.5, rel=1e-3) and c["shift_s"] == pytest.approx(0.3, abs=0.011)
    assert compare(0 * t, late, 100.0)["corr"] is None
