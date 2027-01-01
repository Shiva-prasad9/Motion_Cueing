import numpy as np
import pytest

pytest.importorskip("mcue._core")
from mcue.cueing import load_platform, load_washout_config, run_washout, limit_array
from mcue.motion_input import from_kinematics, G


def _mi(fx=0.0, fy=0.0, n=6000):
    t = np.arange(n) * 0.01
    z = 0 * t
    mi = from_kinematics(t, 50 + z, z + fx, z, z, z, meta={"source": "u", "version": "0"})
    mi.f_y = np.full(len(mi.t), fy)
    mi.f_x = np.full(len(mi.t), fx)
    return mi


def test_generic_config_loads_and_derates():
    full, der = load_platform(derate=1.0), load_platform(derate=0.5)
    assert abs(der.hexapod[0].stroke - 0.5 * full.hexapod[0].stroke) < 1e-12
    assert limit_array(full).shape == (9, 3)


def test_sustained_corner_gives_roll_and_returns_to_centre():
    # small input that does not saturate the platforms
    out = run_washout(_mi(fy=0.2), load_washout_config(**{"k_f": [1, 1, 1], "k_tilt": [1, 1], "tilt_soft_limit": False}), load_platform(derate=1.0))
    assert abs(out["hexapod"][-1, 3] - 0.2 / G) < 3e-3
    assert np.abs(out["hexapod"][-1, :2]).max() < 3e-3 and np.abs(out["tripod"][-1, :2]).max() < 3e-3
    assert out["saturated"].shape[1] == 9 and out["tilt_rate_limited"].shape[1] == 2


@pytest.mark.xfail(strict=True, reason="KNOWN LIMITATION: after saturation the washout has no position feedback, so the tripod stays at its end stop. "
                                       "Remove this marker when a centring term is added.")
def test_platform_recentres_after_saturating_push():
    # 40 m/s^2 push (saturates hard); also observed: 10 m/s^2 leaves the tripod 0.32 m off-centre after 60 s
    out = run_washout(_mi(fy=40.0), load_washout_config(**{"k_f": [1, 1, 1], "k_tilt": [1, 1], "tilt_soft_limit": False}), load_platform(derate=1.0))
    assert np.abs(out["tripod"][-1, :2]).max() < 3e-3


def test_bad_shapes_rejected():
    w = load_washout_config()
    from mcue import _core
    with pytest.raises(Exception):
        _core.ClassicalWashout(w, load_platform()).run(np.zeros((5, 2)), np.zeros((5, 3)), 0.01)
