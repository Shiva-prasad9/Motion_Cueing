import numpy as np
import pytest

pytest.importorskip("mcue._core")
from mcue import _core
from mcue.cueing import load_platform, load_washout_config, run_washout, limit_array
from mcue.paths import CONFIG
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


_HARD = {"k_f": [1, 1, 1], "k_tilt": [1, 1], "tilt_soft_limit": False}


def _push_then_rest(push_s=20.0, rest_s=60.0):
    mi = _mi(n=int((push_s + rest_s) * 100))
    on = mi.t < push_s
    mi.f_x, mi.f_y = 40.0 * on, 40.0 * on
    mi.f_z = G + 10.0 * on
    mi.r = 1.5 * on
    return mi


def _translation_and_yaw(out):
    return np.column_stack([out["tripod"], out["hexapod"][:, [0, 1, 2, 5]]])


def test_platform_recentres_after_saturating_push_with_centring():
    out = run_washout(_push_then_rest(), load_washout_config(centring=True, **_HARD), load_platform(derate=1.0))
    assert out["saturated"][:, [0, 1, 3, 4, 5]].any(axis=0).all()      # the push really hit the limits
    assert np.abs(_translation_and_yaw(out)[-1]).max() < 3e-3


def test_without_centring_platform_stays_off_centre():
    # documents the limitation of the plain washout, which stays available as ladder step 1
    out = run_washout(_push_then_rest(), load_washout_config(centring=False, **_HARD), load_platform(derate=1.0))
    assert np.abs(out["tripod"][-1, :2]).max() > 0.1


def test_centring_is_the_same_filter_when_nothing_clips():
    mi = _mi(n=4000)
    t = mi.t
    burst = np.sin(2 * np.pi * 0.4 * t) * (t < 20)
    mi.f_x, mi.f_y, mi.f_z, mi.r = 0.1 * burst, 0.1 * burst, G + 0.1 * burst, 0.02 * burst
    lim = load_platform(derate=1.0)
    a, b = (run_washout(mi, load_washout_config(centring=c), lim) for c in (False, True))
    assert not a["saturated"].any() and not b["saturated"].any()
    x, y = _translation_and_yaw(a), _translation_and_yaw(b)
    peak = np.abs(x).max(axis=0)
    assert (peak > 1e-4).all()
    assert (np.abs(x - y).max(axis=0) < 0.05 * peak).all()


def test_centring_needs_second_order_washout():
    from mcue import _core
    with pytest.raises(ValueError):
        _core.ClassicalWashout(load_washout_config(centring=True, washout_order=1), load_platform())


def _run_soft(fx, fy, knee=None):
    cfg = load_washout_config(soft_scaling=knee is not None, k_f=[1, 1, 1], **({"soft_knee": knee} if knee else {}))
    return run_washout(_mi(fx=fx, fy=fy, n=1000), cfg, load_platform(derate=1.0))


def test_soft_scaling_leaves_small_demand_almost_unchanged():
    a, b = _run_soft(0.1, 0.1), _run_soft(0.1, 0.1, knee=2.0)
    for k in ("tripod", "hexapod"):
        assert np.abs(a[k] - b[k]).max() < 0.01 * np.abs(a[k]).max()


def test_soft_scaling_caps_large_demand_and_keeps_direction():
    # a huge diagonal demand behaves like a plain demand of length = knee in the same direction (tilt path excluded)
    big, ref = _run_soft(30.0, 40.0, knee=2.0), _run_soft(1.2, 1.6)
    assert np.allclose(big["tripod"], ref["tripod"], atol=1e-9)
    assert np.allclose(big["hexapod"][:, :3], ref["hexapod"][:, :3], atol=1e-9)


def test_soft_scaling_needs_positive_knee():
    from mcue import _core
    with pytest.raises(ValueError):
        _core.ClassicalWashout(load_washout_config(soft_scaling=True, soft_knee=0.0), load_platform())


def test_bad_shapes_rejected():
    w = load_washout_config()
    from mcue import _core
    with pytest.raises(Exception):
        _core.ClassicalWashout(w, load_platform()).run(np.zeros((5, 2)), np.zeros((5, 3)), 0.01)


def _random_drive(settings_overrides, seed=0, n=30000):
    """Random steps far beyond the platform: the hardest case for the limiters."""
    rng = np.random.default_rng(seed)
    f = np.repeat(rng.uniform(-30, 30, (n // 50, 3)), 50, axis=0)
    f[:, 2] += 9.80665
    w = np.repeat(rng.uniform(-2, 2, (n // 50, 3)), 50, axis=0)
    cfg = load_washout_config(**settings_overrides)
    cfg.fs_hz = 100.0
    limits = load_platform(path=CONFIG / "platform.generic.yaml")
    return _core.ClassicalWashout(cfg, limits).run(f, w, 0.01), limit_array(limits)


def test_stroke_speed_and_acceleration_hold_without_impulses():
    out, lim = _random_drive({})
    cols = [0, 1, 3, 4, 5]          # translation axes
    pos = np.column_stack([out["tripod"], out["hexapod"]])[:, cols]
    vel = np.diff(pos, axis=0) * 100
    acc = np.diff(vel, axis=0) * 100
    assert np.all(np.abs(pos).max(axis=0) <= lim[cols, 0] + 1e-9)
    assert np.all(np.abs(vel).max(axis=0) <= lim[cols, 1] + 1e-6)
    assert np.all(np.abs(acc).max(axis=0) <= lim[cols, 2] + 1e-6)     # a position clamp would show up here


def test_end_stop_braking_builds_up_gradually():
    n = 600
    f = np.zeros((n, 3)) + [0.0, 0.0, 9.80665]
    f[100:, 1] = 8.0                # step in sway demand that runs the platforms into their stops
    cfg = load_washout_config()
    cfg.fs_hz, cfg.k_tilt = 100.0, [0.0, 0.0]
    limits = load_platform(path=CONFIG / "platform.generic.yaml")
    out = _core.ClassicalWashout(cfg, limits).run(f, np.zeros((n, 3)), 0.01)
    for y, a_max in ((out["tripod"][:, 1], limits.tripod[1].acc), (out["hexapod"][:, 1], limits.hexapod[1].acc)):
        acc = np.diff(y, 2) * 1e4
        assert np.abs(np.diff(acc[102:])).max() < 0.5 * a_max          # no step in acceleration after the input step


def test_tilt_speed_cannot_change_instantly():
    out, _ = _random_drive({})
    rate = np.diff(out["tilt"], axis=0) * 100
    assert np.abs(rate).max() <= np.radians(3.0) + 1e-9
    assert np.abs(np.diff(rate, axis=0) * 100).max() <= np.radians(6.0) + 1e-6
