"""Vestibular model: C++ implementation against scipy's continuous-time solution; PMI sanity checks."""
import numpy as np
import pytest
from scipy import signal

from mcue import _core
from mcue.cueing import load_platform, load_washout_config, run_washout
from mcue.motion_input import G, MotionInput
from mcue.evaluation.perception import incongruence, load_perception_config, vestibular_params


def _oracle_tfs(p):
    tl, ta = p.semi_tau_long, p.semi_tau_adapt
    semi = signal.TransferFunction([tl * ta, 0, 0], np.polymul([tl, 1], [ta, 1]))
    num = p.oto_kappa * np.array([p.oto_tau_a, 1.0])
    oto = signal.TransferFunction(num, np.polymul([p.oto_tau_l, 1], [p.oto_tau_s, 1]))
    return oto, semi


def _ss_steady(tf, u0):
    ss = signal.StateSpace(*signal.tf2ss(tf.num, tf.den))
    return ss, (-np.linalg.inv(ss.A) @ ss.B * u0).ravel()


def test_cpp_vestibular_is_the_exact_zero_order_hold_solution():
    """Same sampled-data assumption as scipy (interp=False): must agree to numerical precision on any input."""
    p = vestibular_params(); oto, semi = _oracle_tfs(p); fs = 100.0
    t = np.arange(0, 120, 1 / fs); rng = np.random.default_rng(3)
    u = rng.standard_normal(len(t)); z = np.zeros_like(u)
    out = _core.vestibular_run(p, fs, np.column_stack([u, z, z]), np.column_stack([u, z, z]))
    for tf, col in ((oto, 0), (semi, 3)):
        ss, x0 = _ss_steady(tf, u[0])
        _, y, _ = signal.lsim(ss, u, t, X0=x0, interp=False)
        assert np.abs(out[:, col] - y).max() < 1e-6 * max(1.0, np.abs(y).max())


def test_cpp_vestibular_matches_continuous_solution_for_band_limited_input():
    """Input below 2 Hz (all the reconstructed data contains): sampling error of the model stays within 3 %."""
    p = vestibular_params(); oto, semi = _oracle_tfs(p); fs = 100.0
    t = np.arange(0, 120, 1 / fs)
    u = sum(a * np.sin(2 * np.pi * f * t + ph) for a, f, ph in ((1.0, 0.07, 0.3), (0.8, 0.31, 1.1), (0.5, 0.9, 2.0), (0.3, 1.7, 0.7)))
    z = np.zeros_like(u)
    out = _core.vestibular_run(p, fs, np.column_stack([u, z, z]), np.column_stack([u, z, z]))
    for tf, col in ((oto, 0), (semi, 3)):
        ss, x0 = _ss_steady(tf, u[0])
        _, y, _ = signal.lsim(ss, u, t, X0=x0)          # continuous-time solution (linear input interpolation)
        assert np.abs(out[:, col] - y).max() < 0.03 * np.abs(y).max()


def test_vestibular_response_binding_matches_formula():
    p = vestibular_params()
    h_oto, h_semi = _core.vestibular_response(p, 2 * np.pi * 0.5)
    s = 1j * 2 * np.pi * 0.5
    assert abs(h_oto - 0.4 * (1 + 10 * s) / ((1 + 5 * s) * (1 + 0.016 * s))) < 1e-12
    assert abs(h_semi - 5.73 * 80 * s * s / ((1 + 5.73 * s) * (1 + 80 * s))) < 1e-12


def _mi(fy=0.0, T=30.0, fs=100.0):
    t = np.arange(0, T, 1 / fs)
    z = np.zeros_like(t)
    return MotionInput(t=t, f_x=z, f_y=np.full_like(t, fy), f_z=np.full_like(t, G), p=z, q=z, r=z, v=np.full_like(t, 50.0),
                       meta={"source": "unit", "version": "0"})


def test_pmi_is_zero_when_the_platform_is_not_asked_to_move():
    r = incongruence(_mi(0.0), None)
    assert r["pmi"].max() < 1e-6


def test_pmi_of_platform_at_rest_equals_perceived_vehicle_cue():
    # platform at rest, vehicle sways at 2 m/s^2 for a long time: the otolith keeps 0.4 of it -> error ~ 0.8 m/s^2 / 0.17
    r = incongruence(_mi(2.0), None, scale_f=[1, 1, 1], scale_w=[1, 1, 1])     # unscaled reference
    assert r["pmi"][-1] == pytest.approx(0.4 * 2.0 / 0.17, rel=0.02)


def test_washout_reduces_pmi_relative_to_platform_at_rest_for_a_sustained_cue():
    mi = _mi(1.5, T=40.0)
    cfg = load_washout_config(); lim = load_platform(path=None)
    out = run_washout(mi, cfg, lim)
    assert incongruence(mi, out)["mean"] < incongruence(mi, None)["mean"]


def test_reference_scale_is_fixed_and_not_taken_from_the_washout():
    # default reference_scale is 0.3: a platform at rest sees 0.3 x the vehicle cue, whatever the washout gains are
    r = incongruence(_mi(2.0), None)
    assert r["pmi"][-1] == pytest.approx(0.3 * 0.4 * 2.0 / 0.17, rel=0.02)
