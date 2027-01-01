import numpy as np, pytest
from mcue.motion_input import MotionInput, from_kinematics, G

def _mi():
    t = np.arange(0, 10, 0.05); v = 50 + 0 * t
    return from_kinematics(t, v, 0 * t, 0.01 + 0 * t, 0 * t, 0 * t, meta={"source": "unit", "version": "0"})

def test_roundtrip(tmp_path):
    m = _mi(); m.save(tmp_path / "a.npz"); b = MotionInput.load(tmp_path / "a.npz")
    assert np.allclose(b.f_y, m.f_y) and b.meta["schema_version"] == "1.0" and abs(b.rate_hz - 100) < 1e-6

def test_flat_steady_corner():
    m = _mi()
    assert np.allclose(m.f_y, 50 * 50 * 0.01) and np.allclose(m.f_z, G) and np.allclose(m.r, 0.5)

def test_rejects_nonuniform_and_nan():
    m = _mi(); m.t = m.t.copy(); m.t[5] += 0.004
    with pytest.raises(ValueError): m.validate()
    m = _mi(); m.f_x[3] = np.nan
    with pytest.raises(ValueError): m.validate()


def test_sign_convention_right_handed():
    t = np.arange(0, 10, 0.05); v = 50 + 0 * t
    # crest-to-climb: slope increasing with s -> road pitching nose-up -> negative q about +y
    up = from_kinematics(t, v, 0 * t, 0 * t, 0 * t, 1e-3 + 0 * t, meta={"source": "u", "version": "0"})
    assert np.all(up.q < 0)
    # entering an inside bank in a left turn: left side goes down -> negative roll rate
    bank = np.clip(np.radians(3) * (t / 5), 0, np.radians(3))
    left = from_kinematics(t, v, 0 * t, 0.01 + 0 * t, 0 * t, 0 * t, bank=bank, meta={"source": "u", "version": "0"})
    assert left.p[20] < 0
