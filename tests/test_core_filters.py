"""Independent oracle: the C++ Butterworth filters must match scipy (a check, not a second implementation)."""
import numpy as np
import pytest
from scipy import signal

core = pytest.importorskip("mcue._core")


@pytest.mark.parametrize("order", [1, 2, 3, 4])
@pytest.mark.parametrize("kind,btype", [("LowPass", "lowpass"), ("HighPass", "highpass")])
@pytest.mark.parametrize("fc", [0.05, 0.5, 3.0])
def test_matches_scipy(order, kind, btype, fc):
    fs = 100.0
    rng = np.random.default_rng(1)
    x = np.cumsum(rng.normal(size=3000)) * 0.1 + np.sin(2 * np.pi * 0.3 * np.arange(3000) / fs)
    f = core.Butterworth(getattr(core.FilterType, kind), order, fc, fs)
    y = f.process(x)
    sos = signal.butter(order, fc, btype=btype, fs=fs, output="sos")
    ref = signal.sosfilt(sos, x)
    assert np.max(np.abs(y - ref)) < 1e-9 * max(1.0, np.max(np.abs(ref)))
    freqs = np.array([0.01, 0.1, 1.0, 10.0])
    _, h = signal.sosfreqz(sos, worN=freqs, fs=fs)
    assert np.allclose(f.response(freqs), h, atol=1e-9)


def test_platform_derate():
    p = core.PlatformLimits()
    p.tripod = [core.AxisLimit(1, 2, 3)] * 3
    assert abs(p.derated(0.5).tripod[0].acc - 1.5) < 1e-12
