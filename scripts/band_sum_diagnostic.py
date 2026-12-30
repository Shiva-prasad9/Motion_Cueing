"""How well do independent high/band/low-pass filters add back to the input? (complex sum of the three responses)
python scripts/band_sum_diagnostic.py"""
import numpy as np
from mcue import _core as c

fs = 100.0
f = np.logspace(-2, 1.3, 400)
LP, HP = c.FilterType.LowPass, c.FilterType.HighPass
resp = lambda t, n, fc: c.Butterworth(t, n, fc, fs).response(f)
print("crossovers (low/high) Hz, divider order -> worst |sum| deviation from 1, where")
for f1, f2 in ((0.1, 2.0), (0.2, 1.0), (0.05, 0.5)):
    for n in (1, 2, 3, 4):
        s = resp(LP, n, f1) + resp(HP, n, f1) * resp(LP, n, f2) + resp(HP, n, f2)
        m = np.abs(s); i = np.abs(m - 1).argmax()
        print(f"  {f1}/{f2} order {n}: min |sum| {m.min():.2f} (worst {20*np.log10(m[i]):+.1f} dB at {f[i]:.2f} Hz), max {m.max():.2f}")
