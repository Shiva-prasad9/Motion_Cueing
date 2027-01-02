"""Demand spectrum vs platform capability -> neutral crossover frequencies (generic platform only).
python scripts/f1/crossover_analysis.py"""
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from scipy.signal import welch
from mcue.motion_input import MotionInput, G
from mcue.cueing import load_platform, ROOT

circuits = ["interlagos", "monza", "spa"]
lim = load_platform(path=ROOT / "config" / "platform.generic.yaml")          # generic + derate 0.75 (never the local file)
TILT_RATE = np.radians(3.0)                                                   # placeholder rate limit (unconfirmed)
fc = 0.08 * 2 ** (np.arange(0, 17) / 3)                                       # 1/3-octave centres 0.08 ... ~2.5 Hz
fc = fc[fc <= 2.5]; edge = 2 ** (1 / 6)

def band_peak_amplitude(x, fs):
    """Peak-equivalent amplitude (sqrt(2)*rms) of x in each 1/3-octave band."""
    f, P = welch(x - x.mean(), fs=fs, nperseg=int(len(x) / 2), window="hann")
    out = []
    for c in fc:
        m = (f >= c / edge) & (f < c * edge)
        out.append(np.sqrt(2 * np.trapezoid(P[m], f[m])) if m.sum() >= 2 else np.nan)
    return np.array(out)

def cap(A, V, S, f):                       # max sinusoidal acceleration amplitude at f: stroke, velocity and acceleration limits
    w = 2 * np.pi * f
    return np.minimum.reduce([np.full_like(f, A), V * w, S * w ** 2])

tri, hx = lim.tripod, lim.hexapod
capab = {"surge": {"tripod": cap(tri[0].acc, tri[0].vel, tri[0].stroke, fc), "hexapod": cap(hx[0].acc, hx[0].vel, hx[0].stroke, fc),
                   "tilt": G * np.minimum(np.sin(hx[4].stroke), TILT_RATE / (2 * np.pi * fc))},
         "sway": {"tripod": cap(tri[1].acc, tri[1].vel, tri[1].stroke, fc), "hexapod": cap(hx[1].acc, hx[1].vel, hx[1].stroke, fc),
                  "tilt": G * np.minimum(np.sin(hx[3].stroke), TILT_RATE / (2 * np.pi * fc))},
         "heave": {"hexapod": cap(hx[2].acc, hx[2].vel, hx[2].stroke, fc)}}

dem = {a: {} for a in capab}
for c in circuits:
    mi = MotionInput.load(ROOT / "data" / "motion" / f"openf1_{c}.npz")
    dem["surge"][c] = band_peak_amplitude(mi.f_x, mi.rate_hz); dem["sway"][c] = band_peak_amplitude(mi.f_y, mi.rate_hz)
    dem["heave"][c] = band_peak_amplitude(mi.f_z - G, mi.rate_hz)
med = {a: np.nanmedian(np.array(list(d.values())), axis=0) for a, d in dem.items()}
lo = {a: np.nanmin(np.array(list(d.values())), axis=0) for a, d in dem.items()}
hi = {a: np.nanmax(np.array(list(d.values())), axis=0) for a, d in dem.items()}
COL = dict(tripod="#2ca02c", hexapod="#ff7f0e", tilt="#1f77b4", demand="#222222")

# Fig 1: demand vs capability
fig, ax = plt.subplots(1, 3, figsize=(16, 5.2), sharey=True)
for a, axis in zip(("surge", "sway", "heave"), ax):
    axis.fill_between(fc, lo[a], hi[a], color=COL["demand"], alpha=.15); axis.plot(fc, med[a], c=COL["demand"], lw=2, label="demand (median of 3 circuits; band = range)")
    for k, v in capab[a].items():
        axis.plot(fc, v, c=COL[k], lw=1.8, label={"tilt": "tilt coordination (rate-limited)"}.get(k, k + " capability"))
    axis.set_xscale("log"); axis.set_yscale("log"); axis.set_xlabel("frequency (Hz)"); axis.set_title(a); axis.grid(alpha=.3, which="both")
ax[0].set_ylabel("acceleration amplitude (m/s²), 1/3-octave bands"); ax[0].legend(fontsize=8, loc="lower left")
fig.suptitle("Demanded acceleration vs what each platform can render at each frequency (generic platform, derated 0.75; tilt rate 3°/s placeholder)", fontsize=10)
fig.tight_layout(); fig.savefig(ROOT / "docs/f1/figures/crossover_1_demand_vs_capability.png", dpi=110); plt.close(fig)

# Fig 2: maximum feasible scale factor = capability / demand
fig, ax = plt.subplots(1, 3, figsize=(16, 5.2), sharey=True)
for a, axis in zip(("surge", "sway", "heave"), ax):
    for k, v in capab[a].items():
        axis.plot(fc, v / med[a], c=COL[k], lw=2, label={"tilt": "tilt"}.get(k, k))
    for kt in (0.2, 0.5): axis.axhline(kt, c="#888", ls="--", lw=.8)
    axis.text(fc[0], 0.52, "k = 0.5", fontsize=8, color="#666"); axis.text(fc[0], 0.21, "k = 0.2", fontsize=8, color="#666")
    axis.set_xscale("log"); axis.set_yscale("log"); axis.set_xlabel("frequency (Hz)"); axis.set_title(a); axis.grid(alpha=.3, which="both"); axis.set_ylim(1e-2, 1e2)
ax[0].set_ylabel("largest scale factor k the platform can render"); ax[0].legend(fontsize=9)
fig.suptitle("Where each platform can render the demand at a given scale (above the dashed line = feasible)", fontsize=10)
fig.tight_layout(); fig.savefig(ROOT / "docs/f1/figures/crossover_2_max_scale.png", dpi=110); plt.close(fig)

# numbers
np.set_printoptions(precision=2, suppress=True, linewidth=200)
print("band centres (Hz):", fc)
for a in ("surge", "sway"):
    print(f"\n{a}: demand median amplitude (m/s2):", med[a])
    for k in ("tripod", "hexapod", "tilt"):
        print(f"   max scale k, {k:8}:", capab[a][k] / med[a])
print("\nheave demand:", med["heave"]); print("   max scale k, hexapod :", capab["heave"]["hexapod"] / med["heave"])
print("\nsuggestion logic: for a target scale k, frequency range where each path is feasible (median demand)")
for kt in (0.2, 0.3, 0.5):
    row = [f"k={kt}"]
    for a in ("surge", "sway"):
        for k in ("tilt", "tripod", "hexapod"):
            ok = capab[a][k] / med[a] >= kt; row.append(f"{a[:2]}-{k[:3]}: " + (f"{fc[ok].min():.2f}-{fc[ok].max():.2f}Hz" if ok.any() else "none"))
    print("  " + " | ".join(row))
