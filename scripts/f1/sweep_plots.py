import numpy as np, matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from synthetic_gate import *

lams = [0.003, 0.01, 0.03, 0.1, 0.5]
sigmas = [0.3, 1.0, 2.0, 4.0]
res = {}
for lam in lams:
    for sg in sigmas:
        runs = [evaluate("flat", lam, sg, seed)[1] for seed in range(5)]
        res[(lam, sg)] = {k: np.mean([r[k][0] for r in runs]) for k in ("a_long", "a_lat", "yaw")}
        res[(lam, sg)].update({k + "_pk": np.mean([r[k][2] for r in runs]) for k in ("a_long", "a_lat")})
print("mean over 5 seeds, RMSE % of peak  [peak-recovery ratio]")
print("lam    sigma | a_long          | a_lat           | yaw")
for lam in lams:
    for sg in sigmas:
        r = res[(lam, sg)]
        print(f"{lam:<6} {sg:<4} | {r['a_long']:5.1f} [x{r['a_long_pk']:.2f}] | {r['a_lat']:5.1f} [x{r['a_lat_pk']:.2f}] | {r['yaw']:5.1f}")

# --- Figure 1: heatmaps
fig, ax = plt.subplots(1, 3, figsize=(13, 3.8))
for a, k, title in zip(ax, ("a_long", "a_lat", "yaw"), ("Longitudinal accel", "Lateral accel", "Yaw rate")):
    M = np.array([[res[(l, s)][k] for s in sigmas] for l in lams])
    im = a.imshow(M, cmap="viridis_r", aspect="auto")
    a.set_xticks(range(len(sigmas)), sigmas); a.set_yticks(range(len(lams)), lams)
    a.set_xlabel("position noise σ (m)"); a.set_ylabel("speed smoothing λ"); a.set_title(title + ": RMSE % of peak")
    for i in range(len(lams)):
        for j in range(len(sigmas)): a.text(j, i, f"{M[i,j]:.0f}", ha="center", va="center", color="w", fontsize=8)
    fig.colorbar(im, ax=a)
fig.tight_layout(); fig.savefig(root / "docs/f1/figures/sweep_heatmap.png", dpi=130); plt.close(fig)

# --- Figure 2: truth vs reconstruction over the lap (lam=0.03, sigma=1)
lam = 0.03
tr, _ = evaluate("flat", lam, 1.0, 0)
meas = degrade(tr, truth_cl, real, pos_sigma_m=1.0, seed=0)
r = reconstruct(meas, recon_cl, lam=lam)
ti = lambda a: np.interp(r.t, tr.t, a)
fig, ax = plt.subplots(4, 1, figsize=(13, 10), sharex=True)
for a, (rec, tru, lab) in zip(ax, ((r.v * 3.6, ti(tr.v) * 3.6, "speed (km/h)"), (r.a_long / G, ti(tr.a_long) / G, "longitudinal (g)"),
                                    (r.a_lat / G, ti(tr.a_lat) / G, "lateral (g)"), (np.degrees(r.yaw_rate), np.degrees(ti(tr.yaw_rate)), "yaw rate (deg/s)"))):
    a.plot(r.t, tru, "k", lw=1.6, label="truth"); a.plot(r.t, rec, "tab:red", lw=1.1, label="reconstructed"); a.set_ylabel(lab); a.grid(alpha=.3)
for tt in meas["tc"]: ax[0].axvline(tt, color="b", alpha=.06)
gaps = np.where(np.diff(meas["tc"]) > 0.5)[0]
for g in gaps:
    for a in ax: a.axvspan(meas["tc"][g], meas["tc"][g + 1], color="orange", alpha=.25)
ax[0].legend(loc="lower right"); ax[-1].set_xlabel("time in lap (s)  (orange = data gap >0.5 s)")
ax[0].set_title(f"Synthetic lap: truth vs reconstruction (λ={lam}, σ=1 m, flat)")
fig.tight_layout(); fig.savefig(root / "docs/f1/figures/truth_vs_recon.png", dpi=130); plt.close(fig)

# --- Figure 3: friction-circle (g-g) diagram
fig, ax = plt.subplots(1, 2, figsize=(11, 5), sharex=True, sharey=True)
ax[0].scatter(ti(tr.a_lat) / G, ti(tr.a_long) / G, s=4, c="k"); ax[0].set_title("truth")
ax[1].scatter(r.a_lat / G, r.a_long / G, s=4, c="tab:red"); ax[1].set_title("reconstructed")
for a in ax: a.set_xlabel("lateral (g)"); a.grid(alpha=.3)
ax[0].set_ylabel("longitudinal (g)"); fig.tight_layout(); fig.savefig(root / "docs/f1/figures/gg_diagram.png", dpi=130); plt.close(fig)

# --- Figure 4: curvature, truth track vs reconstruction track vs s
fig, ax = plt.subplots(2, 1, figsize=(13, 6), sharex=True)
ax[0].plot(truth_cl.s, truth_cl.curvature, "k", label="truth track (VER lap)"); ax[0].plot(recon_cl.s, recon_cl.curvature, "tab:red", lw=.9, label="recon track (NOR lap)")
ax[0].set_ylabel("curvature (1/m)"); ax[0].legend(); ax[0].grid(alpha=.3)
ax[1].plot(truth_cl.s, truth_cl.z, "k"); ax[1].plot(recon_cl.s, recon_cl.z, "tab:red", lw=.9); ax[1].set_ylabel("elevation (m)"); ax[1].set_xlabel("s (m)"); ax[1].grid(alpha=.3)
fig.tight_layout(); fig.savefig(root / "docs/f1/figures/track_compare.png", dpi=130); plt.close(fig)
print("curvature corr between tracks: %.3f ; max|k| truth %.3f recon %.3f" % (np.corrcoef(truth_cl.curvature, np.interp(truth_cl.s, recon_cl.s, recon_cl.curvature))[0,1], abs(truth_cl.curvature).max(), abs(recon_cl.curvature).max()))
