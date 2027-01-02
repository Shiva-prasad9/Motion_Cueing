# Phase 1 design proposal: platform model, classical washout, vestibular metric, KPIs

Status: **decisions confirmed 2025-12-30; no code written yet.** See section 11.

## 1. Scope
Phase 1 answers one question: *given limited platform travel, how well does a classical washout algorithm reproduce the motion demand of real F1 laps, as judged by a human-perception model?* It establishes the benchmark harness that adaptive washout and LQR (next) plug into.

In scope: **9-DoF platform (3-DoF low-frequency tripod carrying a 6-DoF high-frequency hexapod)**; classical washout with a frequency divider (section 4b); vestibular model; KPIs; benchmark on Interlagos, Monza, Spa (train on one, test on the other two). Out of scope: adaptive washout, LQR, MPC, ROS 2, hardware, kerb/vibration cues (not in the data).

Input is only `MotionInput` files (100 Hz, body-frame specific force `f_x f_y f_z`, rates `p q r`). Valid claims: algorithm A vs B on the same demand. Not valid: what a driver feels.

## 2. Modules
```
src/mcue/platform/    limits + (optional) leg kinematics, from config
src/mcue/cueing/      washout algorithms: one interface, classical first
src/mcue/perception/  vestibular model (otolith, semicircular canals)
src/mcue/kpi/         metrics + benchmark runner
```
Common cueing interface (so adaptive washout and LQR slot in): `step(f_in, omega_in, dt) -> platform command (position x,y,z, angles roll,pitch,yaw)`, stateful, and run offline over a MotionInput.

## 3. Platform model (two levels)
- **Level A, phase 1:** per-axis limits only: stroke, velocity and acceleration of each of 6 DoF, derated (default 0.75) for combined motion; `limit_flags` for KPI saturation. Generic values in `config/platform.generic.yaml`; the real platform loads only from the git-ignored local file.
- **Level B, optional later:** Stewart-platform inverse kinematics to check individual leg strokes. Needs geometry parameters not yet in the config. Recommended **defer**: KPIs do not need it and it adds assumptions.

## 4. Classical washout (Reid and Nahon structure)
Per channel:
1. **Scale and limit** inputs (gains `k_f`, `k_w`; a tunable per-axis scale).
2. **Translational channel:** high-pass filter (2nd order) on `f_x f_y f_z`, double integrate to position (the platform returns to neutral).
3. **Tilt coordination:** low-pass filter on `f_x f_y` gives the sustained part; render it as pitch/roll tilt, `theta = f_x_lp/g`, `phi = f_y_lp/g` (small-angle, signs fixed in unit tests), with a **tilt-rate limit** below the perception threshold of rotation (default a few deg/s, parameter).
4. **Rotational channel:** high-pass filter on `p q r` integrated to angles.
5. **Saturation:** hard clip to Level A limits; every clipping event is logged.
Everything in config (cut-off frequencies, damping, gains, tilt rate limit). Tuned on the training circuit by a small grid or Nelder-Mead search minimising the sensation-error KPI, then frozen for the test circuits (avoids overfitting to one lap).

## 4b. 9-DoF architecture (reference design supplied by the project owner)
Frames: V vehicle, I inertial, T tripod, H hexapod (hexapod sits on the tripod).
Signal flow as I read the diagram (**to be confirmed**):
1. **Input scaling** `S_trans` on vehicle translational acceleration `V a_V`, `S_rot` on vehicle rotational velocity.
2. **Frequency divider on translation** into three bands:
   - **High-pass** -> transformed to the hexapod frame (`T R_H`) -> washout -> hexapod translational acceleration `T r_TH''`.
   - **Band-pass** -> transformed to the inertial/tripod frame (`I R_T * T R_H`) -> washout -> tripod acceleration `I r_IT''`.
   - **Low-pass** -> **tilt coordination** -> hexapod roll/pitch tilt `(phi, theta)_TH,tilt` (tilt rate below perception threshold).
3. **Rotation:** `S_rot` -> washout (high-pass) -> integration -> hexapod roll/pitch angles, **added** to the tilt-coordination angles. Yaw rate goes through its own **frequency divider** and integration: low part -> tripod yaw `psi_IT`, high part -> hexapod yaw `psi_TH`.
4. **Washout** blocks are higher-order high-pass filters that bring each platform back to its centre.
5. Tripod has no tilt and no heave (X, Y, yaw only), so heave and tilt are hexapod-only.
Platform model stays Level A (per-axis limits) for both platforms; saturation is reported per platform and per axis.

**Consequences, stated plainly**
- Hexapod-only classical washout is a special case (tripod path off), so it becomes the **baseline** for an ablation: 9-DoF versus hexapod-only. This is a result worth showing.
- Input bandwidth is under ~2 Hz, so the hexapod's high-pass branch has little content on this data. The split between tripod and hexapod will be exercised mainly at low crossover frequencies; I will report this rather than claim high-frequency benefits.
- The tripod's low acceleration limit and the combined stroke (tripod + hexapod) need a combined-saturation KPI.
- Scope grows: about 1-2 extra weeks, so phase 1 ends around week 9-10 instead of 8.

**Confirmed by the project owner (2025-12-30)**
a. Bands are **independent filters** (high-pass, band-pass, low-pass), not complementary. Consequence: high + band + low does not equal the input exactly near the crossovers (gain dip or bump). I will add a diagnostic (band-sum frequency response) and a **config switch to a complementary split**, so the effect is measured, not assumed.
b. Heave (z) is hexapod-only, high-pass path. The tripod has X, Y and yaw.
c. **Washout order 2 by default**, higher orders (3, 4) selectable in config and tested; higher order risks instability, so every filter is stability-checked (pole check) at construction and covered by unit tests. Crossover frequencies and orders live in config and are tuned on the training circuit (Interlagos).
d. The `R` transforms mainly handle tripod yaw rotating the hexapod frame, and may also be applied to the hexapod tilt for better tilt rendering (to be evaluated as an option, off by default).

**Finding (week 3, `scripts/band_sum_diagnostic.py`): independent frequency-divider filters and cancellation.** Summing the complex responses of low, band and high paths (all unit gain to the driver):
| Divider order | Worst gain of the sum, crossovers 0.1/2 Hz | 0.2/1 Hz | 0.05/0.5 Hz |
|---|---|---|---|
| 1 | +0.4 dB | +1.3 dB | +0.8 dB |
| 2 | **-26.4 dB** | **-15.8 dB** | **-20.9 dB** |
| 3 | -0.5 dB | -2.4 dB | -1.0 dB |
| 4 | +3.0 dB | +2.7 dB | +2.9 dB |
Even-order independent Butterworth bands are in anti-phase at the crossover, so a second-order divider would create a near-complete "hole" in the felt motion there. The washout (return-to-centre high-pass) stays second order as you prefer; this applies only to the **frequency divider**. Options to test as an A/B KPI (not decide by assumption): (i) odd-order divider (1st or 3rd), (ii) the complementary-split switch, (iii) keep your reference design if its filters differ from my Butterworth assumption. Default until tested: **3rd-order divider, 2nd-order washout**.

## 4c. Neutral starting values from demand spectrum vs platform capability (2026-01-01)
Method (`scripts/f1/crossover_analysis.py`, generic platform derated 0.75, median of Interlagos, Monza, Spa real-lap reconstructions, 1/3-octave bands): demanded acceleration amplitude per band versus what each path can render at that frequency, `min(acc limit, vel limit*w, stroke*w^2)` for the tripod and hexapod, and `g*min(sin(angle limit), tilt rate/w)` for tilt. The ratio is the largest scale k a path can render. Figures: `docs/f1/figures/crossover_1_demand_vs_capability.png`, `crossover_2_max_scale.png`.
Findings: demand is concentrated at low frequency (sway ~8 m/s^2 at 0.13 Hz); the tripod out-performs the hexapod below ~0.6 Hz (4x the stroke), the hexapod above; tilt can render only ~7-9 % of sway (rate limit, placeholder) and ~11-22 % of surge; a scale k=0.3 is feasible for the tripod only from ~0.2-0.25 Hz. Laps of 75-105 s cannot resolve content below ~0.1 Hz.
Values set: divider 0.25 / 0.7 Hz (third order), heave high-pass 0.15 Hz, washouts 0.06 (tripod) and 0.25 (hexapod) Hz, tilt gains 0.12 (surge) and 0.07 (sway), k_f 0.3.
Screening of these values (mean of 3 circuits; sway; k_f 0.3) shows the fidelity-versus-stroke trade-off, to be settled by the optimisation, not by hand:
| Variant | corr at 0.33 Hz / 0.17 Hz | max travel (m) | within 10 % of centre | beyond 80 % of stroke | mean abs position |
|---|---|---|---|---|---|
| previous (0.1/1.5 Hz, washouts 0.05/0.3) | +0.65 / -0.12 | 0.75 | 13 % | 6.1 % | 49 % |
| neutral, order 3 (adopted) | +0.27 / -0.50 | 0.19 | 19 % | 5.5 % | 38 % |
| neutral, order 2 | +0.36 / -0.42 | 0.32 | 18 % | 7.4 % | 40 % |
| neutral, order 1 | +0.45 / +0.02 | 0.50 | 16 % | 14.0 % | 45 % |
Divider order and the crossover/washout frequencies are optimisation variables. Content below the lower edge is reproduced with inverted phase (the false-cue effect the KPI will measure).

## 5. Vestibular model (evaluation metric)
Standard linear models: **otolith** (specific force sensor) and **semicircular canals** (angular velocity sensor, with high-pass behaviour). The platform's felt specific force is translational acceleration plus the gravity component from tilt. Both the real demand and the platform motion are passed through the same model; the difference is the sensation error. Parameter values come from the literature (Telban-Cardullo / Young-Meiry style); **I will cite and verify each value against its source before use**, not from memory.
Limit: a linear model of a seated driver; no visual or vibration cues. Used for *relative* comparison.

## 6. KPIs
| KPI | Definition |
|---|---|
| Sensation error | RMS of (perceived real minus perceived platform), per channel, normalised by perceived real RMS |
| Correlation and phase lag | cross-correlation peak and lag per channel, after perception |
| False cues | sensation-error energy where the real perceived signal is below a small threshold (motion rendered that shouldn't be felt) |
| Limit saturation | % of time within 5 % of stroke, velocity, acceleration limits, per axis |
| Tilt-rate violations | time the tilt rate exceeds the perception threshold |
| Jerk | RMS and peak of platform jerk |
| Compute time per step | measured on the same code path |
Each result stores the input file `version` and `source`, so benchmarks stay reproducible after data changes.

## 7. Implementation language (revised: C++ core, no port)
One implementation only: the washout, platform limits and filters are written **once in C++** (Eigen, CMake) as a library `mcue_core`, exposed to Python with **pybind11**. Python keeps data, vestibular model, KPIs, tuning loops and plots, and calls the C++ washout directly. Phase 2 wraps the same library in a ROS 2 node. Nothing is written twice.
- Correctness: C++ unit tests (Catch2) with known answers; a Python test uses scipy filters as an independent oracle (a check, not a second implementation).
- Cost: slower first iteration and a build step, accepted to avoid rework.
- Compute time per step is measured on the real code path.

## 8. Tests
Unit tests with known answers: steady corner gives pure tilt after the transient; step input to the high-pass returns to zero; saturation never exceeded; MotionInput roundtrip; vestibular model step responses match their analytic transfer functions.

## 9. Plan (about 5 weeks at your pace, weeks 3-8 of the project)
1. C++ core skeleton: filters, platform limits, cueing interface, tests (week 3, **done**); KPI skeleton next.
2. Classical washout in C++ with pybind11 and unit tests (week 4).
3. Vestibular model with sourced parameters (week 5).
4. Tuning on Interlagos, test on Monza and Spa; first benchmark report (week 6).
5. Weeks 7-8: remaining KPIs, robustness runs (data-error sensitivity), phase 1 write-up and publish. (C++ is built from the start, so there is no separate port step.)

## 10. Risks
- Input bandwidth is under 2 Hz, so high-frequency washout channels have little to do; the benchmark mainly stresses the low-frequency split and tilt coordination.
- Braking peaks are underestimated (x0.8), so saturation looks milder than reality; state this beside every saturation number.
- Vestibular parameters differ between papers; report sensitivity to them, not one number.

## 11. Decisions (confirmed)
1. **Platform model: Level A, limits only**, using the platform limits you provided. The real values load only from the git-ignored local file; the repo carries the generic config. **9-DoF (tripod + hexapod) in phase 1, per section 4b** (changed from hexapod-only on 2025-12-30); derate 0.75 for combined motion. The generic config must gain tripod placeholders.
2. **C++ core with pybind11**, no Python-then-port step (avoids rework).
3. **Train on Interlagos, test on Monza and Spa.** Monaco excluded (documented gate exception).
4. **Tilt-rate limit:** a few deg/s typical; the exact default is set only after confirming the figure from a source.

## 12. Perception model, incongruence metric and first classical result (2026-01-01)
Sole reference from here on: F. Ellensohn, *Urban Motion Cueing Algorithms: Trajectory Optimization for Driving Simulators*, TUM 2019 (section numbers below refer to it).

**Vestibular model** (C++, `cpp/src/vestibular.cpp`, `config/perception.yaml`). Semicircular canals `tauL tauA s^2 / ((1+tauL s)(1+tauA s))`, tauL 5.73 s, tauA 80 s (eq. 2.48, 5.10a). Otolith `kappa (1+tauA s)/((1+tauL s)(1+tauS s))`, kappa 0.4, tauA 10 s, tauL 5 s, tauS 0.016 s (eq. 5.10b). The thesis attributes the values to Telban et al.; they were not re-checked against that source. Thresholds are not applied inside the model (section 5.3.2 neglects them); 0.17 m/s^2 and 3 deg/s (section 2.7.2) normalise the error. Exact zero-order-hold discretisation; tests: exact agreement with scipy's ZOH solution (1e-6), within 3 % of the continuous solution for band-limited input, C++ frequency-response tests. The thesis prints the otolith output matrix (eq. 5.18) without kappa in its first element; the implementation follows the transfer function (5.10b) instead.

**Metric: perceived motion incongruence (PMI).** PMI(t) = norm of the six-axis difference between the perceived simulator and perceived vehicle motion, each axis divided by its threshold (the thesis cost term of eq. 5.37/5.39 with all weights 1). Unit: multiples of the perception threshold. It is *not* the thesis' continuous or post-hoc rating (CR/PR are human ratings from 35 participants, section 6.4.1). The thesis' fitted rating model predicted another algorithm's ratings 33-46 % worse than its own (section 6.6.4, Table 6.6), so no rating model is fitted here and the 0-10 scale is not claimed. Display smoothing: 2 s causal moving average (the thesis rating model uses N = 10 samples at 0.2 s).

**Segmentation** (`src/mcue/segments.py`): corners from smoothed yaw rate with hysteresis, S-curves merged (opposite-sign corners, at most 10 s), braking zones, straights. Labels are generic (`Turn 3 medium`); official corner names were not verified.

**Reference facts taken from the thesis:** tilt rate about 3 deg/s and tilt angle 20-30 deg are the usual limits (sections 2.7.1, 3.3); scaling of 0.4-0.75 is considered acceptable for road vehicles (section 3.1); frequency dividers are *complementary* first-order filters (sections 3.2, 3.7); the washout is a second-order high-pass behind the divider so that acceleration-to-position has third order (section 3.4); workspace limits are handled by a separate supervision module (3.7.1), not by the filters.

**First result** (`docs/f1/classical_baseline.md`, figures `docs/f1/figures/perception_{1_track,2_timeline,3_axes}.png`, Interlagos real lap, neutral defaults from section 4c): lap-mean PMI 76 threshold multiples; a platform that does not move scores 76.4. So, against the unscaled vehicle, the current classical washout is 0-1 % better than no motion. Against the vehicle scaled by the same k_f it is 3-17 % *worse* than no motion. Sway dominates the error (up to about 190 thresholds), then surge, then yaw rate.

**Why, and what was checked.** Not a mapping error: a sinusoid test without saturation (0.5 m/s^2, k_f = 1) gives PMI ratios (washout / at rest, below 1 is better):

| divider | 0.05 Hz | 0.1 | 0.2 | 0.3 | 0.5 | 1.0 | 1.5 |
|---|---|---|---|---|---|---|---|
| independent, order 3 (current defaults) | 0.93 | 0.97 | 1.43 | 1.11 | 0.65 | 1.77 | 1.28 |
| complementary, order 1 (thesis structure) | 1.01 | 1.06 | 0.97 | 0.95 | 0.83 | 0.57 | 0.46 |

Independent third-order high-passes at the crossovers add about 100 degrees of phase lead just above their corner frequency, which turns cues into false cues. The thesis structure helps from 0.3 Hz up but not below 0.1 Hz. On the lap both structures stay near 1.0 (thesis structure: 0.98 unscaled, 1.00-1.03 scaled) because the lap's demand (3-4 g, mostly 0.1-0.5 Hz) is far beyond what the generic platform renders at those frequencies (see section 4c).

**Open decisions (user):** (1) classical baseline structure: keep independent third-order dividers or switch to the thesis structure (complementary, first order); (2) compare against the unscaled or the scaled vehicle motion (`reference_scaled` in `config/perception.yaml`); (3) order of the improvement steps. Nothing above is tuned.

### 12.1 Decisions of 2026-01-01
* **Reference policy (user):** the Ellensohn thesis is the primary reference and the starting point for structure and values, not the only allowed source. Our own corrections and modifications are welcome; each must be labelled *ours* in code, config and results, so what is from the thesis and what was added stays visible.
* **Classical baseline = thesis structure:** complementary first-order frequency divider, second-order washout (`config/f1/washout.yaml`). Correction 2027-01-02: one part differs from the thesis and is *ours*: tilt uses its own gain on the raw force, while the thesis feeds tilt from the scaled low-pass signal (eq. 3.9/3.10). With k_tilt below k_f part of the low band is dropped. The earlier independent third-order variant remains available (`complementary: false`, `order: 3`).
* **Error reference = scaled vehicle motion** (`reference_scaled: true`, *ours*): the vehicle motion is scaled by the washout's own k_f, k_w before comparison, so the metric reflects the filter's fidelity and not the fixed gap between F1 forces and platform capability.
* **Result with these settings** (Interlagos, generic platform, k_f 0.3): lap-mean PMI 23.86 against 23.79 for a platform at rest (independent third-order variant: 24.6 against 23.8). The baseline is therefore at parity with no motion on this lap; it improves on the sinusoid test from 0.3 Hz upward (section 12) but cannot help where the lap's demand sits (0.1-0.5 Hz, 3-4 g). Segments where it is clearly better than at rest: opening straight (6.2 against 7.7), Turn 5 (31.0 against 34.0). Worse: straight 3 (10.9 against 7.6, washout return motion).
* **Improvement ladder proposed for the progressive graph** (every step switchable, same metric, same lap): 1 classical, fixed neutral values (thesis structure); 2 + centring term (*ours*: position and velocity feedback, so the platform always returns after saturation); 3 + amplitude-dependent soft scaling before the divider (*ours*); 4 + offline-tuned parameters with a cost function (thesis eq. 5.37 style: perceived error plus workspace terms); 5 adaptive. Steps 2-4 are ordered by effort; the order can change if a step turns out to matter more.


### 12.2 Ladder step 2: centring (*ours*, 2027-01-02)
Switch `washout.centring` (default off, so step 1 is unchanged). The second-order washout acts on the platform's actual state, `x'' = a_in - 2 zeta wn x' - wn^2 x`, followed by the platform limiter; wn from the washout frequencies, zeta = 0.707. Same filter as before while nothing clips. On both yaw axes the washout moves behind the yaw divider, and the yaw acceleration limit and braking-distance limiter then apply too.

Interlagos, generic platform, off -> on: lap-mean PMI 23.86 -> 23.21 (platform at rest 23.79), rms 29.22 -> 28.35. All translation and yaw axes return to centre in the 60 s of rest after the lap (off: they stay offset, tripod x at its end stop). Time within 5 % of the stop: tripod x 39 -> 34 %, tripod y 34 -> 34 %, hexapod x 32 -> 16 %, y 33 -> 28 %, z 14 -> 2 %. The stroke budget problem remains (step 3). One lap only; Monza and Spa are reserved for testing.

### 12.3 Ladder step 3: soft scaling (*ours*, 2027-01-02)
Switch `soft_scaling.enabled` (default off). Horizontal demand before the divider: r' = A tanh(r/A), r = length of the scaled (surge, sway) vector, direction kept. A = 1.85 m/s^2 = tripod stroke 0.75 m x (2 pi 0.25 Hz)^2, from capability, not tuned. Memoryless, so no lag, but it distorts the waveform. Heave, rotation and the tilt path are unchanged.

Interlagos, generic platform, centring on, step 2 -> step 3: lap-mean PMI 23.21 -> 22.06 (platform at rest 23.79), rms 28.35 -> 27.06; time within 5 % of the stop: tripod x/y 34/34 -> 3/17 %, hexapod x/y 16/28 -> 0/2 %.

**Read with care:** with the horizontal translation removed altogether (A = 0.001: only tilt, heave and rotation move) PMI is 22.02, rms 26.70. A sweep of A from 0.25 to 5 never beats that by more than 0.03. So step 3 lowers PMI by moving less; on this lap and metric the horizontal translation adds no measurable benefit. This must be understood before step 4, because a cost function built on this error would tend to switch the translation off. One lap only.

### 12.4 Why horizontal translation does not lower PMI (analysis, 2027-01-02)
`scripts/f1/translation_analysis.py`, Interlagos, generic platform. "Need" = what tilt leaves uncovered of the scaled vehicle signal (perceived, threshold units); "given" = what translation adds.

1. **Limiters add false cues.** With platform limits (step 2) given and need are uncorrelated or opposed in almost every band, and above 1 Hz the platform adds 2.2 (surge) / 3.5 (sway) thresholds rms where 0.1 / 1.0 is needed. Freeing only the translation limits brings this to 0.1 / 0.9 with correlation +0.7 / +0.85. Soft scaling reduces it but does not remove it.
2. **The hexapod path is in antiphase below 0.5 Hz even without limits** (correlation -0.6 to -0.8 between 0.1 and 0.5 Hz): first-order divider high-pass at 0.7 Hz (76 deg lead at 0.17 Hz) plus second-order washout at 0.25 Hz (119 deg) is about 195 deg. The tripod path without limits is in phase above 0.25 Hz (correlation about 0.9).
3. **The metric has little room for translation.** A perfect horizontal platform above 0.25 Hz would give PMI 21.44 against 22.02 with none (above 0.5 Hz: 21.78). The error is dominated by content below 0.25 Hz (sustained cornering, which the tilt gain 0.07 cannot cover for a reference scaled by 0.3) and by yaw rate.

Consequence for step 4: with `reference_scaled`, k_f also scales the reference, so an optimiser tuning k_f against this error would be rewarded for shrinking it. The reference scale must be fixed separately from the tuned parameters. The band split is an FFT of one non-periodic lap: read it as indicative.

### 12.5 Corrections before hand tuning (independent review, 2027-01-02)
* **Fixed reference scale** (`reference_scale` in `config/perception.yaml`): before, the reference followed k_f / k_w, so lowering a gain always looked better. Results at the default gains are unchanged.
* Yaw frequency split is now complementary like the translation split (it cancelled at the crossover for divider order >= 2). No change at order 1.
* Washout order below 2 is rejected. End-stop braking strength is configurable (`limit_brake_fraction`, default 0.9 as before); on this lap it changes PMI by about 0.02.
* Plot scripts now always use the generic platform file for published figures.
* **Known limits, not fixed:** yaw follows the vehicle poorly (correlation -0.14, error above platform at rest); tilt-rate limiter active 61 % (roll) / 53 % (pitch) of the lap; the washout filters start from rest while the vehicle starts mid-motion, so the first seconds flatter the result; lap-mean PMI is nearly flat against most parameters.
* **Correction to 12.2:** Monza and Spa are not fully untouched test circuits: the crossover and washout values of section 4c came from the median demand of all three circuits (with the earlier third-order divider). State this beside any test result.

**Tuning tool:** `python scripts/tune_ui.py` (local web page). Saves to `config/f1/washout.tuned.yaml`.

### 12.6 Smoother limiters (*ours*, 2027-01-02, found on the road manoeuvres)
The end-stop limiter switched its braking on in one step and the tilt speed could change instantly. Both are now
gradual (`docs/architecture.md`, Smoothness). This changes every result computed with the washout: the Interlagos
classical baseline moved from PMI 23.86 to 22.89 (platform at rest 23.79). Figures and `classical_baseline.md` were
regenerated; the F1 mechanics and platform figures now run with centring on. Numbers quoted in sections 12.1-12.5 are
from before this change and were not recomputed.
