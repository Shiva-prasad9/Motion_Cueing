# Phase 1 design proposal: platform model, classical washout, vestibular metric, KPIs

Status: **proposal, no code written.** Decisions needing your answer are in the last section.

## 1. Scope
Phase 1 answers one question: *given limited platform travel, how well does a classical washout algorithm reproduce the motion demand of real F1 laps, as judged by a human-perception model?* It establishes the benchmark harness that adaptive washout and LQR (next) plug into.

In scope: hexapod only; classical washout; vestibular model; KPIs; benchmark on Interlagos, Monza, Spa (train on one, test on the other two). Out of scope: tripod, adaptive washout, LQR, MPC, ROS 2, hardware, kerb/vibration cues (not in the data).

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

## 7. Implementation language
You asked for the control core in C++. Proposed path: **Python reference implementation first** (fast iteration, plots, tuning), then **C++ core library** whose outputs must match the Python reference on golden test files (tolerance 1e-6). Python stays for data, perception and KPIs; the C++ library is what ROS 2 wraps in phase 2. This doubles the washout code once, but gives a verified port and an honest benchmark of compute time.

## 8. Tests
Unit tests with known answers: steady corner gives pure tilt after the transient; step input to the high-pass returns to zero; saturation never exceeded; MotionInput roundtrip; vestibular model step responses match their analytic transfer functions.

## 9. Plan (about 5 weeks at your pace, weeks 3-8 of the project)
1. Platform limits + cueing interface + KPI skeleton (week 3).
2. Classical washout in Python + unit tests (week 4).
3. Vestibular model with sourced parameters (week 5).
4. Tuning on Interlagos, test on Monza and Spa; first benchmark report (week 6).
5. C++ port with golden-file tests (weeks 7-8). Then publish the phase 1 write-up.

## 10. Risks
- Input bandwidth is under 2 Hz, so high-frequency washout channels have little to do; the benchmark mainly stresses the low-frequency split and tilt coordination.
- Braking peaks are underestimated (x0.8), so saturation looks milder than reality; state this beside every saturation number.
- Vestibular parameters differ between papers; report sensitivity to them, not one number.

## 11. Decisions for you
1. Level A platform model only for phase 1 (recommended), or also Level B leg kinematics?
2. Python reference then C++ port (recommended), or write C++ directly?
3. Train on Interlagos, test on Monza and Spa (recommended), or another split?
4. Tilt-rate limit default: a few deg/s is the usual range. I will confirm the figure from a source before setting it.
