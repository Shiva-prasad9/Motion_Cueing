# Data gate report: telemetry reconstruction

Status: **Interlagos passes (10/10 checks). Monza, Monaco, Spa: pending** (configured, not yet run).
Date of first trial: 2025-12-30. Source: OpenF1, 2025 Sao Paulo race (session 9869).

## Question
Can body-frame vehicle motion be reconstructed from public F1 telemetry (speed ~3.9 Hz, position ~3.8 Hz, no IMU) accurately enough to benchmark motion cueing algorithms?

## Method
1. **Centreline** from one lap's location samples: closed curve, Fourier low-pass (45 harmonics horizontal, 12 vertical), analytic heading/curvature/slope.
2. **Reconstruction**: speed by smoothing spline; position along track by projecting location onto the centreline; longitudinal acceleration = dv/dt; lateral acceleration = v^2 * curvature; yaw rate = v * curvature; slope from elevation. Banking is unavailable and assumed zero.
3. **Synthetic ground truth**: point-mass lap simulation on an *independent* track (another driver's line), then degraded like OpenF1: real time stamps including gaps, speed rounded to whole km/h, Gaussian position noise (0.7 m, measured on real laps), vertical noise 0.5 m. Reconstructed with the centreline built from the degraded lap itself, as in real use. Mean of 5 seeds.
4. **Real-lap sanity checks**: distance integrates to track length, peak g plausible, two drivers' laps agree.

## Interlagos result (thresholds in `config/gate.yaml`)
| Check | Result | Threshold |
|---|---|---|
| Distance vs track length (real lap) | +0.13 % | within 1 % |
| Distance error (synthetic) | -0.06 % | within 1 % |
| Lateral accel RMS error | 10.7 % of peak | <= 15 % |
| Yaw rate RMS error | 10.2 % of peak | <= 15 % |
| Longitudinal accel RMS error | 5.9 % of peak | <= 10 % |
| Braking peak recovery | x0.83 | >= 0.80 |
| Lateral peak ratio | x1.16 | 0.80 to 1.25 |
| Two-driver lateral consistency | r = 0.941 | >= 0.85 |
| Peak lateral g (real lap) | 5.9 g | <= 6.5 g |
| Peak braking g (real lap) | 3.6 g | <= 6.0 g |

Measured data rates on the chosen lap: car data 3.88 Hz, location 3.81 Hz, largest gap 1.04 s (two gaps above 0.5 s per channel).

## What the data supports
- Sustained lateral and longitudinal force and yaw rate, below about 2 Hz, corner by corner.
- Elevation and slope (matches published relief: 44 m measured against 40-43 m reported).
- **Valid use:** comparing cueing algorithms against each other on realistic F1 demand.
- **Invalid use:** claims about what a driver actually feels.

## Known limits
- No content above ~2 Hz (kerbs, vibration, engine and gear shocks). The platform's high-frequency bandwidth cannot be exercised.
- Braking peaks are underestimated (x0.83 here; worse with more smoothing: x0.54 at lambda 0.5). Platform saturation will look milder than reality.
- Lateral peaks are overestimated by up to ~16 %. A 5.9 g peak occurs on the real lap; the synthetic car peaks at 4.4 g, but its grip is assumed, so this is not proof of error.
- Position noise is the dominant risk for lateral/yaw: error is ~9 % at 0.3 m, ~12 % at 1 m, ~37 % at 4 m. Measured noise is ~0.7 m rms (upper bound).
- Banking is unavailable. Sources describe banked corners at Turn 1 and the final turn but give no angles. A 3-degree assumed banking changed lateral force error by under 0.2 points; real angles may differ. Vertical force `f_z` comes from second derivatives of smoothed elevation and is **not validated**.
- The truth vehicle parameters, the 3-degree banking, noise levels and the brake-ramp time constant are assumptions. Truth and reconstruction tracks both come from OpenF1, so some geometry errors may be correlated (test may be slightly optimistic).
- Smoothing lambda 0.01 was chosen from synthetic data where speed noise is rounding only; real speed may be noisier.

## Thresholds
Set after the first Interlagos trial, from the observed error levels, so passing is **not independent evidence**. The other circuits are the real test of the thresholds; if they fail, we record whether the thresholds or the method must change.

## Next
Run `python scripts/run_gate.py monza monaco spa` (laps are selected automatically: fastest clean laps of two different drivers). Review per-circuit failures before phase 1 cueing work. Cueing code must read only `MotionInput` files (`src/mcue/motion_input.py`).
