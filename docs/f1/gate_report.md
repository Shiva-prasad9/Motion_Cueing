# Data gate report: telemetry reconstruction

Status: **GATE CLOSED (2025-12-30), PASS with a documented exception.** Interlagos, Monza, Spa pass 10/10. Monaco fails 2/10 (lateral and yaw RMS); kept as a known limit and a later improvement study. Thresholds unchanged.
Date of first trial: 2025-12-30. Source: OpenF1, 2025 Sao Paulo race (session 9869).

## Question
Can body-frame vehicle motion be reconstructed from public F1 telemetry (speed ~3.9 Hz, position ~3.8 Hz, no IMU) accurately enough to benchmark motion cueing algorithms?

## Method
1. **Centreline** from one lap's location samples: closed curve, Fourier low-pass (45 harmonics horizontal, 12 vertical), analytic heading/curvature/slope.
2. **Reconstruction**: speed by smoothing spline; position along track by projecting location onto the centreline; longitudinal acceleration = dv/dt; lateral acceleration = v^2 * curvature; yaw rate = v * curvature; slope from elevation. Banking is unavailable and assumed zero.
3. **Synthetic ground truth**: point-mass lap simulation on an *independent* track (another driver's line), then degraded like OpenF1: real time stamps including gaps, speed rounded to whole km/h, Gaussian position noise (0.7 m, measured on real laps), vertical noise 0.5 m. Reconstructed with the centreline built from the degraded lap itself, as in real use. Mean of 5 seeds.
4. **Real-lap sanity checks**: distance integrates to track length, peak g plausible, two drivers' laps agree.

## Interlagos result (thresholds in `config/f1/gate.yaml`)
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

## All circuits (first run, thresholds unchanged)
| Check (threshold) | Interlagos | Monza | Monaco | Spa |
|---|---|---|---|---|
| Distance vs track (<=1 %) | +0.13 | -0.40 | +0.39 | +0.05 |
| Lateral RMS (<=15 %) | 10.7 | 8.7 | **17.7 FAIL** | 4.6 |
| Yaw RMS (<=15 %) | 10.2 | 8.0 | **15.9 FAIL** | 6.3 |
| Longitudinal RMS (<=10 %) | 5.9 | 5.3 | 7.3 | 5.7 |
| Braking peak recovery (>=0.80) | 0.83 | 0.82 | 0.81 | 0.84 |
| Lateral peak ratio (0.80-1.25) | 1.16 | 0.86 | 1.08 | 0.91 |
| Two-driver consistency (>=0.85) | 0.941 | 0.883 | 0.918 | 0.986 |
| Peak lateral g (<=6.5) | 5.9 | 5.5 | 6.0 | 6.3 |
| Peak braking g (<=6.0) | 3.6 | 4.1 | 3.5 | 3.8 |

Raw data rates are 3.6-3.9 Hz on all circuits; largest gaps 1.0-1.3 s.

### Monaco failure: diagnosis
- Not fixable by smoothing: with the truth built at 45 harmonics, reconstruction at 30/45/70/100 harmonics gives lateral error 20.9/17.7/22.7/38.2 %. 45 is also best on Interlagos (12.1/10.6/17.6/34.7 %).
- Monaco has much tighter corners (truth max curvature 0.128 1/m, radius ~8 m, against 0.059 at Interlagos). Working hypothesis: at ~3.8 Hz and low speed the position samples cannot resolve hairpin geometry, so curvature is blurred. This is consistent with the data but not proven.
- Truth tracks built with 90 harmonics gave 83-90 s laps (noise-induced curvature), so those variants are invalid and were discarded.
- The peak-ratio check passes (1.08), so peaks are not systematically wrong; the error is in shape/timing of the curvature.
- **Decision: keep thresholds; Monaco stays a documented failure of the method on very tight circuits.** Phase 1 benchmarks use Interlagos, Monza and Spa. Rejected for now: per-circuit thresholds (weakens what a pass means).
- **Later study:** improve the method on Monaco (e.g. fuse speed and position, or fit curvature with an arc-length-based model) and rerun the same gate with unchanged thresholds. Test the tight-corner hypothesis directly, e.g. by synthetic laps with increasing minimum corner radius.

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
Phase 1: platform model, classical washout, vestibular model, KPI framework, first benchmark on Interlagos, Monza, Spa (inputs: `MotionInput` files via `scripts/f1/make_motion_input.py`). `python scripts/f1/run_gate.py <circuit>` reruns any circuit. Cueing code must read only `MotionInput` files (`src/mcue/motion_input.py`).
