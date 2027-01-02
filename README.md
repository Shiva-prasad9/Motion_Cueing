# Motion_Cueing

Motion cueing driven by reconstructed real F1 telemetry, with comparison of cueing algorithms on a limited-travel motion platform.

## Idea
A racing car produces several g of acceleration. A motion platform has centimetres to a few metres of travel. A motion cueing algorithm decides how to move the platform so the driver *feels* something close to the real motion. This project builds and benchmarks such algorithms on real F1 circuits.

## Pipeline
1. **Telemetry:** public OpenF1 data (speed, throttle, brake, gear at ~4 Hz; position at ~3.5 Hz). No accelerometer data is available.
2. **Reconstruction:** body-frame longitudinal/lateral acceleration, yaw rate and tilt from speed and the track centreline, validated against a synthetic ground-truth lap.
3. **Cueing algorithms:** classical washout, adaptive washout, LQR (MPC planned), with tilt coordination.
4. **Platform model:** workspace, velocity and acceleration limits (generic 6-DoF platform; parameters in `config/`).
5. **Evaluation:** vestibular perception model, sensation error, phase lag, false cues, limit saturation, compute time.
6. **Real-time visualisation:** C++ / ROS 2 nodes (soft real-time, timing reported).

## Status
- **Phase 0, data gate: closed (pass with one documented exception).** Reconstruction from OpenF1 telemetry is validated against a synthetic ground-truth lap on four circuits: Interlagos, Monza and Spa pass all checks; Monaco (very tight corners) fails lateral and yaw error and is kept as a known limit and a later improvement study. See [`docs/f1/gate_report.md`](docs/f1/gate_report.md).
- **Phase 1, design proposal:** [`docs/f1/design_log.md`](docs/f1/design_log.md) (platform model, classical washout, vestibular metric, KPIs). No cueing code yet.

## What the data can and cannot support
Reconstructed motion has no content above ~2 Hz (no kerbs, vibration, engine shocks), underestimates braking peaks (~x0.8) and has no banking. It supports **comparing cueing algorithms with each other** on realistic F1 demand. It does **not** support claims about what a driver actually feels.

## Reproduce the gate
```
python scripts/f1/run_gate.py interlagos monza monaco spa
```
Cueing code reads only `MotionInput` files (`src/mcue/motion_input.py`), never the telemetry code.

## Layout
`src/mcue/` Python package · `config/` platform and gate settings · `data/tracks/` track centrelines · `tests/` · `docs/`

## Setup
```
python -m venv .venv && source .venv/bin/activate
pip install -e .
```

## Notes
`config/platform.generic.yaml` holds placeholder platform values. A `config/platform.local.yaml` overrides them and is git-ignored.
