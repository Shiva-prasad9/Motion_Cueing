# Road-car manoeuvre results (classical washout)

Written 2027-01-02 by `scripts/run_manoeuvres.py` with `config/road/washout.tuned.yaml`, target scale 0.5, generic platform.
Manoeuvres are ideal path kinematics on a flat road with assumed body roll and pitch, so these results test
the algorithm, not what a driver would feel. PMI is a model prediction, not a human rating (see `docs/architecture.md`).

Peak ratio: share of the target peak reproduced. Shift: positive = simulator late. Correlation: 1 = same shape.
PMI is over the whole manoeuvre and all axes; compare it with the platform at rest.

| Manoeuvre | Axis | Peak ratio | Shift (s) | Correlation | PMI | PMI at rest | Figure |
|---|---|---|---|---|---|---|---|
| single lane change | sway | 0.56 | +2.00 | 0.35 | 1.10 | 0.96 | [figure](figures/single_lane_change.png) |
| single lane change | roll | 1.51 | +1.45 | 0.11 | 1.10 | 0.96 | [figure](figures/single_lane_change.png) |
| single lane change | yaw | 0.77 | -0.55 | 0.15 | 1.10 | 0.96 | [figure](figures/single_lane_change.png) |
| double lane change | sway | 0.61 | +2.00 | 0.33 | 1.53 | 1.41 | [figure](figures/double_lane_change.png) |
| double lane change | roll | 1.56 | +1.42 | 0.12 | 1.53 | 1.41 | [figure](figures/double_lane_change.png) |
| double lane change | yaw | 0.77 | -0.55 | 0.18 | 1.53 | 1.41 | [figure](figures/double_lane_change.png) |
| slalom | sway | 0.45 | -0.59 | 0.44 | 3.07 | 3.10 | [figure](figures/slalom.png) |
| slalom | roll | 1.49 | +1.35 | -0.38 | 3.07 | 3.10 | [figure](figures/slalom.png) |
| slalom | yaw | 0.67 | -0.88 | -0.01 | 3.07 | 3.10 | [figure](figures/slalom.png) |
| u turn | sway | 0.80 | +0.39 | 0.84 | 3.57 | 4.33 | [figure](figures/u_turn.png) |
| u turn | roll | 2.46 | +1.24 | 0.63 | 3.57 | 4.33 | [figure](figures/u_turn.png) |
| u turn | yaw | 0.25 | -1.28 | -0.24 | 3.57 | 4.33 | [figure](figures/u_turn.png) |
| chicane | sway | 0.58 | +2.00 | 0.03 | 4.08 | 3.36 | [figure](figures/chicane.png) |
| chicane | roll | 1.48 | +1.50 | 0.29 | 4.08 | 3.36 | [figure](figures/chicane.png) |
| chicane | yaw | 0.51 | -1.70 | -0.24 | 4.08 | 3.36 | [figure](figures/chicane.png) |
| braking | surge | 0.71 | +2.00 | 0.68 | 2.03 | 3.17 | [figure](figures/braking.png) |
| braking | pitch | 2.77 | +1.55 | 0.46 | 2.03 | 3.17 | [figure](figures/braking.png) |
