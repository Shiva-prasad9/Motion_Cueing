# Road-car manoeuvre results (classical washout)

Written 2027-01-02 by `scripts/run_manoeuvres.py` with `config/road/washout.yaml`, target scale 0.5, generic platform.
Manoeuvres are ideal path kinematics on a flat road with assumed body roll and pitch, so these results test
the algorithm, not what a driver would feel. PMI is a model prediction, not a human rating (see `docs/architecture.md`).

Peak ratio: share of the target peak reproduced. Shift: positive = simulator late. Correlation: 1 = same shape.
PMI is over the whole manoeuvre and all axes; compare it with the platform at rest.

| Manoeuvre | Axis | Peak ratio | Shift (s) | Correlation | PMI | PMI at rest | Figure |
|---|---|---|---|---|---|---|---|
| single lane change | sway | 0.55 | -0.31 | 0.40 | 1.07 | 0.96 | [figure](figures/single_lane_change.png) |
| single lane change | roll | 2.20 | +0.88 | 0.27 | 1.07 | 0.96 | [figure](figures/single_lane_change.png) |
| single lane change | yaw | 0.77 | -0.58 | 0.08 | 1.07 | 0.96 | [figure](figures/single_lane_change.png) |
| double lane change | sway | 0.58 | -0.32 | 0.38 | 1.51 | 1.41 | [figure](figures/double_lane_change.png) |
| double lane change | roll | 2.20 | +0.87 | 0.29 | 1.51 | 1.41 | [figure](figures/double_lane_change.png) |
| double lane change | yaw | 0.77 | -0.59 | 0.11 | 1.51 | 1.41 | [figure](figures/double_lane_change.png) |
| slalom | sway | 0.36 | -0.79 | 0.10 | 3.38 | 3.10 | [figure](figures/slalom.png) |
| slalom | roll | 1.80 | +1.15 | -0.23 | 3.38 | 3.10 | [figure](figures/slalom.png) |
| slalom | yaw | 0.65 | -0.95 | -0.12 | 3.38 | 3.10 | [figure](figures/slalom.png) |
| u turn | sway | 1.01 | +0.16 | 0.88 | 3.49 | 4.33 | [figure](figures/u_turn.png) |
| u turn | roll | 2.56 | +1.49 | 0.64 | 3.49 | 4.33 | [figure](figures/u_turn.png) |
| u turn | yaw | 0.24 | -1.36 | -0.24 | 3.49 | 4.33 | [figure](figures/u_turn.png) |
| chicane | sway | 1.22 | +1.69 | 0.09 | 4.02 | 3.36 | [figure](figures/chicane.png) |
| chicane | roll | 1.55 | +1.47 | 0.27 | 4.02 | 3.36 | [figure](figures/chicane.png) |
| chicane | yaw | 0.47 | -1.70 | -0.26 | 4.02 | 3.36 | [figure](figures/chicane.png) |
| braking | surge | 1.17 | +1.46 | 0.72 | 1.83 | 3.17 | [figure](figures/braking.png) |
| braking | pitch | 2.89 | +0.00 | 0.49 | 1.83 | 3.17 | [figure](figures/braking.png) |
