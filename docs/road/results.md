# Road-car manoeuvre results (classical washout)

Written 2027-01-02 by `scripts/run_manoeuvres.py` with `config/road/washout.yaml`, target scale 0.5, generic platform.
Manoeuvres are ideal path kinematics on a flat road with assumed body roll and pitch, so these results test
the algorithm, not what a driver would feel. PMI is a model prediction, not a human rating (see `docs/architecture.md`).

Peak ratio: share of the target peak reproduced. Shift: positive = simulator late. Correlation: 1 = same shape.
PMI is over the whole manoeuvre and all axes; compare it with the platform at rest.

| Manoeuvre | Axis | Peak ratio | Shift (s) | Correlation | PMI | PMI at rest | Figure |
|---|---|---|---|---|---|---|---|
| single lane change | sway | 0.63 | +2.00 | 0.16 | 1.14 | 0.96 | [figure](figures/single_lane_change.png) |
| single lane change | roll | 1.47 | +1.33 | 0.07 | 1.14 | 0.96 | [figure](figures/single_lane_change.png) |
| single lane change | yaw | 0.77 | -0.58 | 0.08 | 1.14 | 0.96 | [figure](figures/single_lane_change.png) |
| double lane change | sway | 0.66 | +2.00 | 0.15 | 1.60 | 1.41 | [figure](figures/double_lane_change.png) |
| double lane change | roll | 1.47 | +1.35 | 0.06 | 1.60 | 1.41 | [figure](figures/double_lane_change.png) |
| double lane change | yaw | 0.77 | -0.59 | 0.11 | 1.60 | 1.41 | [figure](figures/double_lane_change.png) |
| slalom | sway | 0.43 | -0.73 | 0.20 | 3.31 | 3.10 | [figure](figures/slalom.png) |
| slalom | roll | 1.23 | +1.18 | -0.29 | 3.31 | 3.10 | [figure](figures/slalom.png) |
| slalom | yaw | 0.65 | -0.95 | -0.12 | 3.31 | 3.10 | [figure](figures/slalom.png) |
| u turn | sway | 0.79 | +0.17 | 0.90 | 3.48 | 4.33 | [figure](figures/u_turn.png) |
| u turn | roll | 2.53 | +1.45 | 0.65 | 3.48 | 4.33 | [figure](figures/u_turn.png) |
| u turn | yaw | 0.24 | -1.36 | -0.24 | 3.48 | 4.33 | [figure](figures/u_turn.png) |
| chicane | sway | 0.56 | +2.00 | 0.06 | 3.94 | 3.36 | [figure](figures/chicane.png) |
| chicane | roll | 1.48 | +1.44 | 0.31 | 3.94 | 3.36 | [figure](figures/chicane.png) |
| chicane | yaw | 0.47 | -1.70 | -0.26 | 3.94 | 3.36 | [figure](figures/chicane.png) |
| braking | surge | 0.72 | +1.78 | 0.75 | 1.86 | 3.17 | [figure](figures/braking.png) |
| braking | pitch | 2.78 | +1.94 | 0.45 | 1.86 | 3.17 | [figure](figures/braking.png) |
