# Road-car manoeuvre results (classical washout)

Written 2027-01-02 by `scripts/run_manoeuvres.py` with `config/road/optimised/shared.yaml`, target scale 0.5, generic platform.
Manoeuvres are ideal path kinematics on a flat road with assumed body roll and pitch, so these results test
the algorithm, not what a driver would feel. PMI is a model prediction, not a human rating (see `docs/architecture.md`).

Peak ratio: share of the target peak reproduced. Shift: positive = simulator late. Correlation: 1 = same shape.
PMI is over the whole manoeuvre and all axes; compare it with the platform at rest.

| Manoeuvre | Axis | Peak ratio | Shift (s) | Correlation | PMI | PMI at rest | Figure |
|---|---|---|---|---|---|---|---|
| single lane change | sway | 0.54 | +0.02 | 0.98 | 0.59 | 0.96 | [figure](figures/single_lane_change.png) |
| single lane change | roll | 2.35 | +0.14 | 0.86 | 0.59 | 0.96 | [figure](figures/single_lane_change.png) |
| single lane change | yaw | 0.37 | -0.15 | 0.91 | 0.59 | 0.96 | [figure](figures/single_lane_change.png) |
| double lane change | sway | 0.55 | +0.02 | 0.98 | 0.86 | 1.41 | [figure](figures/double_lane_change.png) |
| double lane change | roll | 2.35 | +0.14 | 0.86 | 0.86 | 1.41 | [figure](figures/double_lane_change.png) |
| double lane change | yaw | 0.38 | -0.14 | 0.90 | 0.86 | 1.41 | [figure](figures/double_lane_change.png) |
| slalom | sway | 0.47 | -0.08 | 0.98 | 1.88 | 3.10 | [figure](figures/slalom.png) |
| slalom | roll | 2.19 | +0.35 | 0.75 | 1.88 | 3.10 | [figure](figures/slalom.png) |
| slalom | yaw | 0.35 | -0.21 | 0.93 | 1.88 | 3.10 | [figure](figures/slalom.png) |
| u turn | sway | 0.51 | +0.00 | 0.99 | 3.44 | 4.33 | [figure](figures/u_turn.png) |
| u turn | roll | 2.87 | +0.16 | 0.93 | 3.44 | 4.33 | [figure](figures/u_turn.png) |
| u turn | yaw | 0.25 | -2.00 | 0.47 | 3.44 | 4.33 | [figure](figures/u_turn.png) |
| chicane | sway | 0.48 | +0.00 | 0.99 | 2.31 | 3.36 | [figure](figures/chicane.png) |
| chicane | roll | 1.90 | +0.03 | 0.84 | 2.31 | 3.36 | [figure](figures/chicane.png) |
| chicane | yaw | 0.37 | -0.35 | 0.74 | 2.31 | 3.36 | [figure](figures/chicane.png) |
| braking | surge | 0.72 | +0.50 | 0.87 | 1.58 | 3.17 | [figure](figures/braking.png) |
| braking | pitch | 3.32 | +0.06 | 0.56 | 1.58 | 3.17 | [figure](figures/braking.png) |
