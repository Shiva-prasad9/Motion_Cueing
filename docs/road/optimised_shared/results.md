# Road-car manoeuvre results (classical washout)

Written 2027-01-02 by `scripts/run_manoeuvres.py` with `config/road/optimised/shared.yaml`, target scale 0.5, generic platform.
Manoeuvres are ideal path kinematics on a flat road with assumed body roll and pitch, so these results test
the algorithm, not what a driver would feel. PMI is a model prediction, not a human rating (see `docs/architecture.md`).

Peak ratio: share of the target peak reproduced. Shift: positive = simulator late. Correlation: 1 = same shape.
PMI is over the whole manoeuvre and all axes; compare it with the platform at rest.

| Manoeuvre | Axis | Peak ratio | Shift (s) | Correlation | PMI | PMI at rest | Figure |
|---|---|---|---|---|---|---|---|
| single lane change | sway | 0.69 | +0.00 | 0.95 | 0.59 | 0.96 | [figure](figures/single_lane_change.png) |
| single lane change | roll | 2.25 | +0.19 | 0.77 | 0.59 | 0.96 | [figure](figures/single_lane_change.png) |
| single lane change | yaw | 0.34 | -0.10 | 0.95 | 0.59 | 0.96 | [figure](figures/single_lane_change.png) |
| double lane change | sway | 0.69 | +0.01 | 0.95 | 0.86 | 1.41 | [figure](figures/double_lane_change.png) |
| double lane change | roll | 2.26 | +0.19 | 0.77 | 0.86 | 1.41 | [figure](figures/double_lane_change.png) |
| double lane change | yaw | 0.36 | -0.10 | 0.94 | 0.86 | 1.41 | [figure](figures/double_lane_change.png) |
| slalom | sway | 0.61 | -0.18 | 0.94 | 1.79 | 3.10 | [figure](figures/slalom.png) |
| slalom | roll | 2.10 | +0.49 | 0.62 | 1.79 | 3.10 | [figure](figures/slalom.png) |
| slalom | yaw | 0.32 | -0.14 | 0.97 | 1.79 | 3.10 | [figure](figures/slalom.png) |
| u turn | sway | 0.53 | -0.01 | 0.95 | 3.52 | 4.33 | [figure](figures/u_turn.png) |
| u turn | roll | 2.64 | +0.18 | 0.91 | 3.52 | 4.33 | [figure](figures/u_turn.png) |
| u turn | yaw | 0.28 | -2.00 | 0.45 | 3.52 | 4.33 | [figure](figures/u_turn.png) |
| chicane | sway | 0.54 | +0.03 | 0.83 | 2.60 | 3.36 | [figure](figures/chicane.png) |
| chicane | roll | 1.73 | +0.06 | 0.80 | 2.60 | 3.36 | [figure](figures/chicane.png) |
| chicane | yaw | 0.38 | -0.27 | 0.81 | 2.60 | 3.36 | [figure](figures/chicane.png) |
| braking | surge | 0.60 | +0.54 | 0.88 | 1.79 | 3.17 | [figure](figures/braking.png) |
| braking | pitch | 3.23 | +0.12 | 0.58 | 1.79 | 3.17 | [figure](figures/braking.png) |
