# Road-car manoeuvre results (classical washout)

Written 2027-01-02 by `scripts/run_manoeuvres.py` with `config/road/washout.tuned.yaml`, target scale 0.5, generic platform.
Manoeuvres are ideal path kinematics on a flat road with assumed body roll and pitch, so these results test
the algorithm, not what a driver would feel. PMI is a model prediction, not a human rating (see `docs/architecture.md`).

Peak ratio: share of the target peak reproduced. Shift: positive = simulator late. Correlation: 1 = same shape.
PMI is over the whole manoeuvre and all axes; compare it with the platform at rest.

| Manoeuvre | Axis | Peak ratio | Shift (s) | Correlation | PMI | PMI at rest | Figure |
|---|---|---|---|---|---|---|---|
| single lane change | sway | 0.52 | -0.24 | 0.69 | 0.93 | 0.96 | [figure](figures/single_lane_change.png) |
| single lane change | roll | 1.99 | +0.24 | 0.43 | 0.93 | 0.96 | [figure](figures/single_lane_change.png) |
| single lane change | yaw | 0.77 | -0.55 | 0.15 | 0.93 | 0.96 | [figure](figures/single_lane_change.png) |
| double lane change | sway | 0.58 | -0.24 | 0.67 | 1.30 | 1.41 | [figure](figures/double_lane_change.png) |
| double lane change | roll | 2.02 | +0.20 | 0.45 | 1.30 | 1.41 | [figure](figures/double_lane_change.png) |
| double lane change | yaw | 0.77 | -0.55 | 0.18 | 1.30 | 1.41 | [figure](figures/double_lane_change.png) |
| slalom | sway | 0.94 | -0.63 | 0.37 | 3.11 | 3.10 | [figure](figures/slalom.png) |
| slalom | roll | 1.76 | +1.17 | -0.21 | 3.11 | 3.10 | [figure](figures/slalom.png) |
| slalom | yaw | 0.67 | -0.88 | -0.01 | 3.11 | 3.10 | [figure](figures/slalom.png) |
| u turn | sway | 0.80 | +0.41 | 0.84 | 3.57 | 4.33 | [figure](figures/u_turn.png) |
| u turn | roll | 2.45 | +1.25 | 0.62 | 3.57 | 4.33 | [figure](figures/u_turn.png) |
| u turn | yaw | 0.25 | -1.28 | -0.24 | 3.57 | 4.33 | [figure](figures/u_turn.png) |
| chicane | sway | 1.22 | +2.00 | 0.10 | 4.08 | 3.36 | [figure](figures/chicane.png) |
| chicane | roll | 1.56 | +1.47 | 0.29 | 4.08 | 3.36 | [figure](figures/chicane.png) |
| chicane | yaw | 0.51 | -1.70 | -0.24 | 4.08 | 3.36 | [figure](figures/chicane.png) |
| braking | surge | 1.42 | +2.00 | 0.60 | 2.01 | 3.17 | [figure](figures/braking.png) |
| braking | pitch | 2.91 | +1.56 | 0.49 | 2.01 | 3.17 | [figure](figures/braking.png) |
