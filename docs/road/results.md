# Road-car manoeuvre results (classical washout)

Written 2027-01-02 by `scripts/run_manoeuvres.py` with `config/road/washout.yaml`, target scale 0.5, generic platform.
Manoeuvres are ideal kinematics (flat road, no body roll or pitch), so these results test the algorithm,
not what a driver would feel. PMI is a model prediction, not a human rating (see `docs/architecture.md`).

Peak ratio: share of the target peak reproduced. Shift: positive = simulator late. Correlation: 1 = same shape.
PMI is over the whole manoeuvre and all axes; compare it with the platform at rest.

| Manoeuvre | Axis | Peak ratio | Shift (s) | Correlation | PMI | PMI at rest | Figure |
|---|---|---|---|---|---|---|---|
| single lane change | sway | 0.50 | -0.25 | 0.44 | 1.01 | 0.89 | [figure](figures/single_lane_change.png) |
| single lane change | yaw | 0.77 | -0.58 | 0.08 | 1.01 | 0.89 | [figure](figures/single_lane_change.png) |
| double lane change | sway | 0.52 | -0.25 | 0.42 | 1.44 | 1.30 | [figure](figures/double_lane_change.png) |
| double lane change | yaw | 0.77 | -0.59 | 0.11 | 1.44 | 1.30 | [figure](figures/double_lane_change.png) |
| slalom | sway | 0.28 | -0.75 | 0.13 | 3.17 | 2.90 | [figure](figures/slalom.png) |
| slalom | yaw | 0.65 | -0.95 | -0.12 | 3.17 | 2.90 | [figure](figures/slalom.png) |
| u turn | sway | 0.81 | +0.25 | 0.91 | 3.45 | 4.21 | [figure](figures/u_turn.png) |
| u turn | yaw | 0.24 | -1.36 | -0.24 | 3.45 | 4.21 | [figure](figures/u_turn.png) |
| chicane | sway | 1.17 | +1.83 | 0.19 | 3.76 | 3.20 | [figure](figures/chicane.png) |
| chicane | yaw | 0.47 | -1.70 | -0.26 | 3.76 | 3.20 | [figure](figures/chicane.png) |
| braking | surge | 1.18 | +1.40 | 0.74 | 1.77 | 3.09 | [figure](figures/braking.png) |
