# Offline optimisation of the classical washout (road)

Written 2027-01-02 by `scripts/optimise.py`; weights and bounds in `config/road/cost.yaml`, generic platform, target scale 0.5.

Cost J: perceived error relative to a platform at rest (1 = no better than rest) plus penalties for travel,
velocity and end stops (`src/mcue/optimisation/cost.py`). Correlation / peak ratio per axis; a low peak ratio
means the optimiser lowered the error by muting that motion.

**Limits:** manoeuvres are idealised and the same six are used to optimise and to report, so nothing here shows
how a set performs on a manoeuvre it has not seen. Scores are model predictions, not human ratings.

Mean J over the six manoeuvres: start 1.05, hand-tuned 1.00, optimised, shared 0.39, optimised, own 0.22.

| Manoeuvre | Parameters | J | error / rest | PMI | PMI at rest | main axis corr / peak | second axis corr / peak | end stop % |
|---|---|---|---|---|---|---|---|---|
| single lane change | start | 0.95 | 0.95 | 1.07 | 0.96 | sway 0.40 / 0.55 | yaw 0.08 / 0.77 | 0 |
| single lane change | hand-tuned | 0.70 | 0.70 | 0.93 | 0.96 | sway 0.69 / 0.52 | yaw 0.15 / 0.77 | 0 |
| single lane change | optimised, shared | 0.29 | 0.29 | 0.59 | 0.96 | sway 0.98 / 0.54 | yaw 0.91 / 0.37 | 0 |
| single lane change | optimised, own | 0.05 | 0.03 | 0.22 | 0.96 | sway 1.00 / 0.93 | yaw 1.00 / 1.03 | 0 |
| double lane change | start | 0.96 | 0.95 | 1.51 | 1.41 | sway 0.38 / 0.58 | yaw 0.11 / 0.77 | 0 |
| double lane change | hand-tuned | 0.71 | 0.70 | 1.30 | 1.41 | sway 0.67 / 0.58 | yaw 0.18 / 0.77 | 0 |
| double lane change | optimised, shared | 0.29 | 0.29 | 0.86 | 1.41 | sway 0.98 / 0.55 | yaw 0.90 / 0.38 | 0 |
| double lane change | optimised, own | 0.08 | 0.06 | 0.44 | 1.41 | sway 0.99 / 0.85 | yaw 1.00 / 1.02 | 0 |
| slalom | start | 1.18 | 1.16 | 3.38 | 3.10 | sway 0.10 / 0.36 | yaw -0.12 / 0.65 | 0 |
| slalom | hand-tuned | 1.12 | 0.98 | 3.11 | 3.10 | sway 0.37 / 0.94 | yaw -0.01 / 0.67 | 6 |
| slalom | optimised, shared | 0.36 | 0.35 | 1.88 | 3.10 | sway 0.98 / 0.47 | yaw 0.93 / 0.35 | 0 |
| slalom | optimised, own | 0.05 | 0.03 | 0.59 | 3.10 | sway 0.99 / 0.90 | yaw 1.00 / 1.00 | 0 |
| u turn | start | 0.99 | 0.69 | 3.49 | 4.33 | sway 0.88 / 1.01 | yaw -0.24 / 0.24 | 14 |
| u turn | hand-tuned | 0.95 | 0.72 | 3.57 | 4.33 | sway 0.84 / 0.80 | yaw -0.24 / 0.25 | 10 |
| u turn | optimised, shared | 0.63 | 0.59 | 3.44 | 4.33 | sway 0.99 / 0.51 | yaw 0.47 / 0.25 | 0 |
| u turn | optimised, own | 0.48 | 0.45 | 2.97 | 4.33 | sway 0.96 / 0.85 | yaw 0.81 / 0.14 | 0 |
| chicane | start | 1.46 | 1.23 | 4.02 | 3.36 | sway 0.09 / 1.22 | yaw -0.26 / 0.47 | 10 |
| chicane | hand-tuned | 1.47 | 1.23 | 4.08 | 3.36 | sway 0.10 / 1.22 | yaw -0.24 / 0.51 | 10 |
| chicane | optimised, shared | 0.48 | 0.46 | 2.31 | 3.36 | sway 0.99 / 0.48 | yaw 0.74 / 0.37 | 0 |
| chicane | optimised, own | 0.36 | 0.32 | 1.87 | 3.36 | sway 0.98 / 0.52 | yaw 0.94 / 0.53 | 0 |
| braking | start | 0.77 | 0.44 | 1.83 | 3.17 | surge 0.72 / 1.17 | pitch 0.49 / 2.89 | 15 |
| braking | hand-tuned | 1.02 | 0.58 | 2.01 | 3.17 | surge 0.60 / 1.42 | pitch 0.49 / 2.91 | 20 |
| braking | optimised, shared | 0.31 | 0.29 | 1.58 | 3.17 | surge 0.87 / 0.72 | pitch 0.56 / 3.32 | 0 |
| braking | optimised, own | 0.29 | 0.27 | 1.52 | 3.17 | surge 0.90 / 0.69 | pitch 0.58 / 3.33 | 0 |

## Parameter values

| Parameter | start | hand-tuned | shared | single lane change | double lane change | slalom | u turn | chicane | braking |
|---|---|---|---|---|---|---|---|---|---|
| `scale.translational.0` | 0.5 | 0.5 | 0.313 | 0.539 | 0.28 | 0.993 | 0.933 | 0.588 | 0.32 |
| `scale.translational.1` | 0.5 | 0.4 | 0.538 | 0.394 | 0.403 | 0.537 | 0.142 | 0.346 | 0.219 |
| `scale.rotational.2` | 1 | 1 | 0.358 | 0.98 | 0.954 | 0.967 | 0.148 | 0.438 | 0.561 |
| `tilt.gain.0` | 0.5 | 0.49 | 0.486 | 0.266 | 0.0598 | 0.0731 | 0.375 | 0.595 | 0.425 |
| `tilt.gain.1` | 0.5 | 0.5 | 0.216 | 0.377 | 0.281 | 0.165 | 0.487 | 0.226 | 0.45 |
| `divider.f_low_hz` | 0.25 | 0.12 | 0.248 | 0.0825 | 0.151 | 0.14 | 0.5 | 0.261 | 0.499 |
| `divider.f_high_hz` | 0.7 | 0.5 | 0.601 | 0.804 | 2.22 | 0.674 | 1.02 | 0.552 | 1.15 |
| `washout.tripod_hz` | 0.06 | 0.1 | 0.0346 | 0.0217 | 0.02 | 0.02 | 0.0306 | 0.0217 | 0.028 |
| `washout.hexapod_hz` | 0.25 | 0.235 | 1.41 | 0.0204 | 1.49 | 1.49 | 1.17 | 1.48 | 1.49 |
| `washout.rotational_hz` | 0.3 | 0.275 | 0.0262 | 0.0206 | 0.0244 | 0.0371 | 0.0291 | 0.0219 | 0.0201 |
| `washout.zeta` | 0.707 | 0.75 | 1.98 | 0.311 | 0.303 | 0.302 | 0.304 | 0.782 | 0.468 |
| `yaw_divider_hz` | 0.5 | 0.5 | 0.0529 | 0.725 | 0.115 | 0.419 | 0.0502 | 0.102 | 0.734 |
| `limit_brake_fraction` | 0.9 | 0.9 | 0.23 | 0.438 | 0.203 | 0.163 | 0.458 | 0.436 | 0.877 |
