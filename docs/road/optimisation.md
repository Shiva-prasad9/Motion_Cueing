# Offline optimisation of the classical washout (road)

Written 2027-01-02 by `scripts/optimise.py`; weights and bounds in `config/road/cost.yaml`, generic platform, target scale 0.5.

Cost J: perceived error relative to a platform at rest (1 = no better than rest) plus penalties for travel,
velocity and end stops (`src/mcue/optimisation/cost.py`). Correlation / peak ratio per axis; a low peak ratio
means the optimiser lowered the error by muting that motion.

**Limits:** manoeuvres are idealised and the same six are used to optimise and to report, so nothing here shows
how a set performs on a manoeuvre it has not seen. Scores are model predictions, not human ratings.

Mean J over the six manoeuvres: start 1.04, hand-tuned 0.95, optimised, shared 0.41, optimised, own 0.23.

Repeatability: two searches for the shared set with different random seeds reached J = 0.407 and 0.409 (150 and 150 generations, limit 150). The better one is used. Parameter differences between them show which values the cost barely depends on.

| Manoeuvre | Parameters | J | error / rest | PMI | PMI at rest | main axis corr / peak | second axis corr / peak | end stop % |
|---|---|---|---|---|---|---|---|---|
| single lane change | start | 1.13 | 1.12 | 1.14 | 0.96 | sway 0.16 / 0.63 | yaw 0.08 / 0.77 | 0 |
| single lane change | hand-tuned | 0.96 | 0.95 | 1.10 | 0.96 | sway 0.35 / 0.56 | yaw 0.15 / 0.77 | 0 |
| single lane change | optimised, shared | 0.25 | 0.25 | 0.59 | 0.96 | sway 0.95 / 0.69 | yaw 0.95 / 0.34 | 0 |
| single lane change | optimised, own | 0.06 | 0.05 | 0.27 | 0.96 | sway 1.00 / 0.87 | yaw 0.99 / 1.04 | 0 |
| double lane change | start | 1.15 | 1.14 | 1.60 | 1.41 | sway 0.15 / 0.66 | yaw 0.11 / 0.77 | 0 |
| double lane change | hand-tuned | 0.98 | 0.97 | 1.53 | 1.41 | sway 0.33 / 0.61 | yaw 0.18 / 0.77 | 0 |
| double lane change | optimised, shared | 0.26 | 0.25 | 0.86 | 1.41 | sway 0.95 / 0.69 | yaw 0.94 / 0.36 | 0 |
| double lane change | optimised, own | 0.09 | 0.08 | 0.46 | 1.41 | sway 0.99 / 0.79 | yaw 0.99 / 1.05 | 0 |
| slalom | start | 1.10 | 1.09 | 3.31 | 3.10 | sway 0.20 / 0.43 | yaw -0.12 / 0.65 | 0 |
| slalom | hand-tuned | 0.95 | 0.94 | 3.07 | 3.10 | sway 0.44 / 0.45 | yaw -0.01 / 0.67 | 0 |
| slalom | optimised, shared | 0.31 | 0.30 | 1.79 | 3.10 | sway 0.94 / 0.61 | yaw 0.97 / 0.32 | 0 |
| slalom | optimised, own | 0.05 | 0.03 | 0.62 | 3.10 | sway 0.99 / 0.89 | yaw 1.00 / 0.97 | 0 |
| u turn | start | 0.95 | 0.68 | 3.48 | 4.33 | sway 0.90 / 0.79 | yaw -0.24 / 0.24 | 12 |
| u turn | hand-tuned | 0.78 | 0.72 | 3.57 | 4.33 | sway 0.84 / 0.80 | yaw -0.24 / 0.25 | 2 |
| u turn | optimised, shared | 0.66 | 0.61 | 3.52 | 4.33 | sway 0.95 / 0.53 | yaw 0.45 / 0.28 | 0 |
| u turn | optimised, own | 0.49 | 0.45 | 3.00 | 4.33 | sway 0.96 / 0.82 | yaw 0.81 / 0.14 | 0 |
| chicane | start | 1.20 | 1.17 | 3.94 | 3.36 | sway 0.06 / 0.56 | yaw -0.26 / 0.47 | 0 |
| chicane | hand-tuned | 1.24 | 1.21 | 4.08 | 3.36 | sway 0.03 / 0.58 | yaw -0.24 / 0.51 | 0 |
| chicane | optimised, shared | 0.60 | 0.58 | 2.60 | 3.36 | sway 0.83 / 0.54 | yaw 0.81 / 0.38 | 0 |
| chicane | optimised, own | 0.36 | 0.31 | 1.95 | 3.36 | sway 0.97 / 0.50 | yaw 0.87 / 0.67 | 0 |
| braking | start | 0.73 | 0.42 | 1.86 | 3.17 | surge 0.75 / 0.72 | pitch 0.45 / 2.78 | 14 |
| braking | hand-tuned | 0.77 | 0.49 | 2.03 | 3.17 | surge 0.68 / 0.71 | pitch 0.46 / 2.77 | 12 |
| braking | optimised, shared | 0.35 | 0.35 | 1.79 | 3.17 | surge 0.88 / 0.60 | pitch 0.58 / 3.23 | 0 |
| braking | optimised, own | 0.32 | 0.30 | 1.61 | 3.17 | surge 0.89 / 0.65 | pitch 0.55 / 3.32 | 0 |

## Parameter values

| Parameter | range | start | hand-tuned | shared | shared, other seed | single lane change | double lane change | slalom | u turn | chicane | braking |
|---|---|---|---|---|---|---|---|---|---|---|---|
| `scale.translational.0` | 0-1 | 0.5 | 0.5 | 0.191 | 0.263 | 0.0185 | 0.625 | 0.851 | 0.131 | 0.732 | 0.283 |
| `scale.translational.1` | 0-1 | 0.5 | 0.4 | 0.655 | 0.652 | 0.365 | 0.337 | 0.55 | 0.205 | 0.294 | 0.915 |
| `scale.rotational.2` | 0-1 | 1 | 1 | 0.309 | 0.295 | 0.979 | 0.982 | 0.96 | 0.156 | 0.472 | 0.693 |
| `tilt.gain.0` | 0-0.7 | 0.5 | 0.49 | 0.363 | 0.398 | 0.638 | 0.62 | 0.179 | 0.245 | 0.121 | 0.401 |
| `tilt.gain.1` | 0-0.7 | 0.5 | 0.5 | 0.235 | 0.233 | 0.418 | 0.324 | 0.154 | 0.474 | 0.21 | 0.182 |
| `divider.f_low_hz` | 0.02-0.5 | 0.25 | 0.12 | 0.182 | 0.188 | 0.078 | 0.107 | 0.141 | 0.483 | 0.251 | 0.324 |
| `divider.f_high_hz` | 0.2-3 | 0.7 | 0.5 | 0.515 | 0.503 | 0.922 | 0.965 | 0.644 | 0.878 | 0.547 | 0.745 |
| `washout.tripod_hz` | 0.02-1 | 0.06 | 0.1 | 0.0946 | 0.0902 | 0.0342 | 0.02 | 0.0202 | 0.0299 | 0.0214 | 0.0226 |
| `washout.hexapod_hz` | 0.02-1.5 | 0.25 | 0.235 | 1.47 | 1.39 | 0.02 | 0.0201 | 1.49 | 1.45 | 1.49 | 1.5 |
| `washout.rotational_hz` | 0.02-1.5 | 0.3 | 0.275 | 0.0401 | 0.04 | 0.02 | 0.0201 | 0.0204 | 0.0248 | 0.0201 | 0.0201 |
| `washout.zeta` | 0.5-2 | 0.707 | 0.75 | 0.816 | 0.82 | 0.5 | 0.5 | 0.503 | 0.505 | 0.501 | 1.18 |
| `yaw_divider_hz` | 0.05-3 | 0.5 | 0.5 | 0.0501 | 0.0592 | 0.608 | 1.29 | 1.72 | 0.0501 | 0.13 | 0.0919 |
| `limit_brake_fraction` | 0.1-0.9 | 0.9 | 0.9 | 0.157 | 0.107 | 0.329 | 0.208 | 0.205 | 0.595 | 0.705 | 0.745 |
