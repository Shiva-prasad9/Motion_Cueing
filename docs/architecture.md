# Architecture

```
motion source  ->  MotionInput  ->  cueing algorithm  ->  platform commands  ->  evaluation
(road, F1)         (the only       (C++ core)             (tripod x,y,yaw;       (perception score,
                    interface)                             hexapod 6-DoF)          manoeuvre measures)
```

## The one rule
Cueing code reads only `MotionInput` (`src/mcue/motion_input.py`): specific force `f_x, f_y, f_z`, angular rates
`p, q, r` and speed, uniformly sampled. Body frame: x forward, y left, z up; positive pitch is nose down. It never
knows whether the record came from a generated manoeuvre or from a racing lap.

## Layers
| Layer | Where | Responsibility |
|---|---|---|
| Sources | `sources/road/manoeuvres.py` (path kinematics, assumed body roll and pitch), `sources/f1/` | Produce `MotionInput` |
| Algorithm | `cpp/include/mcue/cueing.hpp` (interface), `washout.hpp` | One `step()` per sample: input to platform pose |
| Platform | `cpp/include/mcue/platform.hpp`, `config/platform.*.yaml` | Stroke, velocity, acceleration limits |
| Profile | `config/<road or f1>/washout.yaml` | Gains, frequencies, switches, target scale |
| Evaluation | `evaluation/` | Perceived-motion score, peak ratio, time shift, correlation, records |

## Classical washout, in brief
Translation is scaled, split by frequency into tilt (slow), tripod (middle) and hexapod (fast), washed out so the
platforms return to centre, and limited. Rotation rates are washed out; yaw is split between tripod and hexapod.
Optional additions of our own: centring on the real platform state, soft scaling of large demand, a separate tilt
gain, and a braking-distance limiter.

## Reading the results
- **PMI** (perceived motion incongruence): difference between perceived car and simulator motion in multiples of
  the perception threshold, over six axes. Lower is better. Always compare with the platform at rest.
- **Target scale**: share of the car's forces the simulator is asked to reproduce. It is fixed by the profile, not
  by the gains being tuned, otherwise smaller gains would always look better. Scores at different targets cannot
  be compared.
- **Peak ratio, time shift, correlation**: how much of the signal, how late (positive = late), how similar in shape.

## Offline optimisation
`src/mcue/optimisation/` scores a whole manoeuvre with one cost (error relative to no motion, plus travel,
velocity, end-stop and jerk penalties) and searches the washout parameters globally. Weights (per manoeuvre if wanted)
and parameter bounds are in `config/road/cost.yaml`; `python scripts/optimise.py` writes the sets to
`config/road/optimised/` and the comparison to `docs/road/optimisation.md`. The parameters are constant during a
run. The online counterpart, adaptive washout, is not built yet.

## Smoothness (ours)
- **End stops:** the allowed speed towards a stop falls with the remaining stroke and the acceleration bound follows
  it with time constant `limit_smooth_s`, so braking builds up gradually. On the short-stroke hexapod this also lowers
  the top speed near centre.
- **Tilt:** besides the tilt speed (3 deg/s), its rate of change is limited (`tilt_acc_max_dps2`, 6 deg/s2, assumed,
  pending a source).
- **Jerk measure:** the simulator signal changing faster than 1.5 x the car's fastest change on that axis, with a
  floor (`evaluation/metrics.py`). A project definition, not a perception standard; used in plots and in the cost.

## Extending
- **New manoeuvre:** add a builder in `sources/road/manoeuvres.py` (a list of phases) and its parameters in
  `config/road/manoeuvres.yaml`. The UI, the records and the tests pick it up.
- **New algorithm:** implement `CueingAlgorithm` in C++, bind it in `cpp/bindings/pybind.cpp`, and add a Python run
  function beside `run_washout`. Sources and evaluation stay as they are. The UI currently drives the classical
  washout only and will need an algorithm selector.
- **New vehicle class:** add `config/<name>/washout.yaml` and a source that writes `MotionInput`.
