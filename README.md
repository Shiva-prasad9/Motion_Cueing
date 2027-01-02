# Motion cueing

A motion cueing algorithm decides how a driving-simulator platform moves so the driver perceives something close
to the vehicle's motion, within a few tens of centimetres of travel. This repository implements cueing for a
9-degree-of-freedom platform (a tripod with x, y, yaw carrying a hexapod), a perception model to score the
result, and a browser tool to tune it.

Current focus: **road-car manoeuvres**. The same algorithms will later be tested on reconstructed F1 laps.

## Quick start
```
python -m venv .venv && source .venv/bin/activate
pip install -e . pybind11 pytest        # also needs CMake, a C++17 compiler and Eigen 3
scripts/build_cpp.sh                    # C++ core, its tests, Python module
pytest -q tests
python scripts/tune_ui.py               # then open http://127.0.0.1:8050
python scripts/run_manoeuvres.py        # figures and table in docs/road/
```

## What is here
| Path | Content |
|---|---|
| `cpp/` | Core: filters, classical washout, platform limits, vestibular model |
| `src/mcue/sources/` | Motion sources: `road/` manoeuvres, `f1/` telemetry reconstruction |
| `src/mcue/cueing/` | Configuration and running of cueing algorithms |
| `src/mcue/evaluation/` | Perception score, manoeuvre measures, records |
| `config/road/`, `config/f1/` | Settings of each vehicle profile |
| `scripts/` | Road and UI tools; `scripts/f1/` F1 data and analysis |
| `docs/architecture.md` | How the parts fit and how to extend them |
| `docs/road/results.md` | Current road-car results |
| `docs/f1/` | F1 data validation, first F1 results, design log |

## Status (paused 2027-01-02)
- Classical washout implemented, with a live tuning UI, six road-car manoeuvres and result records.
- Vestibular model and perceived-motion score implemented.
- One hand-tuned road set: `config/road/washout.tuned.yaml`, results in `docs/road/tuned/results.md`
  (starting values: `docs/road/results.md`).
- **Finding:** no single fixed parameter set tried so far suits all manoeuvres. With the hand-tuned set the lane
  changes beat a platform at rest, the slalom is level with it and the chicane is worse.
- Not yet tried in the saved set: a much lower yaw washout (about 0.03 Hz) and a yaw-rate gain near 0.5, which
  improved the scores in a sweep (chicane still worse than at rest).
- Open next steps: cost-function optimisation (to see how far one fixed set can go), then adaptive washout.

## Limits of what can be claimed
Scores are model predictions, not human ratings. Road manoeuvres are idealised kinematics. The F1 laps are
reconstructed from public low-rate telemetry (no content above about 2 Hz, no banking). The platform values in
`config/platform.generic.yaml` are placeholders, not a real product; a local `platform.local.yaml` overrides
them and is ignored by git.

## Reference
F. Ellensohn, *Urban Motion Cueing Algorithms: Trajectory Optimization for Driving Simulators*, TUM, 2019.
Additions of our own are marked *ours* in code and documents.
