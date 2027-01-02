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

## Status (2027-01-02)
- Classical washout with a live tuning UI, six road-car manoeuvres and result records.
- Vestibular model and perceived-motion score (PMI).
- Offline optimisation (`python scripts/optimise.py`): one optimised parameter set beats a platform at rest on all six
  manoeuvres, and a set per manoeuvre does better still (`docs/road/optimisation.md`). The hand-tuned set does not
  (worse than rest on both lane changes and the chicane).
- Figures per manoeuvre, hand-tuned against optimised: physical signals in `docs/road/comparison/`, perceived signals
  and PMI over time in `docs/road/perceived/` (`python scripts/plot_comparison.py`).
- Known weaknesses of the optimised single set: it mutes peaks (about a third of the yaw peak in most turns); the
  end-stop smoothing and the tilt acceleration limit are our own assumed values.
- Next: adaptive washout.

## Limits of what can be claimed
Scores are model predictions, not human ratings. Road manoeuvres are idealised kinematics. The F1 laps are
reconstructed from public low-rate telemetry (no content above about 2 Hz, no banking). The platform values in
`config/platform.generic.yaml` are placeholders, not a real product; a local `platform.local.yaml` overrides
them and is ignored by git.

## Reference
F. Ellensohn, *Urban Motion Cueing Algorithms: Trajectory Optimization for Driving Simulators*, TUM, 2019.
Additions of our own are marked *ours* in code and documents.
