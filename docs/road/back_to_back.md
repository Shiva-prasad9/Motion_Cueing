# Back-to-back manoeuvres (road)

Written by `scripts/back_to_back.py` with 1 s of straight driving between manoeuvres; 120 orders, braking always last. Generic platform, translation and yaw axes.

Added PMI: each manoeuvre inside the chain minus the same manoeuvre driven alone from a centred platform.
Offset: largest axis position at the moment a manoeuvre starts. End stop: share of time the worst axis is
within 5 % of its limit.

| Parameters | PMI, whole chain | PMI at rest | added PMI, mean | added PMI, worst | offset at start %, mean | offset %, worst | end stop %, mean | end stop %, worst order |
|---|---|---|---|---|---|---|---|---|
| start | 5.20 | 5.42 | +0.28 | +1.85 | 37 | 85 | 3.3 | 5.1 |
| hand-tuned | 5.09 | 5.42 | +0.30 | +1.81 | 42 | 87 | 2.6 | 2.8 |
| optimised, shared | 3.69 | 5.42 | +0.29 | +2.09 | 46 | 81 | 1.2 | 3.2 |
