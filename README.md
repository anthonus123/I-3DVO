# I-3DVO

Improved 3D velocity-obstacle collision avoidance for quadrotors — a clean
consolidation of the code behind the MSc thesis *Geometric and Learning-based
Collision Avoidance for Quadrotors* (McGill, 2021).

In the original work the avoidance law existed as three drifting copies: Matlab
for the Monte-Carlo study, Python for the flight tests, and a third pasted into
the reinforcement-learning environment. Here it is written once, in `i3dvo/`,
and every consumer calls it.

## Layout

```
i3dvo/                  the algorithm — pure numpy, no I/O, no simulator
  geometry.py           rotations, cross-product matrix, elevation/azimuth
  velocity_obstacle.py  the cone, the buffer, the imminence test  (Section 2.1)
  avoidance.py          optimal plane, conic section, escape velocity (Section 2.2)
tests/                  unit tests + regression against the 2021 flight logs
```

## Use

```python
from i3dvo import Params, escape_velocity

sol = escape_velocity(x_own, v_own, x_int, v_int, Params(rpz=1.0, d_sens=10.0))
if sol.engaged:
    command_velocity(sol.v_target)     # plus sol.phi, sol.turn_upper/lower, sol.gain
```

All vectors are NED inertial. `Solution` carries the diagnostics the flight
logger recorded, which is what makes the regression tests possible.

## Tests

```bash
pip install -e ".[dev]"
python3 -m pytest tests/ -q
```

The regression tests replay the August 2021 flight logs and require the port to
reproduce the recorded turn angles and the 400-point velocity-obstacle curve
**exactly** (1e-9). 18 of the 34 recorded runs reproduce bit-for-bit; the rest
are the runs the campaign itself annotated "no trigger", "did not engage" or
"weird". The logs live outside this repo — point `I3DVO_FLIGHT_LOGS` at them, or
the tests skip.

`tests/make_manifest.py` regenerates the manifest of reproducible runs.

## Status

Ported so far: the core avoidance law and its test suite. The MAVSDK flight
layer, the RL environment and the Monte-Carlo simulation are queued — see
`SPIKE_LOG.md`. Working rules and the thesis ground-truth facts are in
`CLAUDE.md`.
