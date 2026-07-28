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
flight/                 PX4/MAVSDK offboard flight tests           (Chapter 3)
  intruder.py           the simulated point-mass intruder
  recorder.py           run logger, 21-column campaign format
  mission.py            the offboard scenario
  run_scenario.py       CLI
rl/                     reinforcement-learning approach            (Chapter 4)
  scenario.py           observation, action, reward, termination — no deps
  env.py                gym env gluing scenario to gym-pybullet-drones
  train.py              DQN training (now with checkpointing)
  evaluate.py           resolved-collision / goal-attainment metrics
sim/                    Monte-Carlo simulation study               (Chapter 2)
  velocity_obstacle.py  the Matlab form of the law — see below
  pid.py                velocity/attitude cascade      (Table 2.1)
  dynamics.py           kinematic and rigid-body ownship, kinematic intruder
  integrator.py         the RK4 loop, with the law and collision check inside
  scenario.py           random encounter generation    (initialization_MC.m)
  monte_carlo.py        the Table 2.2 sweep
  run_mc.py             CLI
tests/                  unit tests + regression against the 2021 flight logs
```

### Two implementations, one geometry

The avoidance law has two members that are genuinely different code: the Matlab
one that produced Chapter 2, and the Python one that flew in Chapter 3.
`i3dvo/` is the flown one, validated bit-exactly against 47 recorded runs, and
its code path carries no variant flags so that reproduction cannot rot.
`sim/velocity_obstacle.py` is the Chapter 2 one. It *imports* everything the two
share — cone, buffer, conic sampling, ellipse turn search, discriminant,
line/circle intersection — and writes out only the nine places where the Matlab
differs. They are tagged `M1` to `M9` in that file. Do not merge them behind
flags.

That shared surface is exported from `i3dvo` by name (`conic_curve`,
`turn_circle`, `ellipse_turns`, `hyperbola_bounding_lines`, `discriminant`,
`line_circle_intersection`, `dynamics_heuristic`) precisely because the sharing
is a contract: changing one of those signatures changes Chapter 2's numbers too.
Anything still underscored is flown *policy* and is deliberately not shared.

## Flying a scenario

```bash
python3 -m flight.run_scenario --intruder 13 -2 7 --dsens 15 --speed 2
```

Take off and hand over in offboard mode first; land manually afterwards. The
intruder offset is relative to the collision point, matching the 2021 run naming
(`InitPos[13 -2  7]`).

## Use

```python
from i3dvo import Params, escape_velocity

sol = escape_velocity(x_own, v_own, x_int, v_int, Params(rpz=1.0, d_sens=10.0))
if sol.engaged:
    command_velocity(sol.v_target)     # plus sol.phi, sol.turn_upper/lower, sol.gain
```

All vectors are NED inertial. `Solution` carries the diagnostics the flight
logger recorded, which is what makes the regression tests possible.

## Reproducing Table 2.2

```bash
python3 -m sim.run_mc --runs 500 --workers 8 --out results/table_2_2.json
```

`--runs` defaults to 20, so the bare command is a smoke test; the 500 of Section
2.4 has to be asked for. Results carry the seed, the machine and the date, and
each cell reports a 95% Wilson interval — `n_mc = 500` is small for rates in the
low percent, and a zero cell is not evidence of a zero rate.

Two of the nine Chapter 2 divergences are places where the archived Matlab
**cannot** be what produced the published numbers; both were found by testing
against the thesis's own quantitative claims (the 45° floor of Eq (2.32) and the
turn-angle agreement of Figure 2.10) rather than by preference. See `CLAUDE.md`.

Measured on this machine at `n_mc = 500` (`results/table_2_2.json`): every
qualitative conclusion of §2.4.1 reproduces, and the table's most distinctive
number — 250/500 collisions for the 3DVO dynamic baseline at `d_sens = 4` m —
comes out at **245/500**. Twelve of eighteen cells have a 95% interval
containing the printed value; the six that miss all lean the same way, at short
sensing, and are traced to the ownship transient rather than the algorithm.
`SPIKE_LOG.md` has the full table and the diagnosis.

## Tests

```bash
pip install -e ".[dev]"
python3 -m pytest tests/ -q
```

The regression tests replay the August 2021 flight logs and require the port to
reproduce the recorded turn angles and the 400-point velocity-obstacle curve
**exactly** (1e-9). 47 of 66 recorded runs reproduce bit-for-bit — 18 real
flights plus 29 Gazebo SITL runs; the rest are the runs the campaign itself
annotated "no trigger", "did not engage" or "weird". The logs live outside this
repo — point `I3DVO_FLIGHT_LOGS` at them (os.pathsep-separated), or the tests
skip.

`tests/make_manifest.py` regenerates the manifest of reproducible runs.

Those logs all cut an **ellipse**, so a green suite does not by itself protect the
hyperbolic and V-shaped paths — the short-sensing contribution. Before changing the
law's shared geometry, guard it with the differential fingerprint:

```bash
python3 -m tests.fingerprint before.json     # ... refactor ...
python3 -m tests.fingerprint after.json
python3 -m tests.fingerprint --compare before.json after.json
```

It records 13,500 solver results across all three conic branches and requires them
to be **exactly** equal, not merely close.

## Status

All four stages are ported: the core avoidance law (`i3dvo/`), the MAVSDK flight
layer (`flight/`), the RL problem (`rl/`) and the Chapter 2 Monte Carlo (`sim/`)
— 191 tests. Working rules, the thesis ground-truth facts, and the catalogue of
divergences between the archived code and the thesis text are in `CLAUDE.md`;
what has and has not been reproduced is in `SPIKE_LOG.md`.

Not yet executed: `flight/mission.py` (needs a vehicle or SITL) and `rl/env.py`
(needs PyBullet and stable-baselines3, neither installed here). Both are
restructurings of code that ran in 2021, not newly validated software. Their
dependency-free logic — the intruder model, the log format, and the whole RL
problem definition — is covered by tests.
