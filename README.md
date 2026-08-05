# I-3DVO

Improved 3D velocity-obstacle collision avoidance for quadrotors — the code
behind the MSc thesis *Geometric and Learning-based Collision Avoidance for
Quadrotors* (Anthony Maalouly, McGill Mechanical Engineering, 2021),
consolidated into one repository.

In the original work the avoidance law existed as **three drifting copies**:
Matlab for the Chapter 2 Monte-Carlo study, hand-written Python for the Chapter 3
flight tests, and a third pasted into the Chapter 4 reinforcement-learning
environment. Here the shared geometry is written once, in `i3dvo/`.

```python
from i3dvo import Params, escape_velocity

sol = escape_velocity(x_own, v_own, x_int, v_int, Params(rpz=1.0, d_sens=10.0))
if sol.engaged:
    command_velocity(sol.v_target)
```

All vectors are NED inertial. `Solution` also carries `phi`, `conic`,
`turn_upper`/`turn_lower`, `gain` and `degenerate` — the diagnostics the 2021
flight logger recorded, which is what makes the regression tests possible.

## Layout

```
i3dvo/                  the algorithm — pure numpy, no I/O, no simulator
  geometry.py           Rx, cross-product matrix, elevation/azimuth
  velocity_obstacle.py  cone, intruder buffer, imminence test    (Section 2.1)
  avoidance.py          optimal plane, conic section, escape velocity (2.2)
flight/                 PX4/MAVSDK offboard flight tests          (Chapter 3)
  intruder.py           virtual point-mass intruder
  recorder.py           run logger, 21-column campaign format
  mission.py            the offboard scenario
  run_scenario.py       CLI
rl/                     reinforcement-learning approach           (Chapter 4)
  scenario.py           observation, action, reward, termination — no deps
  env.py                gym env gluing scenario to gym-pybullet-drones
  train.py              DQN training (with checkpointing)
  evaluate.py           resolved-collision / goal-attainment metrics
sim/                    Monte-Carlo simulation study              (Chapter 2)
  velocity_obstacle.py  the Matlab form of the law — see below
  pid.py                velocity/attitude cascade                 (Table 2.1)
  dynamics.py           kinematic and rigid-body ownship
  integrator.py         RK4 loop, with the law and collision check inside
  scenario.py           random encounter generation
  monte_carlo.py        the Table 2.2 sweep
  run_mc.py             CLI
aas/                    bridge to the aerial-autonomy-stack simulator
  geodesy.py            WGS84 geodetic to local NED
  tracks.py             SwarmObs track picture to intruder state
  scenario.py           preconditions, regime guard, re-plan gate
ros2/                   the ROS 2 side of that bridge — see ros2/README.md
  i3dvo_avoidance/      the node (a thin shell over aas/)
  missions/             ownship + intruder behaviour-tree missions
  install_overlay.sh    copies the overlay into the AAS workspace
paper/                  the preprint — see paper/README.md
  preprint.tex          the write-up; figures are generated, never drawn
  figure_data.py        re-runs the projection arms, keeping per-run detail
  make_figures.py       draws figures/proj_*.pdf from that data
tests/                  regression against the 2021 flight logs
  fingerprint.py        refactor guard for the short-sensing paths (see Tests)
```

Read `CLAUDE.md` before changing anything: it holds the thesis ground-truth
numbers, the reproduction config for all three chapters, and the catalogue of
divergences. `SPIKE_LOG.md` is the running record of what has and has not been
reproduced, with dates and measurements.

## Two implementations, one geometry

The law has two members that are genuinely different code, and they are kept
apart on purpose:

| | `i3dvo/avoidance.py` | `sim/velocity_obstacle.py` |
|---|---|---|
| reproduces | what **flew**, Aug 2021 | what produced **Table 2.2** |
| validated by | 47 recorded runs, bit-exact | the thesis's printed properties |
| variant flags | none, deliberately | — |

`sim/` **imports** everything the two share and copies nothing. That shared
surface is public and named — `conic_curve`, `turn_circle`, `ellipse_turns`,
`hyperbola_bounding_lines`, `discriminant`, `line_circle_intersection`,
`dynamics_heuristic` — precisely because the sharing is a contract: changing one
of those signatures changes Chapter 2's numbers too. Anything underscored is
flown *policy* and is not shared.

**Do not merge the two behind flags.** That was considered and rejected: it puts
the Chapter 2 path inside the module whose golden reproduction is this repo's
strongest claim. The nine places they differ are tagged `M1`–`M9` in `sim/`.

### Where the code disagrees with the thesis

Fifteen divergences (`D1`–`D15`) are catalogued in `CLAUDE.md` and tagged at the
point of use. The port reproduces *what flew*, because that is what the 25/27
flight-test results validate — with one deliberate exception, **D14**, a bug
that returned an all-`NaN` velocity with `engaged=True`; the flight layer would
have commanded it. That one is fixed, and the fix is flagged on the `Solution`.

Two of the `M`-divergences are places where the archived Matlab **cannot** be
what produced the published numbers, established against the thesis's own
quantitative claims rather than by preference (the 45° floor of Eq (2.32) and
the turn-angle agreement of Figure 2.10).

## Reproducing Table 2.2

```bash
python3 -m sim.run_mc --runs 500 --workers 8 --out results/table_2_2.json
```

`--runs` defaults to 20, so the bare command is a smoke test; the 500 of Section
2.4 has to be asked for. Output carries the seed, machine and date, and each
cell reports a 95% Wilson interval — `n_mc = 500` is small for rates in the low
percent, and a zero cell is not evidence of a zero rate.

Collisions per 500, **measured on this machine** (2026-07-27, seed 20260727,
Python 3.10.12 / numpy 2.2.6, `results/table_2_2.json`) against what the thesis
**prints**. The two are never blurred:

| `d_sens` | 3DVO-Kin-Own | 3DVO-Dyn-Own | I-3DVO-Dyn-Own |
|---|---|---|---|
| 10 m | 0 / 0 ✓ | 0 / 0 ✓ | 0 / 0 ✓ |
| 8 m | 0 / 0 ✓ | 0 / 0 ✓ | 0 / 0 ✓ |
| 6 m | 0 / 0 ✓ | **4** / 0 | 0 / 0 ✓ |
| 4 m | 0 / 0 ✓ | **245** / 250 ✓ | **11** / 0 |
| 3 m | 0 / 0 ✓ | **493** / 343 | **70** / 0 |
| 2 m | **26** / 10 | 500 / 500 ✓ | **500** / 9 |

Every qualitative conclusion of §2.4.1 reproduces, and the table's most
distinctive number — 250/500 for the dynamic baseline at 4 m — comes out at
**245**. Twelve of eighteen cells have an interval containing the printed value.
The six that miss all lean the same way and only at short sensing, which points
at one cause rather than six: this ownship's transient is slower than the
original's. `SPIKE_LOG.md` has the diagnosis and what bounds it from both sides.

## Flying a scenario

```bash
python3 -m flight.run_scenario --intruder 13 -2 7 --dsens 15 --speed 2
```

Take off and hand over in offboard mode first; land manually afterwards. The
intruder offset is relative to the collision point, matching the 2021 run naming
(`InitPos[13 -2  7]`).

That path needs a real vehicle. For a simulator, `aas/` and `ros2/` run the same
law inside the [aerial-autonomy-stack](https://github.com/JacopoPan/aerial-autonomy-stack)
(PX4 SITL + Gazebo), pinned as a submodule and attached **without patching it** —
see `ros2/README.md` for how, and for the two caveats that matter (the D8/D12
regime guard, and `/tracks` at 1 Hz).

## Tests

```bash
pip install -e ".[dev]"
python3 -m pytest tests/ -q          # 222 tests
```

The regression tests replay the August 2021 logs and require the port to
reproduce the recorded turn angles **and** the 400-point velocity-obstacle curve
exactly (1e-9). **47 of 66 recorded runs reproduce bit-for-bit** — 18 real
flights plus 29 Gazebo SITL runs; the other 19 are exactly the runs the campaign
itself annotated "no trigger", "did not engage" or "weird". The logs live
outside this repo; point `I3DVO_FLIGHT_LOGS` at them (os.pathsep-separated) if
they are not at their default location, or those tests skip.

`tests/make_manifest.py` regenerates the manifest of reproducible runs.

### Before you refactor the shared geometry

Every one of those 47 golden runs cuts an **ellipse**. The hyperbolic and
V-shaped paths — the thesis's entire short-sensing contribution — have no
value-level coverage, so **a green suite does not mean a refactor left them
alone.** Guard the change with the differential fingerprint:

```bash
python3 -m tests.fingerprint before.json     # ... refactor ...
python3 -m tests.fingerprint after.json
python3 -m tests.fingerprint --compare before.json after.json
```

It records 13,500 solver results across all three conic branches plus nine
Monte-Carlo cells and requires them to be **exactly** equal, not merely close.
`tests/test_hygiene.py` keeps the tool itself honest and runs `pyflakes` over
every tracked module.

## Conventions

- **No `try`/`except` anywhere** — explicit result and `None` checks instead;
  genuinely exceptional cases are allowed to raise. Enforced by a test.
- Quote the thesis's numbers as *the thesis's* and regenerated numbers as
  *measured, with date and machine*. Never blur the two.
- Don't modify `../TonySimulinkCode/` or `../gym-pybullet-drones2/` — they are
  the historical record and the reproduction baseline.

## Status

All four stages are ported: the core law (`i3dvo/`), the MAVSDK flight layer
(`flight/`), the RL problem (`rl/`) and the Chapter 2 Monte Carlo (`sim/`).

A fifth stage, `aas/` + `ros2/`, carries the law into the aerial-autonomy-stack
simulator.

`paper/preprint.pdf` (13 pp) writes up the law, the reproduction and one
proposed improvement — a dynamics-aware overturn that replaces Eq (2.32)'s
constant with a forward projection through a measured settling time. **That
improvement is measured but not scored**: no acceptance criterion preceded the
harness, so it is a candidate for pre-registration rather than a result. The
multi-intruder extension that used to live here was removed on 2026-08-05 and is
recoverable at tag `pre-cleanup-2026-08-05`.

**Not yet executed:** `flight/mission.py` (needs a vehicle or SITL),
`rl/env.py` (needs PyBullet and stable-baselines3), and the `ros2/` node (needs
the AAS docker images built). All are restructurings of
code that ran in 2021, not newly validated software — anything beyond a SITL run
before the next real flight would be reckless. Their dependency-free logic (the
intruder model, the log format, the whole RL problem definition) is covered by
tests.
