# SPIKE_LOG — I-3DVO (thesis improvement)

Cross-session handoff log. **Read this first at session start.** End every working session
by updating `## Status` + `## Next` and appending a `## Session YYYY-MM-DD` block
(Did / Why / Verified / Next). Working rules: `CLAUDE.md`.

---

## Status

- **`t_settle` IS NOW DERIVED, NOT TABULATED — AND THE SWAP DOES NOT MOVE THE
  METHOD (2026-08-05g, exploratory).** `sim/settling_model.py`,
  `results/chapter2/SETTLING_MODEL.md`, `results/chapter2/seam_settling.py`,
  `tests/test_settling_model.py`. Answering "can the step response be obtained
  online instead of from a discretised table". Two routes, both derived from
  `(m, J, g, the six gains, sat)` with **nothing fitted to the measured grid**:
  - **Closed-form poles, exact.** The cascade linearises by hand into a cubic
    per horizontal axis (dominant root **−0.9959 /s**), a first-order vertical
    axis (**−4.6667 /s**, its output being a *force* added to the collective),
    and a decoupled yaw pair (**−0.375 ± 1.536j**). Every pole in a numerical
    linearisation of the full discrete 21-state closed loop is accounted for.
    Small-signal settling is `t = ln(C·|Δv|/tol)/|λ₁|` with `C = 1.4126` from
    the Vandermonde residue — matches the grid to **−0.015 s**, costs 44 µs.
  - **Its regime excludes the law.** The velocity loops clamp their *own*
    outputs, so saturation starts per axis at `sat/kpv = 0.4286` m/s, which
    `Δv_x = cos(turn) − 1` passes at a turn of **55.1°** — and the law's
    commanded turns have a p10 of 56.5–63.3° everywhere. **>90 % of its own
    escapes are saturated**; a hand-spliced saturated phase drifts +1.0 to
    +1.5 s, so `small_signal_settle` returns `None` there rather than a bound.
  - **A five-state reduced model covers everything**: same `sim.pid.PID`
    objects (imported, never re-implemented), every clamp, the one-step cascade
    lag, the tilt/thrust coupling. Reproduces all 234 measured cells at
    **RMS 0.020 s, 225/234 within 0.05 s, worst 0.175 s**. Costs 39.8 ms in
    Python at a 6 s horizon — 1670× the lookup, and the honest cost of the
    trade.
  - **Seam test, `projected_floor`, `n = 200`, identical population.** The table
    arm reproduces `PROJECTED.md` cell for cell. **At `d_sens = 10 m`, where the
    29.6°-less-turn claim lives, the two are indistinguishable** — 0/200 both,
    survivor p5 identical to four decimals, saturation flags 200/200, median
    turn 60.5° both. At 3 m and 4 m the model **saturates less** (0.915 → 0.780,
    0.595 → 0.565) because it resolves fast large-turn cells the 5°/15° grid
    smears; collisions stay 0/200 but it moved in the **less-conservative**
    direction and `n = 200` cannot detect a change of that size.
  - **The payoff is validity, not speed.** A lookup is 23.8 µs; nothing needs to
    be faster. The table is undefined at `k > 1` (204/500 at `d_sens = 2 m`) and
    at any cruise speed other than 1 m/s; the model is not.
  - **`experiment_projected.py` is untouched** — item **0---** pre-registers the
    projection with the table it was measured with, and an unscored substitution
    must not drift inside the thing being scored. Sequencing is the owner's call.
  - **Two by-products.** The grid is knife-edge in exactly the cells the closed
    form misses: at tolerance 0.09 four of 234 cells move >0.5 s, all of them
    fast large-turn cells — including `90/+90`, **0.595 s → 1.435 s**, which is
    the cell `T_SETTLE_HEURISTIC.md` §3's ridge sentence opens on. That finding
    was already negative, so nothing downstream changes, but the 0.595 s must
    not be quoted as a vehicle property. And `lag_margin`'s 0.43 s is neither
    time constant: horizontal is **1.004 s**, vertical **0.214 s**.
- **THE REPO WAS CLEANED AND THE PREPRINT WRITTEN (2026-08-05f, owner's
  instruction).** Branch **`cleanup-and-preprint`**; `main` is untouched and the
  pre-cleanup tree is tagged **`pre-cleanup-2026-08-05`**. Removed: `multi/`,
  `results/multi/`, `paper/multi_intruder.*`, `paper/projected.*`,
  `paper/DIRECTIONS.md`, eleven multi figures and seven test files. Kept: the
  four thesis ports, the reproduction, the AAS/SITL path (the owner named it as
  the next step), and the settling-time line. The four findings from `multi/`
  that must not be re-derived are preserved in `CLAUDE.md` rather than in code.
  **`paper/preprint.pdf`, 13 pp, 7 figures** — the velocity obstacle, the three
  contributions, the settling time defined and measured, the forward projection
  derived as a fixed point with a worked example, the results, and explicit
  limitations and future work. Every figure is generated from
  `paper/figures/run_data.json` by `paper/make_figures.py`.
  The regenerated per-run data reproduces `projected_n200.json` **cell for
  cell**. The claim is **still unscored** — item **0---** is unchanged.
- **Repo holds `i3dvo/` + `flight/` + `rl/` + `sim/` + `aas/` + `ros2/`**,
  `pyproject.toml`, the thesis PDF, `CLAUDE.md` and this log. **All four
  thesis stages are ported**, plus a fifth bridging them to a simulator.
- **THE FORWARD PROJECTION BEATS BOTH BLIND RULES ON TURN AT EQUAL SAFETY, AND
  IT IS NOT SCORED (2026-08-05, exploratory).** `results/chapter2/PROJECTED.md`,
  `sim/experiment_projected.py`, `n = 200` paired. Advance both aircraft by
  `t_settle(turn, phi)` on their current courses and ask what the cone demands
  *there*; one fixed point, median 1 iteration, no scan over angles. Result:
  **0 collisions in all four cells** against Eq (2.32)'s 0/0/1/27, and it
  matches `always90`'s zero at **29.6 degrees less turn at 10 m** — where it
  adds nothing at all, correctly. It preserves minimum turn where the dynamics
  do not threaten it, which is what the `w` retune abandons uniformly.
  **Not evidence for itself**: no criterion preceded the harness and the rule's
  form was corrected twice against this population. It needs a pre-registration
  and a disjoint scoring run — `## Next` item **0---**.
  Two caveats that must survive into any write-up: the projection **supplements**
  Eq (2.32) rather than replacing it (the unfloored arm collides 3/8/9/11), and
  `eps` remains an achieved-miss margin, so the dynamics story explains the
  *increment*, never the base.
- **PRIOR ART FOUND IN THE VO LINE ITSELF, AND ONE REAL COVERAGE GAP OPENED
  (2026-08-05, reading only — no measurement).** Two Shiller papers are prior art
  `paper/` must cite and position against; neither threatens the thesis. Full
  reading in the session block below. The consequence that outranks them:
  **every intruder in this repo flies a straight line at constant velocity** —
  `sim/`, `scenario.py`, `stream.py`, `mission.py`, the 27 flights of 2021 and
  every AAS run. Verified by reading all four constructions; `stream.py`'s own
  docstring says each intruder is launched on a collision course and "thereafter
  it never reacts". So the repo has **zero coverage of a manoeuvring intruder**,
  which is exactly what the NLVO/NAO line generalises. That is the one place
  this work is genuinely behind theirs on substance rather than on domain, and
  it must not be softened in any write-up. `## Next` item **0+**.
- **THE DIRECTIONS HAVE BEEN RUN, AND THREE OF THEM ARE DEAD BY THEIR OWN
  PRE-REGISTERED TESTS (2026-08-02).** `paper/DIRECTIONS.md` held five candidate
  directions, each with the experiment that would refute it and the reading of
  that experiment fixed before it returned. Four experiments later:

  - **Direction B is dead at `N = 1`** (`results/chapter2/LAG_MARGIN.md`). The
    discriminating cell is flat at zero in every arm, so by the rule fixed in
    advance there is **no evidence for scaling**; `const 0.75 m` matches or
    beats the best lag arm everywhere; and at `d_sens = 4 m` seven of the eight
    margin arms are *worse* than no margin and the eighth ties. Mechanism, and it was not on the section's list of
    ways to die: a margin widens `α_vo`, pushing the conic hyperbolic and
    handing the encounter to Eq (2.30) — 0 firings at 3 m in the baseline
    against 113 with `τ = 0.50`.
  - **Direction B is dead at `N > 1` too, and so is the hypothesis that replaced
    it** (`results/multi/MARGIN_RATE.md`). Both kill conditions of
    `MARGIN_CRITERION.md` §A fired, including the one guarding this session's
    own amendment.
  - **Direction A is dead** (`results/multi/EXACT.md`). Optimality passes — a
    65536-point lattice never beats it, at any `N` — but it buys **0.02–0.08°**,
    not the prototype's claimed 1.10°, and it runs **9.6–25× slower**.
  - **Direction A's novelty question is settled in its favour and it does not
    matter**: `ClearPath` does not admit a fixed-speed constraint (verified
    against the full text), so the claim was available; it is the measurements
    that removed it.

- **THE SURVIVING RESULT: THE MARGIN AND THE RE-PLANNING RATE ARE COMPLEMENTS
  (2026-08-02).** Rigid-body ownship, converging traffic, `n = 80`:
  **no margin at 20 Hz collides 80/80; `margin = 0.5` commit-once collides
  80/80; both together collide 1/80** (and 0/80 at 4 Hz). Neither is sufficient.
  This **corrects a row of `paper/README.md`**: `experiment_dynamic_ownship`'s
  0/480 was being read as re-planning absorbing the vehicle's lag, but it runs
  at the default `margin = 0.5` — the margin was doing the work and the
  re-planning was taking the credit. A manoeuvre-scaled margin is worse than a
  constant on every axis measured, and the speed ladder repairs what the margin
  costs (feasible set emptied in 19/80 runs → 1/80, collisions 7 → 1).
- **A planning margin is derived from velocity lag, and it is inert until asked
  for (2026-08-01d).** A velocity obstacle assumes the ownship *is* flying the
  escape velocity; it is flying *toward* it. For a first-order lag the whole
  first-order effect on the flown path is one bounded backward offset, so the
  reachability constraint is not a set intersection but a margin with a closed
  form, `μ = τ‖Δv‖` — larger exactly when the manoeuvre is larger, which couples
  it to the minimum-turn objective. `sim/lag_margin.py`, verified against a
  stepped integration rather than against itself. **Chapter 2's cascade measures
  `τ = 0.43 s` to 1/e** — the repo's earlier "~1 s" was a *settling time*, not a
  time constant — putting `μ` at ~0.5 m against `rpz = 1 m`, which is the scale
  of the dynamic column's collapse the thesis reports but never names.
  `lag_tau` and `plan_margin` default to 0 and the law is then **bit-identical**,
  so no reproduced table can move unless a caller asks.
- **`multi/` is an extension, not a port** — it has no thesis counterpart and is the only
  part of this repo that is not validated against something recorded. Its `N = 1` case is
  checked against `i3dvo`; everything at `N > 1` is simulation only. `paper/README.md` lists
  each claim against its evidence, and `paper/multi_intruder.pdf` (**24 pp**) is the write-up.
- **THE PARENT METHOD ALREADY DID MULTI-INTRUDER (2026-08-01).** Jenie et al. 2016,
  the thesis's reference [27], handles several intruders in 3D, non-cooperatively,
  speed-preserving and minimum-turn, over a union of cones. The capability was **lost**
  when the thesis replaced the twelve-plane search with its closed-form optimal plane.
  `multi/` **restores** it rather than supplying it, and measurement says searching the
  whole sphere buys **very little** over twelve planes (no case in 400 at `N <= 8`).
  Do not let a future revision reintroduce a first-of-its-kind claim here.
- **Neutral mission traffic is a third construction (2026-08-01), and it qualifies the
  re-planning claim.** Commit-once breaches 79 % of converging `N = 2` encounters but
  23.5 % of neutral-mission ones. Both numbers stand; neither replaces the other.
  Six scenario families, 1200 encounters, **zero collisions**, largest turn 25.8°.
- **The thesis's speed increase now generalises to N intruders** (a ladder of spheres):
  empty feasible set 73.25 % → 0.50 % at `N = 32`. It **never fires** in closed loop at
  `d_sens = 10 m`, and removes 22 collisions in 80 runs at 3.5 m — which is the
  short-sensing regime the kinematic ownship cannot speak for.
- **Subject:** Anthony Maalouly, *Geometric and Learning-based Collision Avoidance for
  Quadrotors*, MSc, McGill Mechanical Engineering, submitted 2021-12-15 (PDF compiled
  2022-03-30), 104 pages. Supervisors Inna Sharf, Iraj Mantegh. Chapter 2 = ICUAS 2021 [44].
- **Thesis content is fully mapped** into `CLAUDE.md` — the three I-3DVO contributions, the
  two corrections to Jenie [27], Tables 2.2 / 3.4, the RL ratios, the full reproduction
  config for all three chapters, and the defect backlog. Read that before the PDF.
- **All original artifacts survive on this box, outside this repo** (inventory + traps in
  `CLAUDE.md`): Ch 2 Matlab in `../TonySimulinkCode/`, Ch 3 flight code and raw Aug 2021
  flight logs in `../TonySimulinkCode/Linux_Testing/`, Ch 4 RL and trained weights in
  `../gym-pybullet-drones2/`. **This makes the work a port-and-extend, not a rewrite.**
- **DIRECTION RESOLVED (owner, 2026-07-27):** consolidate the code from
  `../TonySimulinkCode/` and `../gym-pybullet-drones2/` into THIS repo, cleaned up,
  essentials only, no fluff. The MAVSDK flight implementation was named specifically.
  Not a manuscript revision.
- **STAGE 1 DONE — `i3dvo/` core + test suite, 55 tests green.** The avoidance law existed
  as **three drifting copies** (Matlab `velocity_obstacle.m`, flight
  `main_virtual_intruder2.py`, and again inside `VelocityAviary.py:661+`). It is now written
  once in `i3dvo/` (`geometry.py`, `velocity_obstacle.py`, `avoidance.py`) with no I/O, no
  asyncio and no simulator dependency, so all three consumers can call it.
- **The port is validated bit-exactly against recorded data**, not eyeballed: **47 of 66**
  runs — 18 real Aug-2021 flights and 29 Gazebo SITL runs — reproduce the logged
  `[turn_upper, turn_lower, phi]` **and** all 400 velocity-obstacle curve samples to 1e-9.
  The 19 that don't are exactly the runs the campaign annotated "no trigger" / "did not
  engage" / "no data" / "weird". `tests/golden_manifest.json` records the mapping.
- **Fourteen divergences between the flown code and the thesis text are catalogued** in
  `CLAUDE.md` (D1-D14) and tagged in the source. The port reproduces *what flew* — with one
  deliberate exception, **D14, a NaN-command bug that is fixed rather than reproduced**.
- Python env: system `python3` 3.10.12 with `--user` numpy 2.2.6 + pytest 9.1.1.
  `python3 -m venv` does **not** work on this box (`python3-venv` is not installed).
- **STAGE 2 DONE — `flight/`, 63 tests green.** The 865-line `main_virtual_intruder2.py`
  is now four small modules: `intruder.py` (virtual point-mass intruder), `recorder.py`
  (the 21-column campaign log format, preserved exactly so old and new runs stay
  comparable), `mission.py` (MAVSDK offboard scenario, calling `i3dvo`), `run_scenario.py`
  (CLI). The 400-line inline copy of the algorithm is gone. **Zero try/except in the repo**
  — offboard engagement is confirmed with `is_active()` instead of catching `OffboardError`.
  **Not run against a vehicle or SITL.**
- **STAGE 3 DONE — `rl/`, 85 tests green.** The 1053-line modified `VelocityAviary.py` is
  replaced by `scenario.py` (the whole problem definition — observation, action, reward,
  termination — dependency-free and unit-tested), a thin `env.py` subclassing *upstream*
  `VelocityAviary` instead of vendoring a fork, plus `train.py` and `evaluate.py`.
  **Not run — pybullet / stable-baselines3 / gym are not installed on this box.**
- **STAGE 4 DONE — `sim/`, 191 tests green.** The Chapter 2 Matlab Monte Carlo is ported:
  `velocity_obstacle.py` (the *Matlab* form of the law), `pid.py`, `dynamics.py`,
  `integrator.py`, `scenario.py`, `monte_carlo.py`, `run_mc.py`. **It is a second
  implementation of the law, deliberately** — the Matlab predates the flight code and
  differs from it in nine tagged places — but it *imports* the shared geometry from
  `i3dvo` rather than copying it, and the flight path stays unconditioned so its 47-run
  bit-exact reproduction cannot rot.
- **The archived Matlab is not what produced Table 2.2**, established quantitatively in
  two places (M4, M7) against the thesis's own numeric claims. Same pattern as the
  flight code's buffer constant. Details in `CLAUDE.md`.
- **Table 2.2 regenerated on this machine at `n_mc = 500`** (2026-07-27, 776 s, 8 cores;
  `results/table_2_2.json`). **Every qualitative conclusion of §2.4.1 reproduces**, and
  the table's most distinctive number reproduces quantitatively: 3DVO-Dyn-Own at
  `d_sens = 4` m gives **245/500 against the thesis's 250**. **12 of 18 cells** have a 95%
  Wilson interval containing the printed value. The six that don't all lean the same way —
  more collisions than printed, only at short sensing — which points at one cause, not
  six: **this ownship's transient is slower than the original's.** Measured table and
  diagnosis in the 2026-07-27f session block.

- **Code-quality pass done (2026-07-28), numerically inert.** The shared geometry
  is now a named public contract instead of six underscore imports reaching across
  packages; the duplicated line/circle algebra is written once; dead code is gone.
  Verified bit-identical on a 13,500-record fingerprint spanning all three conic
  branches (`tests/fingerprint.py`, kept as a repo tool — the golden logs cover only
  the ELLIPSE branch, so pytest alone cannot guard the short-sensing paths). Three
  docstrings that cited the thesis **wrongly** were corrected, and the handling of the
  two corrections to Jenie [27] is now measured rather than asserted — see the
  2026-07-28 session block.

- **STAGE 5 DONE — `aas/` + `ros2/`, 222 tests green. The repo now has a simulator.**
  Jacopo Panerati's **aerial-autonomy-stack** (PX4/ArduPilot SITL + Gazebo + ROS 2,
  co-authored with **Iraj Mantegh**, the thesis's own co-supervisor) is pinned as a
  submodule at `third_party/aerial-autonomy-stack` (`114d5275`, 2026-07-28) and the
  Chapter 3 law is attached to it **without patching it** — no fork, no C++ port, one
  copy of the algorithm. `aas/` is ROS-free numpy and unit-tested here; the ROS 2 node
  is a thin shell. **Written, not run against SITL** — the docker images have not been
  built on this box. Details and caveats in `ros2/README.md`.

- **CHAPTER 2 FULLY TESTED (2026-07-31): 14 of 18 cells reproduce Table 2.2,
  and no configuration reproduces all eighteen.** Five configurations at
  `n_mc = 500`, against an acceptance rule committed *before* the sweep
  (`results/chapter2/CRITERION.md`). The earlier "12 of 18" was too
  pessimistic — it put a Wilson interval on the measured side only, when the
  thesis's counts are 500-sample draws too. Four results: the port has **not
  drifted** (today's table is identical cell-for-cell to 2026-07-27); **D15 is
  confirmed at n = 500 and is an order of magnitude larger than the algorithm
  difference** (Table 2.1's ±10 for both columns takes I-3DVO@4 m from 11/500 to
  140/500); **I-3DVO@2 m is unreachable, not mis-tuned** (kinematic ownship
  clears 0/200, no dynamic setting beats 14.5 % against a printed 1.8 %); and
  **the two columns want opposite re-plan settings**, which is why no single
  configuration works. Full write-up: `results/chapter2/README.md`.

- **TABLE 3.4 AUDITED AGAINST THE RAW LOGS (2026-07-31), and it holds.** The
  Aug-17 directories are named `InitPos[x_i]` and `x_i` is Table 3.4's own
  column, so every row maps to a directory with no inference. **18 of 19 rows
  agree to ≤ 0.05 m** (23c is the exception: 0.419 measured, 0.47 printed), and
  the falsifiable check passes — exactly two measured minima fall below `r_pz`,
  and they are 16a and 23c, the two §3.3.1 names. **§3.3.3's explanation of
  failure 16a is confirmed exactly**: VO centroid offset −0.397 m for 16a and
  +0.144 m for 16b against the −0.4 and 0.14 the thesis quotes. Chapter 3's
  figures are regenerated in `results/flight_figures/`, with three discrepancies
  found (a transposed `φ` pair, a sign error in row 14's `x_i`, and a successful
  flight in no row of the table). Also settled: **the Gazebo IRIS runs are the
  `Sim d_min` column**, which `CLAUDE.md` had listed as open.

- **STAGE 5 — THE LAW HAS FLOWN IN SITL (2026-07-31). First executable
  Chapter 3 path on this box.** Three encounters in AAS (PX4 **v1.17.0** +
  Gazebo, two x500 quads); two resolved a genuine protected-zone breach:

  | run | staged from | conic | turn | unavoided | flown |
  |---|---|---|---|---|---|
  | 1 | hand-repositioned intruder | ellipse | 49.6° | 0.57 m | **4.16 m** |
  | 2 | committed missions | *never engaged* | — | 1.86 m | 1.86 m |
  | 3 | committed missions | ellipse | 55.0° | 0.66 m | **4.25 m** |

  Speed preserved at `k = 1` (2.003 / 2.002 m/s), escape upward (D2), turn above
  Eq (2.32)'s 45° floor, on the **ellipse** branch the 47 golden logs validate.
  Raw logs, the measurement tool and the caveats: `results/aas/README.md`.
  **This is not Table 3.4 and must never be written up as one** — see the scope
  limit below, which is unchanged.

- **STAGE 5 — THE SITL RUNS ARE SCRIPTED NOW, AND SCORED AGAINST A CRITERION
  FIXED FIRST (2026-08-01).** `ros2/sitl_encounter.py` flies one scenario end to
  end with nothing done by hand and tears the stack down on every exit path;
  `results/aas/SITL_CRITERION.md` was committed **before the harness existed**;
  `aas/criterion.py` applies it mechanically and `tests/test_sitl.py` re-derives
  every committed verdict offline, from the CSVs and the node log rather than
  from `verdict.json`. Three scenarios (`results/aas/sitl/README.md`):

  | scenario | outcome | bearing | conic | turn | k | flown | unavoided |
  |---|---|---|---|---|---|---|---|
  | `baseline` | **PASS** | 37.4° | ellipse | 53.2° | 1 | 4.531 m | 0.774 m |
  | `hyperbola` | **PASS** — *1 flight, repeat VOIDed* | 0.4° | **hyperbola** | 54.0° | 1 | 3.334 m | 0.401 m |
  | `gate_3axis` | **VOID** (V2) | 37.9° | ellipse | 47.7° | 1 | 4.732 m | 1.367 m |

  **The hyperbolic branch has now been flown — it had no coverage anywhere.**
  All 47 golden logs cut an ellipse and the 2021 campaign never flew the
  geometry. Two things about it are new: the escape is a **lateral turn, not a
  climb** (down-component −0.007 m/s against the ellipse's −1.58; a repeat run
  gave −0.026, so this part replicates), and `k = 1`, because this encounter
  reaches the branch through its *approach bearing* rather than through short
  sensing — so Eq (2.30)'s speed increase is **still unflown**.
  **The hyperbolic selection itself has been observed exactly once.** The
  repeat VOIDed on V2: the intruder settled 1.6 m *above* the ownship
  (elevation +9.16° against the passing run's −2.70°), so the pair missed by
  1.699 m, it was not a collision course, and it cut an ellipse. Write "once".

  **`## Next` item 2 is answered, and not as predicted.** The faithful
  three-axis re-plan gate did *not* block the law: the gate error at detection
  was 0.015 m/s and it engaged normally. What it cost was the geometry — pure
  velocity control on z drifted the ownship **+0.555 m in 5 s** against
  `baseline`'s +0.025 m, opening the elevation from −3.56° to −8.31° and the
  counterfactual past `rpz`, so there was nothing left to avoid. The altitude
  hold is worth keeping, for a different reason than 2026-07-31 gave.

  Three VOID/superseded runs are kept in `results/aas/sitl/superseded/` with
  their mechanisms written out. **The criterion was never touched.**

- **STAGE 5 — ALL THREE AAS IMAGES ARE BUILT ON THIS BOX (2026-07-30).**
  `aircraft-image` 15.9 GB, `simulation-image` 22.8 GB, `ground-image` 9.33 GB;
  **30.6 GB total** with shared layers, build cache pruned, 24 GB free after.
  Built from the pinned submodule tree (`114d5275`), not pulled from ghcr — ghcr
  rebuilds weekly from `main` and that would be unrecorded drift.
  **Still not run against SITL.** Two host prerequisites remain, both needing the
  owner's password: `nvidia-container-toolkit` is not installed (so
  `docker run --gpus all` fails, and `sim_run.sh` passes `--gpus all` unconditionally
  on all three containers), and `nouveau` is bound to the GPU so the NVIDIA driver
  cannot load. See the 2026-07-30 session block.

- **CONTRIBUTION 2 NEVER FIRES WHERE TABLE 2.2's SHORT-SENSING RESULT IS MADE
  (2026-08-01).** Measured with `sim/experiment_speed_gain.py`, 500 encounters
  per cell on the seeds `results/table_2_2.json` used; write-up in
  `results/chapter2/SPEED_GAIN.md`. **Eq (2.30)'s speed increase fires in 0 of
  2000 I-3DVO runs at `d_sens ≥ 3` m** — which includes both cells the thesis's
  short-sensing claim rests on — and in 204/500 at 2 m, the one I-3DVO cell
  already shown unreachable. The counts reproduce `table_2_2.json`'s own
  `gain_runs` field exactly (17 / 204 / 96). The mechanism: `k` grows while
  `|v_own|` is below the distance from the velocity-space origin to the bounding
  line, so it trades `rpz/d_oi` against `|v_int|/|v_own|` — **at equal speeds
  nothing fires until `rpz/d_oi ≳ 0.65`**, and §2.4's encounters top out at
  1.73×. Two corollaries: contribution 1 *suppresses* the conditions for
  contribution 2 (the optimal plane cuts an ellipse, where `k` is 1 by
  construction: 0 firings against the twelve-plane baseline's 17 at 3 m), and
  what short sensing actually changes is the **conic** — 5 % hyperbolic at
  10 m, 100 % at 2 m.
- **There is an offline predictor for AAS stagings now** (`aas/predict.py`): the
  real `AvoidanceBridge`, 1 Hz tracks, PX4 as a first-order lag **calibrated off
  the `baseline` run's own CSV** (`τ = 0.30 s` after 0.10 s of dead time — about
  3× faster than Chapter 2's cascade). It reproduces both 2026-08-01 flights to
  the right branch, 2° of turn and 0.5 m of miss. **It is staging, not
  evidence.** Its verdict on `## Next` item 3: **no `d_sens` fires the gain at
  Chapter 3's parameters**; the cheapest staging that does is ownship 1 m/s,
  intruder 2 m/s, `rpz = 3` m, `d_sens = 10` m, 0.8 m split → hyperbola, `k = 2`,
  61° turn, 0.80 m counterfactual, 5.04 m flown, 3.4 s to closest approach.

## Scope limit on anything the AAS path produces

**A SITL encounter through `aas/` + `ros2/` is not a reproduction of Table 3.4, and
must never be written up as one.** Three reasons, all already established:

- `/tracks` is **1 Hz** against Chapter 3's 20 Hz telemetry, with dead reckoning
  between updates. That is a real degradation of the sensing assumption.
- **D8 and D12 are live** on this path and are detected-and-held rather than fixed.
- The shipped encounter geometry was **designed** to keep `regime_reason` satisfied
  and to cut an ellipse. It is one chosen encounter, not a sampled population.

What this path can honestly deliver: the node loads, PX4 accepts OFFBOARD from our
setpoint stream, the two aircraft meet, the law engages and commands a climb, and a
miss distance is recorded. That is the first executable Chapter 3 path on this box —
a large result — and it is a single designed encounter.

## Next

**0---. Pre-register and score the forward projection.** The only live
candidate. At `n = 200` it is 0/200 in all four cells, and at `d_sens = 10 m` it
commands **29.6 degrees less turn than `always90`** at identical collisions,
because it never saturates there. Evidence and full caveats in
`results/chapter2/PROJECTED.md`.

What the criterion has to fix:

   - **The discriminating comparison is against `always90`, on TURN at equal
     collisions**, and the **primary cells are 10 m and 6 m**. Not 3 m: the
     method saturates there in 91.5 % of runs, so its zero is `always90`'s and
     that cell says nothing about the method. Not against Eq (2.32) either —
     every arm beats that at 3 m.
   - **A disjoint population.** The rule has no free constant, but its *form*
     was fixed twice while looking at seed 20260727. Tune on 20260805, score on
     20260727.
   - **`n = 500`, and cell 8 m added.** 2 m stays out for the projection: 204/500
     gain firings put it outside the settling table's fixed-speed validity.
   - **Report the saturated fraction and the unsaturated tail, never a median
     and IQR.** The commanded-turn distribution piles up at `pi/2`, so an IQR of
     0.00 hides an 8.5 % tail. This was caught by the owner reading the first
     write-up, after it had been committed and typeset.
   - **Both defects stay in the harness as regression tests** — the `t_cpa`
     clamp and the eq232 seeding. The raw-seeded arm is kept for the same reason
     `DIRECTION.md` kept its void rows.

**The `w` retune is abandoned unrun and removed from the implementation
(2026-08-05, owner's decision).** `RETUNE_CRITERION.md` is deleted; git retains
it at `575b200`, and `HISTORICAL_TRIALS.md` §4 keeps the measurement and the
reason. It is a blind constant, dominated on both axes at once — `always90`
collides no more often anywhere, and the projection reaches the same zero at
less turn — so as a control it constrained nothing `always90` does not.

**0-. The escape response IS direction-dependent, and the anisotropy lives below
Eq (2.32)'s floor (2026-08-02, exploratory).** `sim/experiment_anisotropy.py`,
`results/chapter2/ANISOTROPY.md`. A 15° vertical escape settles in **0.210 s
against 1.310 s** for the same turn taken horizontally (time to settle within
0.1 m/s); by 45° the two are within 2 %. So a direction-aware replacement for
the overturning heuristic has something real to exploit, but only where the 45°
floor currently forbids the law to go. **Not scored against any criterion** — no
law changed, no table moved. Four by-products stand on their own:

   - **The settling time is the same size as the time available, and the two
     cross at `d_sens = 4 m`** — where Table 2.2's dynamic column starts to
     collapse. `results/chapter2/budget_proxy.py`: `t_budget = (d_sens - rpz)/
     |v_rel|` is exact for this population. Too-slow fraction 0/0/50/74/100 %
     (I-3DVO) and 0/0/68/92/100 % (3DVO) at 10/6/4/3/2 m. It reproduces the
     onset and ordering and lands close to the *baseline* column's printed
     magnitudes, and **over-predicts I-3DVO 3–5×** — it is a velocity-domain
     proxy for a position-domain failure. Diagnostic, not predictor.
   - **The cost surface is non-monotone in the clock angle, so it is not a
     two-number property.** At a 60° turn the *diagonals* (clock ±60, 2.055 /
     2.035 s) are the worst cells in the table — slower than both horizontal
     (1.690) and vertical (1.595). A horizontal/vertical pair would mispredict
     most real escapes, since the law's escapes sit at whatever `φ` the safe
     plane hands them. `vx`/`vy` sharing a PID with `Ixx == Iyy` makes the
     *axes* isotropic; it does not make the cost separable.

   - **D2's stated justification is not operative at Chapter 2's speeds.** Up
     and down are identical to the timestep (0.245 s / 0.520 s from hover); the
     ±3 m/s velocity clamp binds long before thrust reaches the 0 N floor or the
     30 N ceiling. The *other* argument for upward-only (§3.3.4 blames it for
     16a) is untouched — it is the physics premise that fails.
   - **The horizontal axis is rate-limited, not first-order.** The velocity
     loop's output *is* the roll setpoint in radians and it pegs at the ±3 clamp
     for a **0.5° turn**. So "compute the response time directly" is available
     but not as a first-order `τ`; there is no linear regime to linearise about
     horizontally. `sim/lag_margin.py`'s first-order form describes the
     *vertical* axis only. This also gives **D15 a mechanism**: at ±10 the same
     0.5° turn commands 573° of roll setpoint.
   - **`τ = 0.43 s` is one cell of a table, not a vehicle constant.**
     `velocity_time_constant` fits a single horizontal turn. Quote it as such.

   **PARTLY ANSWERED 2026-08-04 — `results/chapter2/T_SETTLE_HEURISTIC.md`.**
   Feeding the table into Eq (2.32) was evaluated. The clearance-gate reading is
   **infeasible**: the best available turn magnitude at 3 m is still late in
   52 % of encounters. The anisotropy's sweet spot is **unreachable** — turns
   below 45° are commanded in 0–2 % of encounters, so the *cone* forbids them,
   not just the floor, and the settling-optimal turn is consistently **larger**
   than Eq (2.32)'s, not smaller. The fast vertical ridge is real but confined
   to within ~10° of vertical, where the law never sits; the correction's sign
   **flips** with the plane (+0.34 s to overturn horizontally, −0.11/−0.05 s
   otherwise), so no single constant expresses it. Two by-products are worth
   more than the direction was: **Eq (2.32) is undertuned by its own logic**
   (12/60 → 2/60 at 3 m, 2/60 → 0/60 at 4 m, by moving its 50/50 blend to
   75/25, `n = 60`, paired, no contribution-2 recruitment), and **the
   pre-registered kill reading fired in its favour** — removing Eq (2.32)
   collapses 3 m to 38/60, so `eps` is an achieved-miss margin, not a dynamics
   margin. That by-product is confounded (a bigger turn improves settling and
   geometry together) and is **not** evidence for the `t_settle` idea. The only
   experiment that separates them holds turn magnitude fixed and varies the
   **plane** — a change to contribution 1, not to Eq (2.32).

   If taken further: `d_sens = 3 m` is the only discriminating cell (10/6 m flat
   at zero in every arm ever run, 2 m saturated, 4 m at 1/200 with no headroom),
   4 m and 10 m must-not-regress, and the baseline must be regenerated inside
   whatever harness scores it. The kill reading is fixed in `ANISOTROPY.md`
   already: under the 1e-5 gate each dynamic run commands exactly one escape
   velocity, so if cutting the turn collapses 3 m, `ε` is an achieved-miss margin
   misattributed to dynamics. Do **not** let a Chapter 2 table leak into `aas/` —
   AAS measured the vertical axis as the *sloppy* one.

**0+. Position against Shiller's VO line, and close the manoeuvring-intruder
gap.** Feeds item 0; the citation half is writing, the coverage half is the
first genuinely new experiment on the list. **The directions are now written up
with kill conditions in `paper/DIRECTIONS_II.md` (2026-08-05e)** — E1 (the
re-decision condition, the headline, no new compute), E2 (the prediction
ablation, below), E3 (closed-loop ACV, contingent on 0---), E4 (the
attainable-acceleration set, a section not a claim), and the novelty-check list
that gates all four.

   - **Citation, and the venue check is DONE (2026-08-05e).** Both AO/NAO
     papers are **v1 preprints with no journal reference** — arXiv 2506.06255
     (6 Jun 2025) and its April companion 2504.13637 — 14 months on; arXiv's own
     admin note flags text overlap, so they are two papers on one contribution.
     **The minimum-time-horizon contribution DOES have an archival version**,
     Crossref-verified: Shiller, Gal & **Rimon**, *Safe Navigation in Dynamic
     Environments*, ROMANSY 18, CISM vol. 524, Springer Vienna 2010, pp. 225-232,
     `10.1007/978-3-7091-0277-0_26`. Different third author from the ICRA 2010
     workshop paper (Fraichard), so they are companion items — cite the ROMANSY
     chapter and read it before asserting the two are the same text.
   - **The positioning that the measurements support**: they generalise the
     *domain* (velocity → acceleration; constant-velocity obstacle → arbitrary
     `c(t)`) in the plane, with a point-mass model and validation by
     illustration; `multi/` generalises the *cardinality* (one intruder → `N`)
     in 3D with a rigid body and flight data. These do not collide. Do **not**
     write it as a scorecard — see the session block for what they are ahead on.
   - **The experiment: a prediction-model ablation on a manoeuvring intruder.**
     Add a step-acceleration or coordinated-turn intruder to `stream.py`, then
     score four predictors on the same encounters — constant-velocity (the law
     as it stands), constant-acceleration (NAO's model), oracle `c(t)` (NLVO's
     assumption, an upper bound nobody can field), and a bounded-acceleration
     reachable set. It measures what NLVO's oracle actually buys and how much of
     it re-planning rate absorbs, which is the question both their papers leave
     open. **Pre-register first** — `SCENARIO_CRITERION.md`'s precedent, and
     `t_valid` below is the reading most likely to tempt a favourable rewrite.
   - **Do not carry the oracle arm into any claim.** It is a ceiling, not a
     method; the whole point of the finding is that no VO paper sources `c(t)`.

**0. Rewrite the paper around what survived.** This is now the top item and it
is writing, not measuring. `paper/multi_intruder.tex` still presents the
continuum sphere search as its contribution, which `DIRECTIONS.md` §0 already
called wrong and `results/multi/EXACT.md` has now closed off from the other
side — the search is not merely unnecessary, it is *provably* within 0.03° of
optimal at 4096 points, so there is nothing left to claim there. The spine the
measurements support:

   - **the complement result** (`results/multi/MARGIN_RATE.md`) — margin and
     re-planning are both necessary and neither is sufficient, with the 2×2;
   - **the search is fully ablated** — breadth (plane family) and exactness
     (`EXACT.md`) both measured not to matter;
   - **the margin form does not matter either, but its presence does** — the
     manoeuvre-scaled derivation is measured to be decoration at `N = 1` and
     `N > 1`;
   - **the speed ladder repairs what the margin costs** (19/80 → 1/80 emptied
     feasible sets, collisions 7 → 1);
   - the existing negatives: the flat benchmark, commit-once, reciprocity.

   Three claims died by pre-registered tests this session and the write-up is
   stronger for saying so. `paper/README.md`'s claim table is already updated,
   including the one row that was **wrong** (see `## Status`).

**0a. (DONE 2026-08-02.) Run the lag-margin sweep.** Ran, and the kill
condition fired — `results/chapter2/LAG_MARGIN.md`. The `n = 200` validity gate
passes bit-identically (1/1 at 4 m, 27/27 at 3 m). `sim/experiment_lag_offset.py`
is **still never run**; it is now much less interesting, since the margin it
would bound the error of has been measured not to help, but it is cheap and
would close the file.

**0-old. Run the lag-margin sweep.** (Superseded by 0a; kept for the reading it
fixes, which was applied verbatim.) The machinery is built,
the validity gate is a test, and *how the result will be read is already fixed
in writing* (`paper/DIRECTIONS.md` §2), so the only thing left is to run it and
report what comes back. `python3 -m sim.experiment_lag_margin`. Four arms
(baseline, lag at `τ = 0.25` and `0.50`, and a tuned constant margin) over five
sensing distances at `n = 200`. Three things to hold to, all fixed before the
sweep existed and none of them negotiable afterwards:

   - the discriminating comparison is **lag against the best constant across all
     five distances at once**, not against baseline, which any inflation wins;
   - **`d_sens = 10` m is the discriminating cell** — if every arm is ~0 there,
     there is no evidence for scaling and the write-up must say so rather than
     lean on the short-sensing cells;
   - **no arm sits at the measured `τ = 0.43 s`**; 0.25 and 0.50 bracket it, so
     a trend is readable and `τ = 0.50` must **not** be quoted as the vehicle's
     constant.

   The honest outcomes are all reportable: the margin removes the dynamic
   column's collapse, or it only makes the law conservative everywhere, or **a
   tuned constant does just as well** — in which case the derived
   manoeuvre-scaled form is decoration and that is the result. Also commit and
   run `sim/experiment_lag_offset.py`, which is **written and committed but has
   never been run**:
   it bounds how wrong `μ = τ‖Δv‖` is on the real cascade (which is not
   first-order), i.e. the approximation a reviewer will find. If the true offset
   is systematically larger, the margin is optimistic and that is a limitation
   to state, not a bug.

**0b. (DONE 2026-08-02.) `ClearPath` is settled and direction A did exist —
then died on measurement instead.** It does **not** admit a fixed-speed
constraint: objective is Euclidean deviation from a desired velocity with `‖v‖`
free, its exactness lemma depends on that, extra velocity bounds are met by
*removing the furthest agent*, and the polynomial-time claim is stated for
dimension two. `CSORCA` is now in `references.bib` and verified likewise
(planar; its own future work is vertical manoeuvres *not* combined with
horizontal ones). Quotations in `results/multi/literature.md`. **Still
unverified from that item:** the 2025 *Aerospace Science and Technology* 3-D VO
paper (403 from ScienceDirect), `tan2020three`, whether any ORCA-3-D variant
keeps the cone rather than linearising it, and the spherical-arrangement search.

**0b-old. Settle `ClearPath`, because it decides whether direction A exists.**
`guy2009clearpath` calls itself a quadratic optimisation tested in 3-D
workspaces. Direction A rests entirely on fixing `|v| = s` making the feasible
set non-convex, so the problem stops being a QP. **If ClearPath already admits a
fixed-speed constraint in 3-D, direction A is an implementation note and gets
dropped** — and it should be dropped, not softened. Three other novelty items
remain unverified (`DIRECTIONS.md` §6): the 2025 *Aerospace Science and
Technology* 3-D VO paper (403 from ScienceDirect on this box), `tan2020three`,
and a spherical-arrangement search never reached. And **`CSORCA` (Durand 2018)
must be cited and is not yet in `references.bib`** — it is the closest prior art
for the constant-speed constraint.

1. **Chapter 2 is now closed as far as this controller family goes.** What is
   left is not a sweep: the residual gaps are 3DVO-Dyn@3 m (493 vs 343, which
   the gate provably cannot fix without breaking Dyn@4) and I-3DVO@2 m (shown
   unreachable). Either would need a *different ownship* — a faster inner loop
   than Table 2.1's cascade — and that is a claim about the thesis's hardware
   model, not its algorithm. If it is ever worth pursuing, the measurement to
   make is the velocity time constant the thesis's Figure 2.9 implies against
   the ~1 s measured here.
2. **(DONE 2026-08-01 — the re-plan gate on the AAS path.)** Measured with
   `gate_3axis` against `baseline`, one flag apart. The faithful three-axis form
   does **not** block the law — the predicted vz estimate bias did not reappear
   — it drifts the ownship 0.555 m in 5 s and destroys the encounter geometry.
   See `## Status` and `results/aas/sitl/README.md`. What is *not* settled:
   whether the 2026-07-31 blocking bias (0.257 m/s) recurs at all, since it has
   not been seen since; two runs is not a rate.
3. **(REWRITTEN 2026-08-01b — the premise was wrong, and measuring it was the
   session's result.)** Eq (2.30) is **not reachable by lowering `d_sens`**: the
   gain trades `rpz/d_oi` against `|v_int|/|v_own|`, and at Chapter 3's equal
   2 m/s it needs `rpz/d_oi ≳ 0.65`, i.e. an intruder inside 1.5 m. The earlier
   plan here — "an encounter designed at 5–6 m sensing rather than 10" — would
   have burned SITL runs on a geometry that cannot fire it. What is left is a
   decision, not a search: **fly the staging `results/chapter2/SPEED_GAIN.md`
   proposes** (ownship 1 m/s, intruder 2 m/s, `rpz = 3` m, `d_sens = 10` m, 0.8 m
   split), which needs a `SITL_CRITERION.md` row and a `SCENARIOS` entry
   committed **before** the harness change, per the repo's precedent. Note what
   it costs: `rpz = 3` m and a 2:1 speed ratio are outside Chapter 3's
   parameters *and* outside §2.4's encounter population (which tops out at
   1.73×), so the run would demonstrate the mechanism, not reproduce a thesis
   condition — and item 4 below still applies to its vertical geometry.
4. **The vertical geometry is the fixture's weak point, and it is now the thing
   blocking a second hyperbola observation.** Three of the six scripted runs
   VOIDed on V2 and **two of those three were the intruder ending up above the
   ownship** — 0.99 m high at the 76 m station, 1.6 m high at 100 m even after
   `i3dvo_intruder_run` began taking its altitude from the ownship's tracked
   altitude. The command is right; PX4 does not always reach it in the ~20 s of
   run-in available. The usable band is ~0.35–1.0 m of vertical separation and
   per-vehicle altitude error is about a metre, so this will keep happening.
   Worth fixing properly before any further head-on work: either hold the split
   from the intruder's *station* (so it has the whole transit to settle) or
   verify it from `/tracks` before firing and abort the run if it is outside the
   band — which would at least turn a VOID into a refusal to fly.
5. **One harness fact worth acting on.** AAS's takeoff sends its
   `vehicle_command` **once, with no retry**, so under load PX4 drops it and the
   mission sits in MC_TAKEOFF forever saying nothing — about one run in two
   before the camera, LiDAR and odometry were turned off. A readiness check on
   `nav_state` after the goal is accepted would turn that silent hang into a
   failure.
6. **(SUPERSEDED by item 1 — kept for the sub-tasks still open.)** Six of the eighteen Table 2.2 cells miss, all in the same
   direction (more collisions than printed, only at short sensing), so the likely cause is
   single: **this ownship's transient is slower than the one that produced the thesis.**
   The gap is already bounded from both sides — the **law is right** (a *kinematic*
   ownship clears 0/500 at every sensing distance including 2 m, so the escape velocities
   are correct) and the **controller matches Figure 2.9**, the one published response
   curve. So the question is what else differed. Concretely:
   - Open `../TonySimulinkCode/quad_sim/` and `Quad_Control_from_Corey/` (never
     inventoried) and check for a different quadrotor model or controller.
   - Re-time the closed loop: measured ~1 s velocity time constant against ~0.9 s from
     detection to closest approach at `d_sens = 2` m, needing ~1 m of miss. On that
     arithmetic I-3DVO's printed 9/500 at 2 m may not be reachable *at all* with the
     Table 2.1 cascade. Worth settling — it is a claim about the thesis, so it needs to be
     right before it is written down anywhere but here.
   - Sensitivity-sweep the two knobs already known to matter more than the algorithm:
     `velocity_saturation` (D15) and `replan_gate`.
7. **Install the RL stack and smoke-test `rl/env.py`** (one short episode, then a brief
   training run). It is written but has never been executed. Note the upstream
   `gym-pybullet-drones` in `../gym-pybullet-drones2/` is a 2021 checkout using the old
   `gym` API, not `gymnasium`; SB3 v2 will not accept it without a shim. Decide whether to
   pin old versions or port to `gymnasium`.
8. **Decide what to do about the buffer constant.** Largely explained now: the Gazebo runs
   (all `w=2`) postdate the flights, and the script was edited the day after the campaign,
   so `w` was very probably 1 during the Aug 17 flights and 2 ever after. That means the
   thesis's flight results were produced with a constant that survives in no file. Worth an
   explicit decision — and a sentence in any revision.
9. **Not yet inventoried:** `../gym-pybullet-drones2/` has `mvp.m` / `mvp2.m` / `circle.m`,
   `assignments/`, `experiments/`, `ros2/`. Also `../TonySimulinkCode/` has
   `jad source code/`, `Quad_Control_from_Corey/`, `quad_sim/`, `old/` — likely third-party
   or superseded, not opened.

---

## Session history

## Session 2026-08-05g (`t_settle` derived from the cascade, not tabulated)

**Did.** Answered the owner's question — can the step response be obtained
online, as a formula in the vehicle dynamics and the control law, instead of a
discretised table. Added `sim/settling_model.py` (closed-form poles + the
small-signal law + a five-state reduced model), `tests/test_settling_model.py`
(6 tests), `results/chapter2/seam_settling.py`, and the write-up
`results/chapter2/SETTLING_MODEL.md`. `experiment_projected.py`,
`settling_table.json` and the law are all untouched.

**Why.** The table's cost was never the problem — a bilinear lookup is 23.8 µs.
Its *validity* is: it is measured at `v0 = [1,0,0]` m/s, so it is undefined
whenever Eq (2.30) has raised the speed (`k > 1`, 204/500 at `d_sens = 2 m`),
at any other cruise speed, and on any other airframe. A derivation
parameterised by `(v0, v_cmd, m, J, g, gains, sat)` has none of those holes.

**Verified.**

- **Poles against a numerical linearisation of the full discrete closed loop**
  (differencing the real 21-state step map about hover, so the one-step cascade
  lag and the raw-difference D-terms are included): horizontal −0.9959 against
  −0.9935, second −3.4963 against −3.4618, vertical −4.6667 against −4.6831,
  yaw −0.375 ± 1.536j against −0.3733 ± 1.5395j. Every mode accounted for.
- **Small-signal law against the held-out grid**: −0.012 to −0.020 s on the
  unsaturated cells, a systematic residual that is the 0.005 s discretisation
  of the measured statistic. `C = 1.4126` is the Vandermonde residue, computed.
- **Reduced model against all 234 measured cells**: RMS 0.020 s, median 0.000,
  225/234 within 0.05 s, worst 0.175 s. Full suite **294 passed**.
- **Seam test** (`projected_floor`, `n = 200`, seed 20260727 per cell): the
  table arm reproduces `PROJECTED.md` cell for cell (0/200 everywhere,
  saturated 0.000/0.025/0.595/0.915, 45.3/60.5/78.2° at 10 m), so the harness
  is the published one. Swapping in the model leaves 10 m indistinguishable and
  makes 3 m/4 m less conservative — recorded, not smoothed over.
- **Grid tolerance sensitivity**, rebuilt at 0.09 and 0.11: 4 and 2 cells of
  234 move by >0.5 s, all of them the fast large-turn cells.

**Two things found rather than built.**

- **A dip-and-re-exit hazard in the model's own contract**, caught by the test
  that passes `t_cpa` as the horizon. Several large-turn responses dip inside
  tolerance and come back out; "last time outside" then reports a truncated run
  as having settled *exactly in time*. `response` now returns `None` whenever
  the error is outside at the final step, never `t_max`. Same shape as D14 and
  the four AAS gate findings.
- **Why `65°/+90` settles in 1.255 s and `55°/+60` in 2.140 s** on
  near-identical horizontal error (0.577 vs 0.591 m/s): the clamps are on each
  velocity loop's *own output*. `65/+90` puts it all on one axis, which clamps;
  `55/+60` splits it 0.426/0.410 and neither does. A model on the error norm
  cannot see this, which is why the first attempt failed on those cells.

**Next.** Unchanged — item **0---**. The sequencing decision the owner has to
make is whether `settling_model` is inside the pre-registered method or a
follow-on after scoring. Default taken here: follow-on, nothing swapped.

## Session 2026-08-05f (repo cleaned to the thesis line; the preprint written)

**Did.** On the owner's instruction: deleted the multi-intruder extension and
the superseded write-ups, and wrote `paper/preprint.tex` — the velocity
obstacle, the old heuristic, the new algorithm, and seven generated figures.
Work is on branch **`cleanup-and-preprint`**; `main` is untouched.

**Why.** The owner asked for a repository holding only the thesis work, its
reproduction and the settling-time idea, plus a preprint they can judge before
committing to a PX4 SITL run.

**Verified.**

- **The figure data is a re-run, not a re-typing.** `paper/figure_data.py` drives
  `sim/experiment_projected.py`'s own worker functions on the same seeds and
  keeps every run. Its cell summaries reproduce
  `results/chapter2/projected_n200.json` exactly: Eq (2.32) 0/0/1/27,
  projection 0/0/0/0, saturated fractions 0.000 / 0.025 / 0.595 / 0.915,
  and the unsaturated tails 45.3/60.5/78.2 at 10 m and 74.8/77.2/86.0 at 3 m.
- **Two numbers in the four-page note were loose and are corrected in the
  preprint.** The settling time at 10 m is **1.71 s** against a **4.02 s**
  budget (the note said "1.4 s"), and at 10 m the projection is not inert —
  its median equals Eq (2.32)'s but its maximum is **78.2°** against the
  heuristic's 62.3°, so it still resolves per encounter. "Adds nothing at all"
  is now "its median command is the heuristic's own".
- **The budget crossing is measured, not asserted**: medians 4.02/1.71 s at
  10 m, 2.24/1.54 at 6 m, **1.34/1.35 at 4 m**, 0.89/1.38 at 3 m, 0.45/1.39 at
  2 m; too-slow fractions 0 / 0 / 52 / 88 / 100 %.
- **The settling table is not a two-number property**, which is the argument for
  a table: 15° costs 1.310 s horizontally against 0.210 s vertically (6.2×),
  the two converge to within 2 % at 45° (1.460 / 1.430), diverge again by 90°
  (2.360 / 0.595), and across the 60° row the **diagonals** at `phi = ±60°` are
  the slowest cells (2.04 / 2.06 s) — slower than both axes.
- **The palette was validated, not eyeballed** (three-hue Okabe-Ito subset,
  adjacent-pair ΔE 11.0 deutan / 25.8 normal against the figure surface).
- **The example encounter is presented honestly.** It is the single run
  Eq (2.32) loses at 4 m, and there the projection *saturates* — so its trace is
  `always90`'s. The preprint says so in the caption and the text rather than
  letting the figure imply the method is being clever there.
- **The test suite was re-run after the deletions** (see the session's tail; the
  seven removed files were exactly the ones importing `multi`).

**Removed, with recovery.** `git checkout pre-cleanup-2026-08-05 -- multi
results/multi` restores the extension. `paper/projected.{tex,pdf}` is superseded
by the preprint and recoverable the same way. `paper/DIRECTIONS.md` went with
the directions it scored; `paper/DIRECTIONS_II.md` stays.

**Next.** Unchanged: **0---**, pre-register and score the projection. The
preprint states that requirement in its own abstract and limits, so shipping it
does not create a claim the evidence does not support. If the owner approves the
PDF, the SITL step is `## Next` item 4's vertical-geometry fix first, then a
long-range encounter where the method is *not* saturated — the only regime a
flight can speak to.

## Session 2026-08-05e (directions against the VO line, pre-registered; citation venues settled)

**Did.** Turned Session 2026-08-05d's reading into `paper/DIRECTIONS_II.md` —
four directions, each with its kill condition and discriminating cell fixed
before anything runs, plus a novelty-check list that gates all four. Ran the
bibliography checks `## Next` 0+ demanded. **Writing and web lookups only — no
code, no experiment, no number measured.**

**Why.** The owner asked what the June-2025 Shiller work and the current NLVO
literature imply for a publication here. `DIRECTIONS.md`'s precedent is that
directions are recorded with their refutation attached; three of its five died by
their own tests, which is why its negatives are trustworthy.

**Verified** (by fetching records, not by recall):

- **Both AO/NAO papers are still v1 preprints with no journal reference** —
  2506.06255 (6 Jun 2025, 8 pp) and 2504.13637 (18 Apr 2025, 6 pp). Cite as
  `@misc`, re-check at submission.
- **The minimum-time-horizon contribution has an archival version**, which
  0+ suspected and nobody had searched: Shiller, Gal & **Rimon**, *Safe
  Navigation in Dynamic Environments*, ROMANSY 18, CISM vol. 524, Springer
  Vienna 2010, pp. 225-232, `10.1007/978-3-7091-0277-0_26` — author list and
  pagination confirmed against **Crossref**, after Springer and HAL both refused
  the fetch. Third author differs from the ICRA 2010 workshop paper.
- **No 3-D AO/NAO extension surfaced** across seven searches (acceleration
  obstacle x {UAV, 3D, quadrotor, thrust, aerial} x {2025, 2026}, Shiller/Stern
  x 2026, generic NLVO 2026). Recorded as **"none found", not "none exists"** —
  a claim needs a database search, not a web search.
- **A citation count was deliberately discarded.** One Semantic Scholar call
  returned an empty citation list for 2506.06255; on an arXiv-only preprint that
  is as consistent with an unindexed graph as with genuine zero. It supports
  nothing here and must not reach a manuscript.
- **Five items now gate the novelty of the new directions**, all known at
  abstract level only and none read: Kalaivanan et al. (J. Field Robotics 2026,
  hybrid VO + nonlinear control), the NPVO / Fulgenzi-Laugier probabilistic-VO
  line (**the direct prior art for E2**), VO+CVaR under position uncertainty
  (JMSE 2026), DR-ACBF arXiv:2512.00462 (acceleration-space CBF with **latency
  tightening** — closest found to E3), and RVC-NMPC arXiv:2512.08574.

**The four directions, in priority order.** Full text and kill conditions in
`paper/DIRECTIONS_II.md`:

- **E1 — the re-decision condition is the dominant free parameter.** The
  headline, and it needs no new compute: four independent discoveries on four
  code paths, 245 -> 53 and 11 -> 2 collisions per 500 at `d_sens = 4 m` from
  one threshold, plus the complement result. Their planner never discusses when
  it re-decides. Kill conditions fixed: two independent implementations required;
  the claim dies if fast re-planning ever weakly dominates in *both* Table 2.2
  columns; the discriminating 2x2 is the **sparse** one, not the ceilinged
  moderate-density one in `## Status`.
- **E2 — the manoeuvring-intruder prediction ablation.** The only genuinely new
  experiment. Four predictors crossed with re-decision rate. Four readings fixed
  in advance, including R1 — *rate substitutes for prediction model* — which is
  the outcome most likely to tempt a favourable rewrite. Oracle arm is a ceiling,
  never a claim. Demoted to a replication in writing if NPVO already ran it.
- **E3 — a closed-loop reachable ACV** replacing their open-loop `e`.
  **Contingent on 0--- scoring**; the guarantee swap (ICS-boundary ->
  controller-specific) must be named in the text; a single scalar `tau` cannot
  carry it and the precomputation survives only as a lookup.
- **E4 — the quadrotor attainable-acceleration set.** A section, not a
  contribution, because `ANISOTROPY.md` measured that the thrust asymmetry is not
  what binds at Chapter 2's speeds.
- **E5 — relax the constant-speed constraint** (added later the same day, owner's
  proposal). The constraint is *measured* to bind: 91.5 % of turns saturate at
  `pi/2` at 3 m, Eq (2.32)'s floor is 45° against the RL agent's 23°, and 23c
  fails with no headroom left. "Allow speed changes" is **not novel** (RVO/ORCA,
  GVO, ClearPath) — the defensible unit is what it buys in 3-D on a vehicle whose
  escape response is measured anisotropic and rate-limited.
  **Quick check run 2026-08-05, a check and not an experiment** (signed Eq (2.5),
  `v_own = 0`, one coplanar geometry family, ownship 2 m/s at 10 m): **stopping
  is inside the cone only for approach bearings below roughly `alpha_vo`** —
  2.87° at `rpz = 0.5 m`, 5.80° at 1 m, 19.41° at 3 m. So stopping fails
  precisely head-on, i.e. in the one geometry the repo has flown on the
  hyperbolic branch (0.4° bearing), and is available everywhere else. Four kill
  conditions in the file, including the time-to-goal cost.

**One paper, not two.** All of it folds into `paper/multi_intruder.tex`, whose
rewrite is already item 0.

**Next.** Unchanged: **0---** still outranks everything. E1 is the cheapest real
progress on the list.

## Session 2026-08-05d (prior art in the VO line; the manoeuvring-intruder gap)

**Did.** Read three Shiller papers the owner surfaced, in full text, and
assessed them against this work. Recorded the prior-art position for `paper/`,
one coverage gap in this repo, and the mapping of the `t_settle` direction onto
their framework. **Reading and analysis only — no code written, no experiment
run, no number measured. Nothing in this block is a result.**

**Why.** The owner asked whether arXiv 2506.06255 supersedes the thesis. It does
not, but it and its predecessors are prior art in exactly this paradigm from the
paradigm's originator (Fiorini & Shiller 1998 is their own ref [4]), so `paper/`
has to cite and position against them.

**Verified** (by reading the full `pdftotext` of each, and the repo source):

- **Stern & Shiller, *From NLVO to NAO*, arXiv 2506.06255v1, 6 Jun 2025.**
  Extends NLVO to acceleration and nonlinear acceleration obstacles. **Planar by
  stipulation** — "for simplicity, we consider planar robots and obstacles" —
  point robot, acceleration as the control input, no vehicle dynamics and no
  attitude loop. Validation is three figures (curved road; two roundabout
  crossings with 30 vehicles): no tables, no Monte Carlo, no collision rate, no
  hardware. Their own conclusions name 3D as future work: "The same approach can
  be extended to three-dimensional and higher spaces to control autonomous
  drones and air vehicles." arXiv flags text overlap with their April companion
  2504.13637 — two papers, one contribution. No priority issue against a 2021
  submission with ICUAS 2021 already published.
- **Shiller, Gal & Fraichard, *The NLVO Revisited: the Optimal Time Horizon*,
  ICRA 2010 Workshop on Safe Navigation.** Its contribution is the **minimum
  safe time horizon**: truncate the VO at the smallest horizon whose boundary
  conservatively approximates the inevitable-collision-state boundary, computed
  per obstacle as a minimum-time problem solved along bang-bang extremals on
  `|u| <= 1`, by common tangency with the obstacle. Planar point mass
  (`x.. = u1, y.. = u2`), depth-first A* over a tessellated attainable-velocity
  set, validation again by illustration (70 obstacles, four snapshots). Says the
  point-mass model "is necessary for computational reasons, and is in no way a
  limitation of this approach" — asserted, not tested.
- **The prediction question is assumed away, and the two assumptions in the
  paper do not match.** §II builds the NLVO for an obstacle "moving along a
  general **known** trajectory `c(t)`" and states the guarantee with its
  condition attached — one velocity outside the NLVO is safe "as long as the
  obstacle stays on its current trajectory". The planner section then assumes
  only "knowledge of the positions and velocities of the neighboring obstacles",
  which yields a *linear* VO and does **not** supply `c(t)`. So NLVO's
  generality lives in an oracle the paper never sources, and NAO's answer
  (extrapolate current velocity and acceleration) is one more Taylor term, not a
  predictor. **This is the substantive finding of the session.**
- **Two horizons, one computed.** Their `t_h` is derived from the *robot's*
  extremals — an ownship-side quantity. If `c(t)` is uncertain, the horizon over
  which `c(t)` is trustworthy is an *obstacle*-side quantity and is normally
  much shorter. Both ends are already measured here: `tau = 0.30 s` after
  `0.10 s` dead time on the ownship side (`aas/predict.py`, off the `baseline`
  CSV) and `/tracks` at 1 Hz dead-reckoned, clamped at 2 s, against the thesis's
  1 m PX4 position drift. Usable window roughly 0.4-2 s, both ends from data.
  Stated as `t_s < t_h < t_valid`. **Arithmetic on existing measurements, not a
  new measurement.**
- **Every intruder in this repo is constant-velocity and straight-line.** Read
  all four constructions: `sim/` (Chapter 2's population), `scenario.py` (fixed
  collision point), `stream.py` (aimed at the ownship's live velocity *at spawn*,
  and its docstring says "thereafter it never reacts -- exactly the point-mass
  intruder of Chapter 3") and `mission.py` (own waypoints). The 2021 flights and
  every AAS run likewise. `grep` for acceleration/curvature across `multi/`,
  `sim/` and `aas/` returns only prose. **Zero coverage of a manoeuvring
  intruder**, which is precisely what this line of work generalises.

**What they are ahead on, stated plainly.** Nonlinear obstacle trajectories
(above), and the acceleration-domain formulation as the answer to a problem this
repo has a measured negative on: `LAG_MARGIN.md` killed `mu = tau*||dv||`
because inflating `rpz` widens `alpha_vo`, flips the conic hyperbolic and hands
the encounter to Eq (2.30). They do not inflate the radius; they move the
constraint set. That is a better idea for that specific problem than anything
here, and the write-up should say so rather than score points.

**What this repo has that they lack**, and the useful half is transferable
findings, not an audit of their validation:

- **The re-decide condition is a bigger lever than the avoidance geometry** —
  found four times independently here (`ode4.m`'s 1e-5, D13's degrees-vs-m/s,
  AAS's 0.25 m/s against PX4's vz bias, AAS's headless arming gate), with
  3DVO-Dyn 245 -> 53 and I-3DVO 11 -> 2 at `d_sens = 4 m` from opening one
  threshold. Their planner "generates one move at every time step" and never
  discusses when it re-decides. This is a contribution *to* their framework.
- **Margin and re-plan rate are complements** (`MARGIN_RATE.md`).
- **Search breadth and exactness are both ablated** (plane family; `EXACT.md`) —
  which tells whoever extends AO/NAO to 3D where not to spend effort, since
  their tessellated ACV grid becomes cubic there.
- **An independent convergence, which is worth more than any criticism**: their
  obstacle enlargement `e = (dt^2/2)*sqrt(ux^2+uy^2)` is a margin that is
  **constant** given `dt` and `u_max`, not manoeuvre-scaled. Two unrelated
  routes to the same functional form; independent support for `LAG_MARGIN.md`.

**On quadrotors, and the part worth keeping is the constraint set.** Their
`|u1| <= 1, |u2| <= 1` box is wrong for a quadrotor in a specifiable way: with
`a = (T/m)*n + g`, the attainable acceleration set is a **ball of radius
`T_max/m` centred at `g`, intersected with the tilt limit** — floor at
free-fall, ceiling at `T_max/m - g`, asymmetric in z. At the reproduction
config's 30 N and 1 kg those are real numbers, and that asymmetry is exactly why
contribution 3 restricts the escape to upward directions (D2). Anyone extending
AO/NAO to 3D aerial vehicles needs that set. Note the tension with `0-`:
`ANISOTROPY.md` measured that D2's *stated* justification is not operative at
Chapter 2's speeds because the ±3 m/s clamp binds long before thrust does — so
the asymmetry argument is right in general and is **not** what binds here.
Separately: acceleration control does not remove the lag, it moves it from the
velocity loop to the attitude loop — a smaller residual rather than none, so do
not write it as a wash and do not write it as elimination. **How much smaller is
an expectation, not a measurement**: the usual loop-separation argument says the
attitude loop is several times faster than the `tau = 0.30 s` velocity response,
but `ANISOTROPY.md` found the horizontal axis rate-limited rather than
first-order — the velocity loop's output *is* the roll setpoint and pegs at the
±3 clamp for a 0.5° turn — so where the bottleneck actually sits on this vehicle
is not settled by bandwidth reasoning. Measure it before quoting a factor.

**A correction to how this session first answered the owner.** The reply framed
`t_settle` guiding the ownship's dynamics as an idea not yet in this repo. That
is wrong and the log already says so: the **forward projection** (Session
2026-08-05b, `results/chapter2/PROJECTED.md`) *is* that idea — advance both
aircraft by `t_settle(turn, phi)` and re-solve the cone — and it is the live
direction at `## Next` item **0---**. `T_SETTLE_HEURISTIC.md` and
`ANISOTROPY.md` already measured which forms of it fail. Anything written about
this must start from those, not from a blank page.

**Where `t_settle` would enter Shiller's framework, if it were taken there.**
Analysis, unbuilt, unmeasured:

- **The ACV is the clean insertion point, because they left the slot open.**
  They write that all velocities in `ACV(t)` are assumed reached at `t` "when in
  fact they are reached at `t + dt`" and patch it with the open-loop `e` above.
  Under a tracking controller the reachable set over `dt` is
  `v + (v_cmd - v)*(1 - exp(-dt/tau))` — a contraction toward the command, not a
  box translate. One physically-grounded set replaces both their box and their
  error term.
- **The time horizon is the valuable insertion point but it swaps the
  guarantee.** `t_h` is minimum-time under maximum authority, which is what
  makes it an ICS-boundary approximation ("no inevitable collision for *any*
  admissible control"). A closed-loop settling response gives "no collision
  *under this controller*" — controller-specific reachability, a weaker claim,
  and a reviewer will catch the swap if it is not named. The direction of the
  error is favourable: settling time always exceeds minimum time, so **their
  `t_h` is optimistic for any closed-loop vehicle**, whichever guarantee is
  claimed.
- **Precomputation answers their own stated constraint** (they cite computation
  as the reason for staying planar): a closed-form settling model makes the
  tangency condition analytic or a lookup.
- **Two things that would bite.** A single precomputed scalar is a
  linearisation that saturation dominates — D15 (±3 vs ±10 m/s: 11/500 vs
  140/500 at 4 m, 70 vs 370 at 3 m) and `ANISOTROPY.md`'s finding that the
  horizontal axis is rate-limited rather than first-order, with no linear regime
  to linearise about. The *precomputation* survives that as a lookup over
  (`||dv||`, direction); the *scalar* does not. And it competes with re-planning
  faster, so it cannot be tested standalone: the arm belongs in
  `experiment_margin_rate`'s existing grid. The 2×2 it has to beat is the
  **sparse** one (`N = 4`, `d_sens = 10 m`, `n = 80`, `margin_rate_sparse.json`)
  — re-planning at 20 Hz alone 36/80, `const 0.50 m` commit-once alone 80/80,
  both 0/80 — **not** the moderate-density 2×2 in `## Status` (80/80, 80/80,
  1/80), whose no-margin arm is at a ceiling and cannot discriminate.
- **It is not `LAG_MARGIN.md` again, and the reason is causal, not semantic.**
  The measured negative inflated `rpz`, which widens `alpha_vo`. Restricting the
  *commandable velocity set* cannot widen `alpha_vo` and never touches the cone
  geometry — but only for as long as it enters as a feasible-set restriction and
  never as a radius.

**Next.** `## Next` item **0+**, new. Item **0---** is unchanged and still
outranks it — the projection is pre-registration-and-score work, this is
citation-and-coverage work.

## Session 2026-08-05c (three reporting errors corrected; the `w` retune removed)

**Did.** Answered a challenge to the 3 m row, which found a real reporting
defect; re-ran 3 m at `n = 500` and 2 m as a control; deleted the `w` retune
from the implementation and its pre-registration from the repo, on the owner's
decision. `PROJECTED.md`, `paper/projected.{tex,pdf}` and
`HISTORICAL_TRIALS.md` §4 all updated.

**Verified.**

- **Median and IQR were the wrong statistics** for the commanded turn: the
  distribution piles up at `pi/2`, so an IQR of 0.00 at 3 m hid an **8.5 % tail
  at 74.8-86.0 deg**. Every write-up now reports the saturated fraction and the
  tail instead. The exact figures: 0 % saturated at 10 m, 59.5 % at 4 m, 91.5 %
  at 3 m.
- **The 3 m cell does not discriminate**, and the earlier framing put its
  `p = 7.5e-9` against Eq (2.32) at the visual centre of the results. At 3 m the
  method *is* `always90` in 91.5 % of runs. The primary cells are 10 m and 6 m.
- **The zeros are real, at `n = 500`**: Eq (2.32) returns **exactly 70/500** at
  3 m — the regenerated `table_2_2.json` value — against 0/500 for both the
  projection and `always90`. Survivor p1 separation 1.021 m (50 runs inside
  1.1 m) against 1.175 m (none).
- **Why hard turns win at short range, and it is not a dynamics argument.** At
  3 m there is ~0.9 s to CPA and the turn never completes, so only lateral
  displacement during the transient matters. `ANISOTROPY.md` measured that the
  velocity loop's output *is* the roll setpoint in radians and pegs at the ±3 m/s
  clamp for a **0.5 deg** turn, so every command saturates the inner loop and
  only the *duration* differs, scaling with commanded magnitude.
- **A reconstruction hypothesis is closed.** `always90` gives 0/500 at 4 m and
  3 m, where the thesis prints 0 and this box regenerates 11 and 70 — so "the
  thesis turned harder" was live. **False:** at 2 m the thesis prints 9/500,
  Eq (2.32) measures 500/500 (matching the regenerated table) and `always90`
  measures **374/500**.

**Removed — everything `w`, on the owner's instruction.** The arm in
`sim/experiment_projected.py`; the `uniform` arm, its bisection calibrator and
`turns_without_dynamics` in `sim/experiment_direction.py`; the `w = 0.5`
identity test in `tests/test_direction.py`; the scratch sweeps
`results/chapter2/overturn{,2}.py`; and `RETUNE_CRITERION.md`. Git retains all
of it (`575b200`, `9fce24f`) and `HISTORICAL_TRIALS.md` §4 keeps the
measurements and the reason.

**One consequence to know rather than rediscover:** `DIRECTION.md`'s
discriminating comparison was `conditioned` against `uniform` at matched turn,
so **that result is no longer regenerable from the harness** — the two-arm file
reproduces `eq232` and `conditioned` only. The recorded rows and
`direction.json` stand, and both documents carry a harness note. This was
flagged before the removal and the removal was reaffirmed; the negative result
itself ("the direction is decoration") is unaffected, only its reproducibility
from source.

Recorded measurements were kept throughout: deleting evidence is not the same as
retiring a technique.

**Next.** Item **0---**, unchanged in substance: pre-register the projection
with `always90` as the control on *turn*, primary cells 10 m and 6 m.

## Session 2026-08-05b (the forward projection: built, measured, not scored)

**Did.** Built the owner's rule — advance both aircraft by `t_settle` of the
turn about to be commanded, re-solve the cone at that configuration, take the
larger turn — and measured it at `n = 200` against Eq (2.32), `always90` and
`w = 0.75`. `sim/experiment_projected.py`, `results/chapter2/PROJECTED.md`,
commit `211bf19`. **Exploratory: no criterion preceded the harness.**

**Why.** The earlier direction-conditioned rule *minimised* `t_settle`, which is
the opposite of the proposal and is why it died. The proposal uses `t_settle` as
a constraint that can only push the turn up, and it enters through the geometry
rather than as a correction term.

**Verified.**

- **0/200 in all four cells** (10/6/4/3 m) against Eq (2.32)'s 0/0/1/27.
  McNemar at 3 m: 27 saved, 0 lost, `p = 7.5e-9`.
- **The baseline arm reproduces the population** — 27/200 = 13.5 % at 3 m
  against `table_2_2.json`'s 70/500 = 14.0 %, 1/200 against 11/500 at 4 m.
- **It costs nothing where nothing is needed**: median 60.45° at 10 m, which is
  Eq (2.32)'s own median to two decimals. Against `always90` that is 29.6° less
  turn at identical collisions; against `w = 0.75`, 14.8° less.
- **Median 1 iteration.** The fixed point is not a search.

**Two defects of mine, both silent-wrong-answer, both fixed and recorded.**
Projecting past `t_cpa` (separation grows again beyond it, so the geometry looks
clear); and seeding the fixed point at the inverted raw turn, where a near-zero
raw is `_select_ellipse_turn`'s "side unavailable" **sentinel** rather than an
escape — the arm then commands ~4° *and* reads `t_settle ~ 0` as "there is
time", on exactly the encounters that have none (11 of 11 collisions in the
unsaturated 7.5 % at 3 m). `DIRECTION.md` had documented that trap already.

**NOT verified, and this is the state the next session inherits.**

- **Nothing here is scored.** The rule's form was corrected twice against seed
  20260727, so this population cannot also be its evidence. Item **0---**.
- **The projection supplements Eq (2.32); it does not replace it.** The floor at
  the law's own turn is load-bearing — without it the arm collides 3/8/9/11.
  So the original framing ("the response replaces the constant") is wrong:
  `eps` still does the achieved-miss work and the projection adds the dynamics
  on top. `T_SETTLE_HEURISTIC.md` §4's kill reading fired a third time here.
- **`n = 200`**, and 8 m and 2 m were not run.

**Next.** Item **0---**: pre-register with `always90` as the discriminating
control on *turn*, tune/score on disjoint seeds, `n = 500`, full column.

## Session 2026-08-05 (the Eq (2.32) retune, pre-registered)

**Did.** Wrote and committed `results/chapter2/RETUNE_CRITERION.md` — the
acceptance rule for the one thing left standing after the direction-conditioned
rule died. Nothing was measured, no harness was written, no law changed. The
commit (`575b200`) deliberately precedes any code, as
`results/chapter2/CRITERION.md`, `DIRECTION_CRITERION.md` and
`results/multi/SCENARIO_CRITERION.md` all did.

**Why.** `DIRECTION.md`'s `uniform` control gives **0/500 at `d_sens = 4 m`
against Eq (2.32)'s 11/500**, on a correct implementation whose baseline arm
reproduces `table_2_2.json` exactly. That number is real and it is **not yet a
claim**: its `w` was calibrated *per cell* (0.547 / 0.633 / 0.680) to match
another arm's median turn on the very population it was then scored on.
`CRITERION.md` already fixed the standard — per-cell tuning is a curve fit, not
an explanation. The same objection kills `T_SETTLE_HEURISTIC.md` §4's `w = 0.75`
(grid `{0, 0.5, 0.75}` on seed 20260727, the scoring seed, through a harness
with a known `abs()` defect on the ellipse path). So the retune had two
independent pieces of favourable evidence and **no admissible one**.

**Verified.** Only arithmetic and code reading; there is no measurement in this
session and nothing here should be read as one.

- **The 15° turn ceiling binds at 10 m, not at the short cells.** From
  `DIRECTION.md`'s medians, the recovered raw turn at 10 m is ~30.9°, so
  `w = 0.75` commands +14.8° over Eq (2.32) (just inside) and `w = 0.80`
  commands +17.7° (out). At 4 m and 3 m the same `w` costs only +10.2 and
  +7.3°, because the cone already forces a large turn there. Predicted, not
  measured — the selection uses the tuning run's own medians.
- **`_turns_from_bounding_lines_ch2` is shared** between `_twelve_planes` and
  the optimal-plane path, so a global change to Eq (2.32) moves the
  **3DVO-Dyn** column too — although the thesis lists the dynamics heuristic as
  contribution 3 of *I-3DVO*, which the Jenie [27] baseline does not have. The
  archived Matlab shares the code; the thesis text does not share the
  contribution. The criterion scopes the claim to the I-3DVO column and reports
  3DVO-Dyn alongside, and fixes in advance that a comparable move there
  *weakens* the framing.
- **I-3DVO regenerates 0/0/0/11/70/500** at 10/8/6/4/3/2 m
  (`results/table_2_2.json`), which is what the `eq232` arm must reproduce
  exactly — `DIRECTION.md` achieved exactness with this wrapper, so exactness is
  demanded rather than agreement within noise.

**The three readings fixed in advance that will constrain the wording**, because
they are the ones most likely to tempt a favourable rewrite later:

- **Degeneracy.** If the `always90` control (`w = 1`) is not significantly worse
  at *any* cell, the finding is "abandon minimum turn", not "retune". A `w` may
  only be called tuned if turning further measurably costs something.
- **Mechanism.** If a `floor` control (`turn' = max(|turn|, T)`) matches the
  retune everywhere, the blend's proportionality to the raw turn carries
  nothing, and the simpler rule is the finding.
- **Improvement or reconstruction.** Table 2.2 prints **0** at 4 m and 3 m where
  this box regenerates 11 and 70. If `w*` brings the I-3DVO column into
  agreement, the honest reading is at least as much that the archived Matlab is
  again *near* rather than identical to what produced the published numbers —
  the D6 / M4 / M7 pattern for a third time — as that anything was improved.
  `w = 0.5` is what the thesis prints, so any `w* != 0.5` is unattested.

**Next.** Build the tuning harness and run it (item **0--**). The criterion is
frozen; do not edit it to fit what the tuning run returns.

## Session 2026-08-04 (can `t_settle` choose the turn angle? evaluated)

**Did.** Evaluated the owner's proposal to feed `ANISOTROPY.md`'s precomputed
settling table into Eq (2.32)'s turn choice, "to ensure the target can be
cleared". Write-up `results/chapter2/T_SETTLE_HEURISTIC.md`; the five scripts
behind it were written as scratch and are now committed to
`results/chapter2/`. **Exploratory — no criterion fixed in advance, no law
changed, no reproduced table moved.**

**Why.** `## Next` item 0- left the direction open with its kill reading fixed
but unrun. This answers the part of "if this is taken further" that does not
require building anything.

**Verified.**

- **The clearance-gate reading is infeasible.** Holding `phi` at the law's own
  choice and scanning turn magnitude 45–90°, the *best available* turn at
  `d_sens = 3 m` is still late against `t_budget` in **52 %** of encounters
  (Eq (2.32): 72 %). At 4 m, 32 % against 48 %. A gate has nothing to switch to.
- **The anisotropy's sweet spot is unreachable.** Turns below 45° are commanded
  in **0–2 %** of encounters at every `d_sens` — the cone forbids them, not just
  the floor. And the escape verticality distribution (p10/med/p90 =
  14.0/50.5/79.6) is **identical at every sensing range**: `phi` is a property of
  the encounter, not of `d_sens`.
- **The settling-optimal turn is consistently LARGER than Eq (2.32)'s**, which
  is the opposite of what `ANISOTROPY.md`'s licensing paragraph anticipated.
- **The 90°-straight-up cell re-verifies** (0.595 s, no dip-and-re-exit, unlike
  90° down and 90° horizontal which both do) and sits on a ridge across 70–90°
  of turn — **but the ridge is confined to within ~10° of vertical and the law
  never sits there.** Bucketed over the law's own 3 m escapes, overturning
  60°→90° costs **+0.34 s** in horizontal planes (28 % of the population) and
  buys only −0.11 / −0.05 s in diagonal / vertical ones. **The correction's sign
  flips with the plane**, so a single retuned constant is not the optimum.
- **Eq (2.32) is undertuned by its own logic.** Generalising it to
  `turn' = (1−w)|turn| + w·(π/2)` (`w = 0.5` is Eq (2.32) exactly), `n = 60`,
  RNG reset per arm so the comparison is paired: collisions **12/60 → 2/60 at
  3 m** and **2/60 → 0/60 at 4 m** at `w = 0.75`. The `w = 0.5` arm reproduces
  the baseline in-harness (12/60 against `table_2_2.json`'s 70/500; 2/60 against
  11/500).
- **`ANISOTROPY.md`'s pre-registered kill reading fired, in its favour.**
  `w = 0` — Eq (2.32) removed — collapses 3 m to **38/60** and 4 m to 9/60. So
  `eps` is an **achieved-miss margin**, and §2.2's dynamics justification is not
  what earns it.
- **No arm recruited contribution 2**, checked rather than assumed: the
  `abs(turn) > pi/2` clause in `_turns_from_bounding_lines_ch2` is inert under
  Eq (2.32) and live at `w = 0`, where it would have incremented `k`. Measured
  **0/60 firings, max `k` = 1 in all six arms**. This is the mechanism that
  killed the lag margin, and it did not recur.

**Not established, and the document says so.** The `w` sweep does **not**
validate the `t_settle` idea: a larger turn improves settling time and geometric
miss simultaneously and nothing here separates them; `w → 1` is a degenerate
always-90° limit that any turn-raising rule would win on; and the gain appears
in horizontal planes too, where overturning makes settling *worse*.

**Next.** See `## Next` item 0-.

## Session 2026-08-02b (the response anisotropy, measured)

**Did**

1. **Asked whether Eq (2.32) could be replaced by a direction-resolved response
   table** — the user's proposal: characterise the quadrotor's step response by
   direction, then combine that with the minimum turn so the law knows a priori
   which escapes are cheap, rather than overturning every escape by the same
   rule. Built `sim/experiment_anisotropy.py`; wrote
   `results/chapter2/ANISOTROPY.md`.
2. **Established first that this is not direction B repeated.** The lag margin
   died by a specific mechanism — inflating `rpz` widens `α_vo` and pushes the
   conic hyperbolic. A direction *cost* reorders candidates inside the feasible
   set and never touches `rpz`, so it cannot fire that mechanism. Same
   motivation, no shared mechanism.
3. **Expected the anisotropy to be a two-number property and it is not.**
   `vx` and `vy` are the same PID `(7,0,2)` with `Ixx == Iyy`, so the *axes* are
   isotropic by construction — but the measured cost is non-monotone in the
   clock angle, with the diagonals the worst cells. Isotropic axes do not make
   the cost separable.

**Why**

Eq (2.32) is a margin for the ownship's transient paid in turn angle, with the
vehicle's actual response appearing nowhere — and §4.3.2 already calls the
resulting 45° floor over-conservative against an RL agent that resolved the same
conflict class with 23°. If the response is strongly direction-dependent, the
constant is leaving something on the table; if it is not, the heuristic's
crudeness is not costing anything and the direction is dead cheaply.

**Verified**

- **Anisotropy is real and large, and concentrated below the floor.** Time to
  settle within 0.1 m/s: a 15° vertical escape 0.210 s against 1.310 s
  horizontal (**6.2×**), 30° is 2.6×, and by 45° the two are within 2 %. So the
  exploitable region is exactly where Eq (2.32) forbids the law to go.
- **Both statistics were checked for artifacts before being quoted, and both had
  one.** The 1/e statistic makes big horizontal turns look *faster* (normalising
  by a larger initial error). The absolute statistic, scored on **first**
  crossing, does the same to the four 90° cells that dip inside 0.1 m/s and come
  back out — horizontal 90° reads 0.535 s instead of 2.360 and would have looked
  like one of the fastest cells when it is the slowest. `t_absolute` is
  therefore **settling** time. Response shape was traced first: monotone, no
  overshoot above the initial error.
- **D2's physics premise fails at these speeds.** Up and down from hover are
  identical to the timestep (0.245 / 0.520 s); collective sits at 9.81 ± 3 N, so
  neither the 0 N floor nor the 30 N ceiling is reached. §3.3.4's separate
  argument for upward-only is untouched. **Do not over-read this into general
  up/down symmetry**: ±90 agree to the timestep at 15/30/45° but split 0.595
  against 2.120 s at a 90° turn from forward flight, where killing 1 m/s of `x`
  while climbing tilts the thrust vector and the coupling differs in sign.
- **Horizontal is rate-limited, not first-order.** Peak roll setpoint pegs at the
  ±3 rad clamp for a **0.5° turn** (`k_p = 7` on a 0.009 m/s error commands 172°
  of roll); time-to-1/e is flat at 1.355 s from 0.5° to 15°, the signature of a
  rate limit. Hence no linear regime to linearise about horizontally, and
  `τ = 0.43 s` is one cell of this table rather than a vehicle constant.

**Next**

`## Next` item 0-. Nothing was scored; the discriminating cell, the
must-not-regress cells and the kill reading are all fixed there in advance.

## Session 2026-08-02 (the directions were run; three died; one result survived)

**Did**

1. **Ran the lag-margin sweep** (`## Next` item 0, built last session and never
   run). `n = 200` per cell, 1016 s, `results/chapter2/lag_margin.json`, written
   up in `results/chapter2/LAG_MARGIN.md`. Applied `DIRECTIONS.md` §2's
   pre-registered reading verbatim.
2. **Settled `ClearPath`** (item 0b) against the full text of UNC tech report
   09-006, the SCA version being paywalled and the ACM/EG/ResearchGate/academia
   copies all refusing. Added `durand2018csorca` to `references.bib`, verified
   against the open ENAC HAL copy. Both written into
   `results/multi/literature.md` with quotations.
3. **Built `multi/dynamic_stream.py`** — the rigid-body ownship in converging
   traffic, which no runner combined — and **`multi/experiment_margin_rate.py`**,
   the margin question at `N > 1` with the *decision rate* as the second axis.
   `results/multi/MARGIN_RATE.md`, plus a sparse-density repeat.
4. **Built `multi/exact.py`** — direction A's exact-in-azimuth solver — and
   `multi/experiment_exact.py`. `results/multi/EXACT.md`.
5. **Wrote `results/multi/MARGIN_CRITERION.md` before the harness existed**, then
   **amended it before any row existed** when its own bracket check fired.
6. Corrected a **wrong row** in `paper/README.md`'s claim table (see Verified).
7. 21 new tests (`tests/test_exact.py`, `tests/test_dynamic_stream.py`).

**Why**

- *The decision rate had to become an axis.* The `N = 1` experiment holds
  Chapter 2's `ode4.m` gate, which commands one escape per run; the `N > 1`
  harness ran at 20 Hz. Those are the two ends of one axis and comparing them
  as if they were one condition would have confounded the margin with the rate.
  A calibration run showed the applied margin at 20 Hz is a sixth of the
  smallest constant it was to be tested against, which is what forced the
  redesign — and it happened before any collision was scored, which is the only
  reason the redesign is legitimate rather than a rescue.
- *The criterion's superseded text is left standing unedited.* The amendment is
  additive and says "where the two disagree, §A wins". The audit trail is the
  point; a criterion that can be silently rewritten is not a criterion.
- *`select_verified` rather than replacing `policy.select`.* The published
  tables depend on `select` being bit-identical at `speed_gains=(1.0,)`. The
  hybrid lives in `exact.py` and pays for the exact search only on rungs the
  lattice gave up on.

**Verified**

- **Direction B is dead at `N = 1`.** `d_sens = 10 m` — the cell §2 named as
  discriminating — is flat at zero in every arm, so by the rule fixed in advance
  there is **no evidence for scaling**. `const 0.75 m` matches or beats the best
  lag arm at every distance. At `d_sens = 4 m` the baseline collides **1/200**
  and *all eight* margin arms are worse (3–7). Mechanism, and it was not on the
  section's list of ways to die: a margin widens `α_vo`, pushes the conic
  hyperbolic and hands the encounter to Eq (2.30) — `gain_runs` at 3 m goes from
  **0** in the baseline to **113** at `τ = 0.50`.
- **The `n = 200` validity gate passes bit-identically** — 1 against 1 at 4 m,
  27 against 27 at 3 m, `gain_runs` 0/0 — so the baseline arm *is*
  `monte_carlo.run_cell` reached by another path. Checked before interpreting
  anything, as §2.4 required.
- **Direction B is dead at `N > 1`, and so is the hypothesis that replaced it.**
  Both kill conditions of `MARGIN_CRITERION.md` §A fired. (i) At 20 Hz the arms
  run 80 → 1, so they do not converge and the substitution finding — written
  into the criterion by this session, hours earlier — is **wrong**. (ii)
  `const 0.50 m` matches or beats `scaled τ = 0.43` at every rate, so the
  scaling claim dies in §6.5's own words: decoration.
- **The surviving result: margin and re-planning are complements.** At the
  sparse density, where nothing saturates: no margin at 20 Hz **36/80**,
  `margin = 0.5` commit-once **80/80**, both **0/80**. Re-planning alone helps
  and is not enough; a margin alone does not help at all. Repeated at moderate
  density (80/80, 80/80, 1/80).
- **A row of `paper/README.md` was wrong and is corrected.**
  "The rigid-body ownship does not defeat it, if it re-plans" (0/480) — the
  measurement stands, the attribution did not. `experiment_dynamic_ownship`
  runs at the default `margin = 0.5`; the margin was doing the work and the
  re-planning was taking the credit.
- **The composition prediction held, and then generalised.** A margin empties
  the feasible set in 19/80 runs; the speed ladder brings that to 1/80 and
  improves collisions 7 → 1 rather than trading them back. Run again on the
  *constant* margin (the gap flagged as "a reviewer will ask"), the ladder is a
  **strict improvement on every axis**: with `const 0.50` it takes infeasible
  cycles 14/35/30 → **0** at 20/4/1 Hz and residual collisions 1/0/2 → **0**, at
  a slightly *smaller* median turn and *larger* clearance — and at the sparse
  density, where it is not needed, the two arms are identical to four decimals.
  **The default is deliberately not changed**; `speed_gains=(1.0,)` is
  bit-identical to the pre-ladder behaviour the published tables rest on.
- **Direction A: condition 1 passes, condition 2 fires.** The arc decomposition
  disagrees with dense sampling on **0 of 400,000** samples; a 65536-point
  lattice never beats the exact solver at any `N` from 1 to 32. But it buys
  **0.02–0.08°**, not the lost prototype's 1.10° — the prototype was measuring
  against a version of itself that dropped double roots — and it is **9.2× to
  24.7× slower**. The fallback claim is unsupported too: **0** spurious empty
  feasible sets in 900 encounters.
- **A real bug was found by testing, in the exact solver**, and its diagnosis
  was wrong first. Companion-eigenvalue roots of a double root return as a
  conjugate pair with a small imaginary part, so an `imag == 0` filter dropped
  them; an intruder inside `rpz` makes `cos α = 0`, turning the quartic into a
  perfect square where *every* root is double. The symptom was the fine lattice
  beating the "exact" solver by 1–2°, and the plausible diagnosis — too coarse a
  turn-angle scan — **appeared to work**, because quadrupling the scan fixed
  every case. Only fixing the roots showed the scan had never been at fault:
  180 steps and 720 now agree exactly, so `THETA_STEPS` went back to 180.
- **`ClearPath` does not admit a fixed-speed constraint**, on four counts quoted
  in `literature.md`. `CSORCA` is planar and its own future work is vertical
  manoeuvres *not* combined with horizontal ones.

**NOT verified / open**

- **`min_separation_p5` in `experiment_margin_rate` is computed over collided
  runs too**, which `CLAUDE.md` explicitly warns against — a collided run is cut
  off at `rpz`, so its minimum is always ≈ `rpz`. The column is meaningful only
  in the low-collision cells and is used only there. Recompute over survivors
  before quoting it anywhere else.
- **The constant bracket spans the scaled arm's mean but not its peak.** §A set
  the rungs from a one-run calibration (`μ_max ≈ 0.12 m`); the population's is
  1.15 m. This cannot rescue the scaled arm — the constants that beat it are
  *smaller* than its peak — but it is a shortfall against the criterion's own
  wording and is recorded as one.
- **The moderate-density rate grid rests on a saturated baseline** (80/80). That
  is why the 2×2 was repeated at sparse. The dense and very-dense rows carry no
  comparison at all (69–80 of 80 in every arm) and are reported only for the
  turn-IQR trend.
- **The recommended configuration is recorded but not shipped as a default.**
  Moving `multi/policy.py`'s `speed_gains` to `(1, 2, 3)` would silently change
  numbers already in `paper/multi_intruder.pdf`. Whoever re-runs those tables
  owns that decision.
- **`select_verified` is a mechanism without a demonstrated need** — 0 spurious
  empties in the scoped population, ~4 % of reported empties in a much denser
  one. Do not present it as a result.
- **`sim/experiment_lag_offset.py` is still never run.** Much less interesting
  now, since the margin it would bound the error of is measured not to help.
- **Nothing was flown.** No SITL, no AAS, no hardware this session.
- **`paper/multi_intruder.tex` has not been rewritten** — it still presents the
  sphere search as its contribution. That is `## Next` item 0.

**Next** — see `## Next` above.

## Session 2026-07-27 (orientation + repo scaffolding)

**Did**

1. **Read the thesis end to end** — extracted with `pdftotext -layout` (104 pp → 3587
   lines) and read all five chapters plus the bibliography, not just the abstract and
   conclusion.
2. **Wrote `CLAUDE.md`** — working rules plus a ground-truth section holding every number
   a future session would otherwise re-derive from the PDF: the three contributions with
   their equation numbers, the two corrections to Jenie [27], Table 2.2, the flight-test
   tally, the RL agent results, and the reproduction config for all three chapters.
3. **Wrote this log.**
4. **Located every original artifact** by searching sibling repos, and recorded the
   inventory in `CLAUDE.md`.
5. **Asked the owner the direction question** (code / manuscript / both). Owner answered
   "something else" — **the specific direction is still pending** as of the end of this
   session.
6. **Committed the thesis PDF to git** (owner decision, 16 MB, one-time). Rejected
   `.gitignore` and Git LFS: it's the immutable reference document for the whole repo and
   a fresh clone should carry it.

**Why**

- *Ground-truth facts in `CLAUDE.md` rather than "go read the PDF":* the PDF is not
  searchable from a tool call and re-extracting costs a session's attention every time.
  The numbers that constrain a reimplementation — especially the two corrections to
  Jenie [27] — are exactly the ones a rewrite silently drops.
- *One file for spike log + handoff:* `android_party/game/SPIKE_LOG.md` calls itself a
  "cross-session handoff log". Two overlapping files would drift apart. Borrowed its
  structure (Status / Next / dated Did-Why-Verified-Next blocks) directly.
- *The validation gate:* android_party's hard rule is "no working Godot MCP → do no work,
  can't validate". The equivalent invariant here is **no reproduced baseline → no
  improvement claim**, because a thesis improvement measured against a printed table
  rather than a regenerated one is unfalsifiable.
- *Did not build hooks:* android_party enforces its log via `.claude/settings.json`
  SessionStart/Stop hooks. Not requested here. Available if wanted.

**Verified**

- Thesis text read in full from the `pdftotext` extract. Every number in `CLAUDE.md`'s
  ground-truth section was copied from that extract, not recalled.
- Artifact locations verified by `ls`/`find`/`grep` in each sibling directory, not assumed.
- **Two traps confirmed by reading the files, not by inference:**
  - `Linux_Testing/src/velocity_obstacle.py` carries the header `# Generated with SMOP 0.41`
    and `from libsmop import *` with Matlab 1-indexed `arange(1,3)` — it is a machine
    translation, and **not** what flew. The flown I-3DVO is hand-written inline in
    `main_virtual_intruder2.py` (`velocity_obstacle()`, `calculate_velocity_obstacle()`,
    `compute_elevation_and_azimuth()` + rotation helpers). The thesis says only that the
    algorithm "was re-written from Matlab to Python", which reads as one path; there are two.
  - `../MAVSDK-Python/` is a plain upstream clone — `grep` for `3DVO`/`dsens`/`collision`
    across its `.py` files returns nothing. It is a dependency, not thesis work.

**NOT verified** (do not treat as established):

- Nothing was run. No Matlab, no PX4, no training. The reproduction config in `CLAUDE.md`
  is transcribed from the thesis, **not** confirmed against the actual scripts.
- Whether `../TonySimulinkCode/` still runs at all — Matlab availability on this box
  is unchecked.
- Whether the `DQN.zip` / `PPO*.zip` weights load against the installed SB3 version.
  Serialized SB3 policies from 2021 frequently do not.
- Which of the two `main_virtual_intruder*.py` scripts produced which flight-test dates.

**Next** — see `## Next` above.

## Session 2026-07-27b (direction resolved; Stage 1: `i3dvo/` core + golden harness)

**Did**

1. **Owner set the direction mid-session:** consolidate the code from the two sibling
   folders into this repo, cleaned, essentials only. MAVSDK flight code named as the piece
   that matters.
2. **Read the three implementations end to end** and found the central problem: the
   avoidance law exists **three times** — `TonySimulinkCode/velocity_obstacle.m`,
   `Linux_Testing/src/main_virtual_intruder2.py` (a 400-line method with nested function
   defs), and a third pasted into `gym-pybullet-drones2/.../VelocityAviary.py:661+`.
3. **Built the golden regression harness FIRST, before refactoring** — the flight logger
   dumps `Results[...]` = `[turn_upper, turn_lower, phi]` and `VO[...]` = 400 curve samples
   per run, which is a recorded state -> output mapping from the code that actually flew.
4. **Wrote `i3dvo/`**: `geometry.py`, `velocity_obstacle.py` (`Params`, `Cone`,
   `buffer_velocity`, `is_collision_imminent`), `avoidance.py` (`optimal_plane`,
   `classify_conic`, `escape_velocity` -> `Solution` carrying the diagnostics the logger
   recorded). Pure numpy; no asyncio, no MAVSDK, no simulator.
5. **Wrote 55 tests** — `tests/test_golden_flight.py` (replays the logs) and
   `tests/test_avoidance.py` (properties: Eq 2.1-2.3 closed forms, the 45-degree heuristic
   floor, escape leaves the VO, speed preserved at k=1, gain cap, and the D8/D12 defects
   asserted so nobody silently "fixes" them). Plus `pyproject.toml` and a real README.

**Why**

- *Golden harness before refactor:* CLAUDE.md's invariant is "no reproduced baseline, no
  improvement claim". Without a numeric target, a 400-line method rewritten into modules is
  indistinguishable from a broken one. This turned out to matter — see Verified.
- *Port what flew, not what the thesis says:* the 25/27 result validates the flown code.
  Twelve divergences (D1-D12) are catalogued in CLAUDE.md instead of being silently
  normalized. D1 (the whole law runs inertially, though §2.1.2 describes a body frame) would
  have been very easy to "clean up" into different numbers.
- *`Solution` returns diagnostics, not just `v_target`:* that is precisely what makes the
  logs usable as a regression target.

**Verified**

- **55/55 tests pass** (`python3 -m pytest tests/ -q`).
- **18 of 34 recorded runs reproduce bit-exactly at 1e-9** — all three logged scalars *and*
  all 400 VO curve samples. The 16 non-reproducing runs are exactly those the campaign
  annotated "no trigger" / "did not engage" / "no data" / "weird"; under the port they
  correctly produce no engagement.
- **The archived source is NOT the code that flew.** The port initially missed the logs.
  Root-caused by least-squares inverting the ellipse formula for the intruder velocity that
  produced a logged curve (residual **3e-15**, so the geometry was already exact) and
  recovering `w*delta_t = 0.1`. Every surviving script says `w = 2`. Git confirms the file
  was edited the day *after* the last flights (`4b6f145`, 2021-08-18: removed a `1.3*` turn
  gain, changed the velocity tolerance 0.04 -> 0.25). 13 golden runs need `w=1`, 5 need `w=2`.
- **Coverage gap found:** all 18 reproducible runs cut an **ellipse**. The HYPERBOLA and
  PLANE branches — the thesis's actual short-sensing contribution — have **zero** recorded
  coverage. This raises the priority of the Chapter 2 Monte Carlo port.
- **New defect found by testing (D12):** `optimal_plane` divides by `sin(theta)`, so a
  perfectly level encounter is singular; numpy returns `±pi/2` silently rather than raising,
  collapsing the "optimal" plane to a fixed vertical plane regardless of azimuth. Level
  encounters are the common urban case. Not mentioned in the thesis.
- Aug 12 and Aug 5 flight folders contain **only** PX4 `.ulg` files — the custom text logger
  was written mid-campaign (commit `a35ffb9`, 2021-08-12), so only Aug 17 has golden data.

**NOT verified**

- No MAVSDK, PX4, Gazebo, PyBullet or Matlab was run. Stages 2-4 are untouched.
- The `v_target` column of the logs (a per-step trace) is not yet used as a regression
  target; only the end-of-run `Results` and `VO` files are.
- Whether `w=1` was a deliberate mid-campaign change or an uncommitted edit is unknown.

**Next** — see `## Next` above.

## Session 2026-07-27c (Stage 2: `flight/` — the MAVSDK layer)

**Did**

Replaced the 865-line `main_virtual_intruder2.py` with four modules totalling ~330 lines:

- `flight/intruder.py` — `VirtualIntruder`, a constant-velocity point mass. Constructed
  from *(collision point, offset, time-to-collision)* rather than from a velocity, because
  that is how Table 3.3 specifies a run and how the log directories are named
  (`InitPos[13 -2  7]`).
- `flight/recorder.py` — `RunRecorder`, writing the **same 21-column layout** plus
  `Results`/`VO`. Deliberately unchanged so 2021 and future runs stay comparable and the
  golden harness keeps working on both.
- `flight/mission.py` — `ScenarioConfig` + `AvoidanceMission`: connect, engage offboard,
  two telemetry observers, accelerate onto the collision course, then the avoidance loop.
  Calls `i3dvo.escape_velocity`; no algorithm here.
- `flight/run_scenario.py` — CLI (`python3 -m flight.run_scenario --intruder 13 -2 7
  --dsens 15`), with test-case 1-18 vs 19-23 timing exposed as flags rather than edited
  in source.

**Why**

- *`try/except OffboardError` removed*, per the user's global no-try/catch rule. PX4 needs
  a set-point stream before offboard will engage, so the mission now sends a neutral
  set-point, calls `start()`, and **confirms with `is_active()`** — an explicit state check
  rather than exception handling, and a better check besides: it catches silent
  non-engagement, not just a raised error.
- *Dropped without replacement:* the dead `drone_id` list and multi-vehicle TODO scaffolding,
  the entirely commented-out second-vehicle telemetry path, the ulog download helpers
  (PX4 logs are pulled with standard tooling), the hardcoded
  `/home/anthony/.../src/logs/` path, and the matplotlib debug plotting inside the control
  loop.
- *`velocity_tolerance` kept as a config field* rather than hardcoded: it is 0.04 for test
  cases 1-18 and 0.25 for 19-23, and the change is one of the post-campaign edits git shows.
- *`buffer_rate` defaults to 1.0* here, since that is what reproduces most of the 2021 logs
  — but it is a flag, because the question is open (see `## Next` item 3).

**Verified**

- **63/63 tests pass.** Eight new ones cover the intruder model (arrives on time, starts
  where placed, constant velocity, offset constructor) and the recorder (21-column layout
  with the column map asserted, diagnostics round-trip, disengaged runs write no `Results`
  — which is what the campaign's "no trigger" directories look like).
- `flight/` byte-compiles; `ast` confirms **zero `Try` nodes**, and grep confirms no
  `except` anywhere in `i3dvo/`, `flight/` or `tests/`.
- `mission.py` imports MAVSDK, so it is deliberately not imported by `flight/__init__.py`
  — `intruder` and `recorder` stay testable without the dependency installed.

**NOT verified**

- **`mission.py` has never been run** — no vehicle, no SITL, no `mavsdk` package installed
  on this box. It is a restructuring of code that flew in 2021, not validated flight
  software. Anything beyond a SITL run before the next real flight would be reckless.
- The control-loop timing (queue-driven at 20 Hz telemetry) is structurally the same as the
  original but has not been timed.

**Next** — see `## Next` above. Stage 3 is `rl/`.

## Session 2026-07-27d (Stage 3: `rl/` — the reinforcement-learning problem)

**Did**

Replaced the 1053-line modified `VelocityAviary.py` with four modules (~430 lines):

- `rl/scenario.py` — **the whole problem definition, dependency-free**: `ScenarioConfig`
  (Section 4.2 setup, plus `second_agent()` for the Section 4.4 variant that lifts the
  intruder off the goal plane), `observation` (Eq 4.2), `turn_matrix` (Eq 4.3, Table 4.2),
  `reward` (Eq 4.5), `termination` (Section 4.2.5's four criteria + the undocumented fifth),
  `may_act` (the settle gate), and the observation bounds.
- `rl/env.py` — a ~110-line gym env that **subclasses upstream `VelocityAviary`** rather
  than vendoring a fork of it, overriding only the six methods that carry thesis content.
- `rl/train.py` — DQN with Table 4.1's hyperparameters (SB3 defaults except
  `exploration_fraction` 0.1 -> 0.4) and `net_arch=[256]*4`.
- `rl/evaluate.py` — the Section 4.3.2 metrics.

**Why**

- *Problem definition split out from the simulator:* in the original, the reward,
  termination rules and action mapping were interleaved with PyBullet plumbing and about
  fifteen commented-out reward experiments, so they could only be exercised by launching a
  training run. As pure functions they are unit-testable, which is how D13 was found.
- *Subclass upstream, don't vendor:* the 1053-line file was ~90% unmodified upstream code.
  Only six methods carried thesis content. Keeping the fork would have meant re-reviewing
  upstream boilerplate forever.
- *Added periodic checkpointing to `train.py`* — the one change made deliberately rather
  than faithfully. Section 4.3.1 records that the best agents (2.5M and 3.5M steps) were
  lost because only the 5M-step weights were kept, and recommends exactly this. Called out
  here because it is a behaviour change, not a port.
- *`evaluate.py` counts episodes, not wall-clock time.* The thesis evaluated "over six
  hours of wall-clock time", which is not reproducible on different hardware.

**Verified**

- **85/85 tests pass.** 22 new tests over `rl/scenario.py`: the Eq (4.2) observation
  layout element by element, the turn matrix (direction, exact 3-degree step, speed and
  altitude preserved, bad action rejected), the reward (sign, magnitude equals distance
  closed, the 10-point bonus), all five termination outcomes plus their precedence, the
  intruder spawn boxes for both agents, and observations staying inside the declared `Box`
  at all eight corners of the spawn volume.
- `rl/` byte-compiles. Repo still contains **zero** try/except (the original
  `_preprocessAction` had a bare `except:` swallowing everything).

**Found while testing (new divergence D13)**

§4.2.3 states Eq (4.4) as a **0.01 m/s** gate on the velocity error before the agent may
act again. The code that trained both agents gated on the **angle** between current and
target velocity converted to **degrees**, at the same numeric 0.01 — a dimensionally
different and ~175x tighter condition. The m/s form is present but commented out. This is
the gate behind the thesis's "effective turn is 1.15 degrees, not 3" remark, so it bears
directly on the agent's agility and on any attempt to fix that defect.

**NOT verified**

- **`rl/env.py` has never been run.** pybullet, gym and stable-baselines3 are not installed
  here. The env class, the training script and the evaluation script are all unexecuted.
- The upstream `gym-pybullet-drones` checkout in `../gym-pybullet-drones2/` is from 2021 and
  uses the old `gym` API; modern SB3 expects `gymnasium`. Whether `env.py` composes with
  either is untested — see `## Next` item 2.
- No agent has been retrained, so none of the thesis's RL numbers have been reproduced.

**Next** — see `## Next` above. Stage 4 (`sim/`) is the only stage left.

## Session 2026-07-27e (safety fix D14, short-sensing coverage, 29 more golden runs)

**Did**

1. **Found and fixed a NaN-command bug (D14)** in the speed-up loop.
2. **Wrote `tests/test_short_sensing.py`** — behavioural coverage for the HYPERBOLA and
   PLANE branches, which had none.
3. **Discovered 32 more recorded runs** in `Linux_Testing/Simulation results/IRIS/` — Gazebo
   SITL, in the *identical* `InitPos`/`Results`/`VO` format. 29 reproduce exactly. The
   golden harness now spans two roots; total exact reproduction is **47 of 66**.
4. **Escalated RuntimeWarning to an error** in pytest and tightened the VO-clearance test.

**Why**

- *D14 is fixed, not reproduced* — the only place the port deliberately departs from what
  flew. Everything else is faithful because the flight results validate it; this one would
  have had `flight/mission.py` send `set_velocity_ned(nan, nan, nan)` to a real aircraft.
  Reproducing it faithfully in something presented as cleaned-up flight software would be
  indefensible. Safe degradation is `engaged=False` + hold the previous target, flagged as
  `Solution.degenerate` so it is logged rather than lost.
- *Coverage before dynamics:* the branch is chosen by `classify_conic`, which is pure
  geometry — so the short-sensing paths can be exercised with constructed encounters and no
  quadrotor model at all. That decoupled the coverage gap from the stage-4 port, and is
  what surfaced D14.
- *`filterwarnings = ["error::RuntimeWarning"]`:* the previous global `ignore` suppressed
  exactly the `invalid value in sqrt` / `divide by zero` signals that point at D12 and D14.
  Tests that deliberately feed degenerate geometry silence them locally instead.

**Verified**

- **151/151 tests pass**, with RuntimeWarning now an error.
- **D14 is real and reachable**, not theoretical: a direct probe of
  `_turns_from_bounding_lines(m_upper=0.2, m_lower=8.0, px=3.0, py=0.5, speed=1.0)` returns
  `turn_lower=nan`, and a random sweep hits an all-NaN `v_target` with `engaged=True` in
  **1 of 4000** short-range encounters — in the HYPERBOLA branch. Mechanism: when only one
  bounding line has a negative discriminant, its `sqrt` gives NaN, and the loop's guard
  `abs(turn_lower) > pi/2` is False for NaN, so the loop exits believing it succeeded.
- **All three conic branches are reached** by the constructed sweep (asserted, so the other
  branch tests cannot go vacuous), and the **speed-up gain k > 1 fires** — a path no
  recorded run exercises.
- **The buffer-constant story now has a clean explanation.** Every reproducible Gazebo run
  (dated 31 Aug - 3 Sep, *after* the campaign) needs `w=2`, matching the archived source;
  13 of 18 Aug-17 flights need `w=1`. With the 18 Aug commit in between, the reading is that
  `w` was 1 during the flights and 2 from then on. Asserted in
  `test_buffer_rate_splits_flights_from_simulations`.
- The VO-clearance test now checks against the **buffered** intruder velocity — the cone the
  law actually solves against. The previous version used the raw velocity, which is a
  strictly weaker claim and could have passed while the algorithm failed.

**NOT verified**

- Stage 4 (`sim/`) is still not started, so Table 2.2 has not been regenerated and the
  short-sensing branches still have no *numerical* comparison against the thesis.
- `MC_results/` turned out to hold only an empty `2021-04-20` directory under `intruder/`
  and `ownship/` — no usable Monte-Carlo golden data. Stage 4 will be best-effort against
  Table 2.2 rather than log-validated like stages 1-2.
- Nothing has been pushed to the remote.

**Next** — see `## Next` above.

## Session 2026-07-27f (Stage 4: `sim/` — the Chapter 2 Monte Carlo)

**Did**

Ported the Chapter 2 Matlab simulation into `sim/` (~700 lines across seven modules),
replacing `main.m` + `ode4.m` + `PIDFunc.m` + `update_pids.m` +
`y_dot_{dynamics,kinematics}_kinematics.m` + `initialization_MC.m` +
`collision_checker.m` + `find_fails.m`:

- `velocity_obstacle.py` — the **Matlab form of the avoidance law**, which is a
  different implementation from the one that flew.
- `pid.py` — `PIDFunc` plus the `update_pids` cascade (Table 2.1).
- `dynamics.py` — the 21-state rigid-body ownship and the 12-state kinematic one,
  both with a constant-velocity intruder; Spiri mass/inertia, 30 N thrust saturation.
- `integrator.py` — `ode4`, with the law, the collision check and the controller
  update inside the step loop in the order the original used.
- `scenario.py`, `monte_carlo.py`, `run_mc.py` — encounter generation, the Table 2.2
  sweep, and a CLI that records seed/machine/date and a Wilson interval per cell.

`quadrotor.m` (213 lines) turned out to be **pure plotting** — no dynamics — so it is
not ported. The `sweep` method (`main.m`'s `r_discr` × `theta_discr` brute force) and
the control-cost accumulator are also not ported: neither produces a thesis result.

**Why**

- *A second implementation of the law, deliberately.* The obvious move was to add
  variant flags to `i3dvo/`. Rejected: the Matlab differs from the flown code in **nine**
  places, several of which are not clean on/off switches, and threading them through
  `escape_velocity` would put the Chapter 2 path inside the module whose 47-run
  bit-exact reproduction is the repo's strongest claim. Instead `sim/` **imports** the
  shared geometry (cone, buffer, conic sampling, ellipse turn search, discriminant,
  hyperbola bounding lines) and writes out only the divergent policy. The flight path
  stays unconditioned. Tagged `M1`–`M9`; seven reproduced, two not.
- *Table 2.2's columns are paired, not independent.* All three columns at one sensing
  distance are given the same encounters. Matlab redrew per column; pairing reduces the
  variance of the column *difference*, which is what the table is read for.
- *`--runs` defaults to 20.* The 500 of Section 2.4 has to be asked for explicitly, so
  the command is a smoke test by default and a several-CPU-hour job only on request.

**Verified**

- **191/191 tests pass.** 41 new ones over the controller, the dynamics, the integrator
  and the law. Repo still contains **zero** try/except (checked by `ast`).
- **Table 2.2 regenerated on this machine**, `n_mc = 500` per cell, seed 20260727,
  776 s on 8 cores, 2026-07-27, numpy 2.2.6 / Python 3.10.12. Raw output in
  `results/table_2_2.json`. Collisions per 500, **measured** with a 95% Wilson interval,
  against the number the thesis **prints** — the two are never blurred:

  | `d_sens` | Kin measured | printed | Dyn measured | printed | I-3DVO measured | printed |
  |---|---|---|---|---|---|---|
  | 10 | 0 [.000,.008] | 0 ✓ | 0 [.000,.008] | 0 ✓ | 0 [.000,.008] | 0 ✓ |
  | 8 | 0 [.000,.008] | 0 ✓ | 0 [.000,.008] | 0 ✓ | 0 [.000,.008] | 0 ✓ |
  | 6 | 0 [.000,.008] | 0 ✓ | 4 [.003,.020] | 0 ✗ | 0 [.000,.008] | 0 ✓ |
  | 4 | 0 [.000,.008] | 0 ✓ | **245** [.446,.534] | **250** ✓ | 11 [.012,.039] | 0 ✗ |
  | 3 | 0 [.000,.008] | 0 ✓ | 493 [.971,.993] | 343 ✗ | 70 [.112,.173] | 0 ✗ |
  | 2 | 26 [.036,.075] | 10 ✗ | 500 [.992,1.00] | 500 ✓ | 500 [.992,1.00] | 9 ✗ |

  **12 of 18 cells** have an interval containing the printed value. **Every qualitative
  conclusion of §2.4.1 reproduces:** all three methods clean at long sensing; the
  dynamic 3DVO baseline collapsing once `d_sens < 6` m while the kinematic one stays
  clean (the thesis's "the transient time of the dynamics starts to play a role"); and
  I-3DVO far ahead of the 3DVO baseline exactly where the thesis claims — 11 vs 245 at
  4 m, 70 vs 493 at 3 m. The single most distinctive number in the table, 250/500,
  reproduces as **245/500**.
- **The attitude extraction round-trips to 1e-12** against a textbook `Rx·Ry·Rz`. This
  was the highest-risk transcription in the port: `i3dvo.geometry`'s `Rx/Ry/Rz` are the
  frame-rotation convention, the transpose of what Matlab's `rotm2eul(C,'XYZ')` assumes,
  and a sign error there would have degraded the controller silently.
- **The archived Matlab is not what produced Table 2.2**, established quantitatively in
  two places against the thesis's own numeric claims — not by preference:
  - **M7, no elliptical-plane filter.** §2.1.2 says the 3DVO baseline retains only
    elliptical candidates. Unfiltered, a plane that nearly contains the cone axis cuts a
    V of half-angle `alpha_vo` and escapes with an ~8° turn, so it always wins the
    `max(dot(Vr, v1))`. That gives turn angles ~0.9 rad from the optimal plane's where
    §2.4.2/Fig 2.10 require ~0.1, and collisions at `d_sens = 10` m where Table 2.2
    requires zero.
  - **M4, heuristic skipped on the hyperbolic first pass.** Eq (2.32) and Algorithm 1
    apply it in both branches. The archived first pass emits 5–45° turns — below
    Eq (2.32)'s own 45° floor, the floor §4.3.2 cites when calling I-3DVO
    over-conservative — and collided 8/30 at `d_sens = 4` m against 0/500.
  Same pattern as the flight code's buffer constant: the archived script is *near* what
  produced the published results, not identical to it.
- **The re-plan gate is the largest single lever in Chapter 2.** `ode4.m` consults the
  law only when `‖v − v_target‖ < 1e-5`. Measured: the dynamic ownship's velocity error
  decays with a ~1 s time constant and **never re-crosses 1e-5 inside the 15 s run**, so
  every dynamic run commands exactly *one* escape velocity and never corrects. The
  kinematic ownship re-plans every step — a second, undocumented difference between the
  Kin and Dyn columns on top of the dynamics. This is the Chapter 2 ancestor of Eq (4.4)
  (D13), and it has the same character.
- **D15 found and measured:** `main.m` gives I-3DVO ±3 m/s velocity-loop saturation and
  3DVO ±10, where Table 2.1 prints ±10 for both. ±3 is *better* — clamping the outer
  loop damps the attitude command. Pilot run (`n = 30`): 2/30 vs 11/30 collisions at
  `d_sens = 4` m. Any revision quoting Table 2.1 as the config for Table 2.2 is quoting
  the wrong number.
- **The controller matches Figure 2.9.** Engagement at ~8.3 s with `d_sens = 4` m, a
  single velocity step, transient settling over ~3 s, minimum separation ~1.6 m. All four
  reproduce.
- **`min_clearance` is measured over non-collided runs only.** A collided run is cut off
  the instant it crosses `rpz`, so its minimum separation is always ≈ `rpz` and means
  nothing; reporting it per cell would have been a number that looks meaningful and isn't.

**NOT verified / open**

- **Six of the eighteen cells do not reproduce**, and they are not scattered: every one
  misses in the *same* direction (more collisions than printed) and every one is at short
  sensing (`d_sens <= 4` m, plus 3DVO-Dyn at 6 m). One cause, not six — and the evidence
  points at the ownship's transient, not the algorithm:
  - **The law is right.** With a *kinematic* ownship, I-3DVO clears **0/500 at every
    sensing distance including 2 m**. The escape velocities are correct; what fails is
    getting to them in time.
  - **The controller matches Figure 2.9** — the one published response curve. Engagement
    at ~8.3 s with `d_sens = 4` m, a single velocity step, ~3 s settling, ~1.6 m minimum
    separation: all four reproduce.
  So the gap is bounded from both sides, and it is an open question about the original
  rather than an unfinished port. The arithmetic suggests the 2 m I-3DVO cell may not be
  reachable at all with the Table 2.1 cascade as written: ~1 s velocity time constant
  against ~0.9 s from detection to closest approach, needing ~1 m of miss. **Stated as a
  measurement plus a physical argument, not as a claim that the thesis is wrong** — the
  next session should settle it before it is written down anywhere but here.
- Re-planning every step (`replan_gate=np.inf`) does **not** fix the table — it makes the
  3DVO-Dyn baseline far *better* than Table 2.2 reports (2/40 against 250/500 printed at
  `d_sens = 4` m) while still missing I-3DVO's 9/500 at 2 m. Both pilot runs at `n = 40`.
- No Matlab was run. There is no Chapter 2 golden data on disk (`MC_results/` holds only
  empty directories), so this stage is validated against the thesis's stated properties
  and printed table, **not** against recorded output like stages 1–2.
- The RNG stream is numpy's, not Matlab's, so individual encounters do not correspond.
  Only ensemble statistics are comparable.
- Nothing has been pushed to the remote.

**Next** — see `## Next` above.

## Session 2026-07-28 (code-quality pass; three thesis citations corrected)

**Did**

1. **Promoted the shared geometry to a public contract.** `sim/velocity_obstacle.py`
   was importing six underscore-prefixed names from `i3dvo.avoidance`
   (`_conic_curve`, `_turn_circle`, `_heuristic`, `_ellipse_turns`,
   `_bounding_lines_hyperbola`, `_discriminant`). That module's own docstring calls
   them "the geometry the two implementations provably share" — so they were never
   private, just undeclared. Renamed to `conic_curve`, `turn_circle`,
   `dynamics_heuristic`, `ellipse_turns`, `hyperbola_bounding_lines`,
   `discriminant`, exported from `i3dvo/__init__.py` under a labelled section, and
   stated in both module docstrings that changing a signature there changes
   Chapter 2's numbers. What stayed underscored is flown *policy*
   (`_bounding_lines_plane`, `_line_circle_turn`, `_turns_from_bounding_lines`).
2. **De-duplicated the line/circle intersection.** `_line_circle_turn` (flight) and
   `_line_circle_turn_ch2` (Chapter 2) carried the same four-expression solution of
   Eqs (2.26)-(2.29) verbatim. Extracted as `line_circle_intersection`; each caller
   keeps its own sign, `arctan`/`arctan2` and heuristic conventions, which is where
   the two genuinely differ.
3. **Corrected three docstrings that cited the thesis incorrectly** (details below).
4. **Removed dead code**: `inertial_to_body` and the `Ry`/`Rz` that existed only to
   serve it — nothing in the repo called any of them; a dead `vx`/`vy` zero-init in
   `conic_curve`; and `_line_circle_turn`'s two return values that every call site
   discarded.
5. Merged the identical PLANE/HYPERBOLA tails in `sim._compute_vr`; gave
   `ellipse_turns` non-shadowing names and hoisted a distance array it computed
   twice; declared `AvoidanceMission.collision_point` in `__init__`.

**Why**

- *`inertial_to_body` is not merely unused, it is a trap.* Divergence D1 records
  that the flown code built exactly such a transform, rotated the states through
  it, and then never used the result — which is why the whole law runs inertially.
  Leaving an unused body-frame rotation in `geometry.py` invites a future session
  to "wire it up" and silently change every number. Removed, with the reason
  written into the module docstring so it is not re-added.
- *Renames over behaviour changes.* CLAUDE.md's D1–D15 and M1–M9 are deliberate;
  "make it match the thesis" cannot mean moving the numerics toward the thesis
  text, because the flown behaviour is what the 25/27 flight results validate. So
  this pass changed names, structure and documentation only — and was checked to
  have changed nothing else.

**Verified**

- **191/191 tests pass**, including the 97 golden tests, which do run here (they
  read the 2021 logs from their default paths — `I3DVO_FLIGHT_LOGS` is unset and
  they did not skip). Repo still contains **zero** try/except, checked by `ast`.
- **The refactor is numerically inert, and this was checked properly rather than
  inferred from a green suite.** The golden logs only cover the ELLIPSE branch, so
  passing tests would *not* have caught a shift in the hyperbolic or V-shaped
  paths — which is exactly where the de-duplication landed. Built a fingerprint
  (`scratchpad/fingerprint.py`) over 13,500 solver records: 4,500 encounters × the
  flight law and both Chapter 2 methods, recording `conic, engaged, degenerate,
  gain, phi, turn_upper, turn_lower, turn_angle, v_target` and a curve checksum at
  full float repr, plus 9 `run_cell` Monte-Carlo cells end to end. Coverage per
  sweep: 1904 ellipse, 138 hyperbola, 24 plane, plus degenerate and `k > 1` cases.
  Before vs after: **every record identical**, not `allclose`.
- **The thesis's two corrections to Jenie [27] land differently in the code, and
  only one is present literally.** Checked numerically, not by eye:
  - *Eq (2.14)'s `cos φ sin θ_oi` second term:* **present verbatim.** The
    denominator matches Eq (2.14) as printed to **3e-16** and differs from the
    uncorrected `cos φ sin ψ_oi` form by **O(1)**.
  - *Eq (2.13)'s negative sign in front of the fraction:* **not present
    literally** — the code computes `a_c = num/den` where the thesis writes
    `a = −num/D`. **This is not a dropped correction.** It composes with D9
    (`elevation_azimuth` negates `delta_z`, `D_vo` carries `−sin θ`), and the
    composition is what is right. Discriminating measurement: an ellipse cuts
    one nappe of the double cone, so its sign is unambiguous — as written, the
    section lands on the **forward** nappe (the half that is the actual
    obstacle) in **2837 of 2965** random elliptical encounters, and negating
    `a_c` to match Eq (2.13) literally inverts **every one** of them. So the
    literal reading would be wrong here and the code is right.
  - **Open, small, and recorded rather than smoothed over:** the remaining
    **128 (4.3%)** land on the backward nappe as written. All are *closing*
    encounters, so D7 does not explain them. Whether that is a genuine
    geometric case or a defect is untested.
- **Both conic branches are exact, and are the same curve.** Every sample of both
  branches lies on the VO cone and in the avoidance plane to **2e-14 rad** (checked
  coordinate-free, against the definition "cone ∩ plane", so it is immune to the
  OCR damage in Eqs (2.8)/(2.11)). The branches differ only in the sign of
  `tan α_vo`, which is exactly `β → β + π`: they agree to **6e-11** on a grid
  aligned to the shift, and to **0.0** under an explicit `α → −α` substitution.

**Three thesis citations were wrong and are now fixed**

- `conic_curve` claimed the elliptic/hyperbolic sign asymmetry "is the practical
  form of the thesis's correction to Jenie [27]". **It is not.** The corrections to
  Jenie are the negative sign in Eq (2.13) and the `cos φ sin θ_oi` second term of
  Eq (2.14); the branch asymmetry is a β-parametrisation choice re-tracing the same
  curve (measured above). This was the most misleading comment in the repo: it
  pointed at the wrong lines as the thesis's contribution.
- `plane_normal` cited Section 2.1.2 with no note that **the code's sign is
  negated** relative to it. Section 2.1.2 prints `n_o = [0, sin φ, cos φ]`; the
  code returns `[0, −sin φ, cos φ]`. The thesis contradicts *itself* here — its
  Eq (2.12) `C_p_φ` has third row `[0, −sin φ, cos φ]`, and the code follows
  Eq (2.12), which is the consistent choice since `Rx(φ)` enters plane coordinates
  everywhere else. Now stated.
- `elevation_azimuth` was documented as "from ownship to intruder" with no note
  that **Section 2.1.1 says the opposite** ("from the intruder to the ownship").
  The thesis is again inconsistent with itself — the same paragraph defines `d_oi`
  as pointing ownship→intruder and Eq (2.4) is built on that — so the code's
  direction is right and the prose is the outlier. Now stated rather than silently
  differing.

Also documented, both verified against the PDF: `classify_conic`'s `delta` is
Eq (2.6) (it was unlabelled), and `_twelve_planes`'s `φ ∈ {0 … 11π/12}` is the same
twelve planes as Section 2.1.2's stated `−π/2 … π/2`, since `plane_normal(φ)` and
`plane_normal(φ + π)` differ only in sign.

**NOT verified**

- No new numerical claim about the thesis is made here. Table 2.2 was **not**
  regenerated this session — the 9-cell Monte-Carlo fingerprint is a refactor
  guard at `n_mc = 12`, not a result. The six-cell gap in `## Next` item 1 is
  untouched and still open.
- `flight/mission.py` and `rl/env.py` remain unexecuted; this pass did not change
  that. The `mission.py` edit is a one-line attribute declaration.
- The OCR extract of Eqs (2.8)/(2.11) is damaged, so those two equations were
  **not** transcribed and checked term by term. The conic verification above
  deliberately routes around them by testing the defining geometric property
  instead; a term-by-term check would need the figures read from the PDF directly.

**Next** — see `## Next` above; unchanged by this session.

## Session 2026-07-28b (docstring pass; one latent bug found and fixed)

**Did**

1. **Cut the prose back.** Source-module docstrings 789 -> 609 lines (**23%**),
   prose share of source 31% -> 26%. Worst two: `sim/velocity_obstacle.py`
   198 -> 104, `i3dvo/avoidance.py` 138 -> 99. The long-form evidence was
   *single-sourced*, not deleted — CLAUDE.md and this log already owned it, and
   the docstrings were restating it. All nine `Mn` tags survive as one-liners
   each, because CLAUDE.md names that module docstring as their home.
2. **Kept the imperatives, not just the tags.** A bare `D9` does not tell anyone
   not to touch the code. Lines like "verify it whole, never one half", "do not
   'simplify' it" and pid.py's "do not 'fix' either" are retained verbatim.
3. **Removed `inertial_to_body` — for real this time (see below).**
4. Removed a now-unused `HYPERBOLA` import left by the previous session's
   PLANE/HYPERBOLA branch merge.

**A latent bug from session 2026-07-28, found and fixed here**

The previous session's commit claimed to remove `inertial_to_body` along with
the `Ry`/`Rz` that served it. **It removed `Ry`/`Rz` but not
`inertial_to_body`** — that function sits *after* `cpm`, outside the edited
range — leaving a function whose body called two names that no longer existed.

It was invisible to everything then in use: nothing calls it, so the 191 tests
passed; the fingerprint never touches it; and an AST comparison does not resolve
names. `python3 -m pyflakes` finds it in one second. **Lesson: the repo had no
undefined-name check at all.** `pyflakes` is now run over `git ls-files '*.py'`
as part of this pass and the tree is clean.

The previous session's SPIKE_LOG entry and commit message both overstated the
removal. Corrected here rather than silently.

**Verified**

- **The pass is provably prose-only apart from two intended deletions.** Dumped
  every module's AST with docstrings stripped, before and after: the only two
  modules whose *code* changed are `i3dvo/geometry.py` (the dead function) and
  `sim/velocity_obstacle.py` (the unused import). All other 31 modules are
  byte-identical in AST. This is a stronger check than a passing test suite,
  and it is what caught that the two deletions were the *only* code changes.
- **191/191 tests pass**; `pyflakes` clean over all tracked Python; **zero**
  try/except (`ast`).
- **Numerically inert:** `tests/fingerprint.py` over 13,500 solver records and
  9 Monte-Carlo cells, all three conic branches — **every record identical**,
  and the encounter-set guard added last session confirmed the inputs did not
  move either.

**NOT verified**

- Test docstrings were left largely alone: they are specifications, and two in
  `test_short_sensing.py` (the "silently vacuous" guard and the D14 note) are
  load-bearing for interpreting a future failure.
- No numerical claim about the thesis is added or changed by this session.
- `flight/mission.py` and `rl/env.py` are still unexecuted.

**Next** — see `## Next` above; unchanged.

## Session 2026-07-28c (turn the lessons into enforced tests)

**Did**

1. **`tests/test_hygiene.py`, 5 tests** covering what no unit test did:
   - `pyflakes` over `git ls-files '*.py'` — the undefined-name check whose
     absence let the broken `inertial_to_body` survive 191 green tests.
   - the zero-try/except rule, previously only ever checked ad hoc from a shell.
   - the fingerprint tool's branch coverage and its `run_cell`/`COLUMNS`
     contract, so the guard cannot rot silently until the moment it is needed.
   `pyflakes` added to the `[dev]` extra, so `pytest tests/ -q` now enforces all
   of it.
2. **Fixed a real defect in `tests/fingerprint.py`.** Its sweep claimed to
   construct every third encounter onto the PLANE branch from
   `v_int . plane_normal(phi) == 0`. **That never worked:** `classify_conic`
   runs on the *buffered* intruder velocity, and `buffer_velocity` shifts it
   along `D_vo`, destroying the alignment. The plain random sweep reaches PLANE
   more often than the "constructed" one did. Removed it — PLANE coverage went
   **24 -> 35** encounters, and the tool no longer imports `cone` or
   `optimal_plane` at all, which structurally removes the input-confounding
   worry the `_inputs` guard was patching over.

**Why**

- The previous session's log said "pyflakes is now run over `git ls-files`".
  That described something done once, not something the repo does. A lesson
  that is not enforced is a lesson that gets re-learned.
- The first version of the coverage test counted `classify_conic` labels. That
  was **wrong and would have passed vacuously**: classification ignores `v_own`,
  so the test stayed green under a deliberately introduced change that stopped
  the law engaging on 2797 of 3000 encounters. It now counts the branch the
  *solver* actually took, which is sensitive to both engagement and geometry.

**Verified**

- **196/196 tests pass**; `pyflakes` clean over all tracked Python.
- **Each new test was checked against a deliberately broken tree**, not just
  observed to pass: reintroducing a function that calls deleted names fails
  `test_no_undefined_names`; slowing the ownship so the law stops engaging fails
  the coverage test with `{'': 2797, ...}`. A test that has never failed has not
  been shown to test anything.
- **No source module changed** — `git diff` touches only `pyproject.toml` and
  `tests/`, so no numeric claim in this repo is affected. The fingerprint tool
  is deterministic across two consecutive runs (IDENTICAL), and a fresh baseline
  is regenerated because the encounter set legitimately moved.

**NOT verified**

- The new baseline is not comparable to the pre-session one: the sweep changed
  on purpose, so `--compare` against an older dump will (correctly) report
  "the ENCOUNTER SET changed".
- `flight/mission.py` and `rl/env.py` remain unexecuted.

**Next** — see `## Next` above; unchanged.

---

## Session 2026-07-28b

**Did** — Gave the repo a simulator. Pinned Jacopo Panerati's
**aerial-autonomy-stack** as a submodule (`third_party/aerial-autonomy-stack`,
`114d5275`, 2026-07-28) and attached the Chapter 3 law to it. New `aas/` package
(ROS-free numpy: `geodesy.py`, `tracks.py`, `scenario.py`) and `ros2/` overlay
(ament_python node, two mission YAMLs, `install_overlay.sh`). 26 new tests, 222
green. Nothing in the submodule is modified.

**Why** — `flight/` needs a real vehicle, so Chapter 3 had no executable path on
this box. AAS supplies PX4 SITL + Gazebo + a ground system, and its ICUAS 2026
paper is co-authored by **Iraj Mantegh**, this thesis's co-supervisor.

**Verified**

- **No patch to AAS is needed, and the first design was wrong.** The initial plan
  added a thin C++ controller to `px4_offboard.cpp`, on the belief that only a
  registered controller may publish setpoints. Reading the source killed that:
  (a) `/fmu/in/offboard_control_mode` and `/fmu/in/trajectory_setpoint` are both
  in the uXRCE-DDS `subscriptions` list (`dds_topics.yaml:112,130`), so any DDS
  participant may publish them; (b) an unknown `controller_name` leaves
  `active_controller_func_` null and AAS's own loop then publishes **nothing**
  (`px4_offboard.cpp:181-190,338-347`) — an explicit failsafe branch; (c)
  `/offboard_flag` is raised a full second before PX4 is commanded into OFFBOARD
  (`px4_interface.cpp:598-623`), which is precisely the window a substitute
  reference generator needs. So `controller_name: "i3dvo"` is the whole hook.
- **The law is translation-invariant**, so the local-frame origin is free and the
  AMSL-vs-ellipsoidal ambiguity in `DroneObs.altitude_m`
  (`state_sharing_node.cpp:92` vs `:109`) cancels within one autopilot type.
  Measured, not assumed: `test_a_common_altitude_datum_offset_cancels`.
- **Geodesy is only good to ~1 mm** — positions are differenced at ECEF
  magnitudes of 6.4e6 m. The test tolerances say so rather than asserting
  precision that does not exist. Scale checked against 30.9 m/arcsec.
- **D8 and D12 are live hazards here, unlike in the 2021 campaign.** AAS's normal
  case is level cruise (`theta ~ 0`, D12 singular) with tracks from arbitrary
  bearings (`delta_x < 0`, D8's lost quadrant). The campaign only ever flew an
  intruder ahead with an elevation offset, so neither was ever exercised.
  `aas.scenario.regime_reason` detects and reports both and holds the previous
  target instead of turning — the same degrade-safely idiom as the D14 fix.
  Deliberately **not** fixed in `i3dvo/`: that would break the 47-run bit-exact
  reproduction.
- **The useful elevation band is narrow**, found by a test that first failed:
  below ~2 deg the regime guard rejects the geometry, above the cone half-angle
  (~7 deg at 8 m with `rpz = 1`) the two simply miss and imminence never fires.
  The test's intruder velocity is now *solved* for a collision course rather than
  guessed.
- The closing sweep in `test_the_held_target_is_never_nan` is **hyperbolic
  throughout** (measured, asserted) — the branch `CLAUDE.md` records as having no
  golden-log coverage at all. `arccos` does go out of domain in
  `hyperbola_bounding_lines`, but the other bounding line recovers it, so no
  degenerate solve occurs and no NaN reaches the setpoint.
- **The lateral offset alone selects the conic — the single most useful finding
  of the session.** Swept `d_sens` (10, 15), `buffer_rate` (1, 2), closing speed
  (2.5-4 m/s) and lateral offset (0, 2 m): a *perfectly symmetric* head-on
  encounter cuts a **HYPERBOLA** at every setting, and 2 m of lateral offset
  cuts an **ELLIPSE** at every setting. Nothing else changed the branch. This
  explains why all 47 reproducible 2021 runs cut ellipses — the campaign always
  flew a lateral offset, which is what run names like `InitPos[13 -2 7]` record.
  It also means an obvious-looking "clean head-on" test scenario lands on the
  branch with **no golden coverage at all**. The shipped intruder mission
  therefore offsets its track 2 m east, and the finding is pinned by
  `test_lateral_offset_is_what_selects_the_conic`.
- **The shipped mission geometry is measured, not argued**: 0.5 m vertical and
  2 m lateral keeps `regime_reason` satisfied from 10 m separation down to 3 m,
  engages from 9 m inward, cuts an ellipse throughout, and turns 1.02-1.31 rad
  (59-75 deg) — consistent with Eq (2.32)'s 45 deg floor.
- Hygiene (`test_hygiene.py`) runs off `git ls-files`, so the new files were
  staged before it was re-run. Zero try/except; pyflakes clean.

**Corrected before shipping** (all three found by review, none by the tests):

- The first mission was a *single* file applied to both aircraft, so both flew
  to `altitude: 20.0` — identical altitude, `delta_z = 0`, and the D12 guard
  would have rejected every single cycle. The node would have held forever
  without ever turning, and the first SITL run would have looked like a bug in
  the integration. Now two files with a 0.5 m altitude split.
- The publisher QoS left `reliability` unset while AAS's `rclcpp::QoS(10)`
  resolves to RELIABLE. A publisher offering less than the subscriber requests
  is a QoS incompatibility, which ROS 2 reports as **total silence with no
  error** — indistinguishable from PX4 refusing offboard. Now pinned explicitly.
- `regime_reason`'s `delta_x > 0` is a **north** test, not an "ahead" test,
  because D1 keeps the law NED-inertial with no body rotation. A valid head-on
  encounter flown *southbound* is rejected. The 2021 campaign satisfied this
  implicitly by always flying north. Now stated in `ros2/README.md` and in the
  mission files rather than left to be rediscovered.

**Not verified** — **nothing has been run against SITL.** The AAS images are not
built on this box (`sim_build.sh` is a ~45 min first build). The node has never
been loaded by `rclpy`; `px4_msgs`, `ground_system_msgs` and
`autopilot_interface_msgs` are not importable here, so `ros2/i3dvo_avoidance`
is checked only by pyflakes. No thesis number has been re-measured through this
path, and the validation gate has not been touched.

**Next** — build the AAS images and fly the two-quad encounter
(`ros2/missions/i3dvo_ownship.yaml` + `i3dvo_intruder.yaml`, one per aircraft).
The first thing to confirm is that PX4 actually accepts OFFBOARD from our stream
inside the one-second window; the second is the mission timing, which is untuned
— the two aircraft have to arrive together or the law sees nothing. Beyond
that, `aas-gym` (Gymnasium wrapper, `AsyncVectorEnv`, 10x faster than real time)
is the obvious lever for regenerating a Table-2.2-style sweep against real
rigid-body physics instead of `sim/`'s point mass — but that is Chapter 2/4 work
and the validation gate applies to it in full.

## Session 2026-07-30 (building the AAS images; a mission defect caught before it could waste a run)

**Did**

1. **Built all three AAS images on this box** and cleared two blockers that stop the
   build dead on a stock Ubuntu 22.04 machine (below). `aircraft-image` 15.9 GB,
   `simulation-image` 22.8 GB, `ground-image` 9.33 GB — 30.6 GB total with shared
   layers; 24 GB free after `docker builder prune`. Built from the pinned submodule
   tree rather than pulled from ghcr, since ghcr rebuilds weekly from `main`.
2. **Tried to skip `ground-image`, and was wrong — it is required. See below.**
3. **Found a defect in the shipped mission YAMLs that would have made the first SITL
   run useless, and fixed it.** This is the substantive result of the session.
4. Added `cruise_velocity` to `aas.scenario.AvoidanceBridge` and a `cruise_ned`
   parameter to the node; added a heartbeat log for held cycles; retuned both missions.
5. Measured the disk requirement properly instead of estimating it.

**The mission defect, and why it was invisible**

`RepositionBehavior` is **blocking** (`aircraft_ws/src/mission/mission/behaviors.py:298-347`):
it returns `RUNNING` until the vehicle has moved and then held still for 3 s
(`stable_ticks >= 6` at 2 Hz). The 10 s "never moved" escape hatch cannot fire once the
vehicle is actually moving. So the ownship's `reposition: north 100` at 2 m/s blocked for
**~53 s**, and `offboard` — the only thing that starts I-3DVO — began at ~T+65 s, while
the two aircraft crossed at ~T+35 s.

**The law would never have run during the encounter**, and nothing would have said so:

- The 2 m lateral offset means minimum separation is `sqrt(2^2 + 0.5^2) = 2.06 m`, outside
  `rpz = 1 m`. So no collision — just a clean pass with no avoidance.
- Offboard then engaged with the intruder **behind** the ownship, which `regime_reason`
  rejects on `delta_x > 0` (D1/D8) and holds forever.

Two silent non-events, easily misread as "the node isn't publishing" or "PX4 refused
offboard" — the same signature as the QoS bug corrected in session 2026-07-28b.

**The fix.** The ownship now has **no `reposition` leg at all**. It takes off, waits for
the intruder to take station, and flies its cruise from *inside* the offboard action: the
node is the reference generator for the whole window, so it must command the cruise
itself. `AvoidanceBridge` previously seeded its held target from the *measured* velocity,
which under AAS is a hover at hand-over — that would have commanded a hover and the
intruder would have passed by with every log line reading "out of range". `cruise_ned`
(default `[2, 0, 0]` NED) seeds it instead. This is faithful to Chapter 3, not an
invention: `flight/mission.py` accelerated onto the commanded collision-course velocity
before the avoidance loop took over. **Nothing in `i3dvo/` was touched** — the 47-run
bit-exact reproduction is untouched and `escape_velocity` has no business knowing about a
cruise vector.

Timing is now *derived* from the blocking semantics rather than guessed: the intruder
starts southbound at ~t=49 s from mission start, so the ownship's wait is 20 s (offboard
at ~t=38 s), they meet at ~t=58 s about 41 m north, and the law engages ~2.5 s earlier at
10 m separation. `max_duration_sec` went 60 -> 120 so hand-launching the two missions a
few seconds apart cannot miss the encounter. **Still unrun.**

**Two host/build blockers cleared, one still open**

- **BuildKit is mandatory.** `aircraft.dockerfile:12` is `FROM base_${TARGETARCH}` with no
  `ARG TARGETARCH` declared. Docker 20.10's classic builder does not supply it and fails
  with `invalid reference format`; verified both ways on a minimal repro. The build runs
  as `DOCKER_BUILDKIT=1 ./sim_build.sh` — an env var, **not** an edit inside the submodule.
- **`nvcr.io` anonymous pulls are rate-limited.** The build died once on
  `401 Unauthorized` fetching the CUDA base *after* two images had already used it
  successfully. `docker pull` of the base then succeeded and the rebuild resumed from
  cache. If it recurs, `docker login nvcr.io` with an NGC key is the documented fix.
- **Open: `nvidia-container-toolkit` is not installed and `nouveau` owns the GPU.**
  `docker run --gpus all` fails with `could not select device driver`, and `sim_run.sh`
  passes `--gpus all` on all three containers unconditionally (`:137,170,203`) — so
  `HEADLESS/CAMERA/LIDAR=false` does not route around it. Separately
  `lspci -k -s 01:00.0` reports `Kernel driver in use: nouveau`: `nvidia-driver-580` and
  its DKMS module are built for `5.15.0-186-generic`, but no `blacklist nouveau` file
  exists in `/etc/modprobe.d/`, so nouveau wins every boot and `modprobe nvidia` returns
  `Device or resource busy`. Both need the owner's password; a reboot is required.
  **Deliberately not worked around by forking `sim_run.sh`** to drop `--gpus all` — that
  is a launcher fork that rots, against this repo's "AAS is never patched" rule.

**Verified**

- **224/224 tests pass** (222 before; +2 for the cruise seed). `pyflakes` clean over all
  tracked Python; still zero try/except.
- **The new test was checked against a broken tree, not merely observed to pass.**
  Reverting the seed to `own_velocity.copy()` fails
  `test_a_hovering_ownship_is_put_on_its_cruise_leg` with
  `array([0., 0., 0.]) != [2.0, 0.0, 0.0]` — the exact hover the defect would have
  commanded. Restored, and both cruise tests pass.
- **`GND_CONTAINER=false` would have silently blinded the law — the ground container is
  REQUIRED. All three images are needed, and this was nearly got wrong.**
  `/tracks` has exactly one publisher in the whole stack:
  `ground/ground_ws/src/ground_system/src/ground_system.cpp:54`, in the **ground**
  container. Every aircraft-side use is a *subscription*
  (`px4_offboard.cpp:96`, and ours). With no ground container there is no publisher, so
  `resolve_intruder()` returns `None` forever and every cycle logs "no track" — an
  encounter that looks like a clean flight.
  The first analysis chased the wrong mechanism: `sim_run.sh:233-239` joins the aircraft
  to the inter-vehicle network only in the `GND_CONTAINER=true` branch, and
  `aircraft/aircraft.yml.erb:116` does re-point each vehicle's Zenoh bridge at the
  simulation container when the ground container is absent — so *routing* survives. But
  routing a topic nobody publishes achieves nothing. **Checking who publishes a topic is
  not the same as checking that it can be routed.**
  `ground_system_msgs` itself is fine either way: `aircraft.dockerfile:402` copies it into
  the aircraft workspace, so the message types are available to our node regardless.
- **`speed: 2.0` does not clamp the escape command.** `do_change_speed`
  (`px4_interface.cpp:886-895`) sends `MAV_CMD_DO_CHANGE_SPEED`, which for a PX4
  multicopter sets the navigator's cruise speed; AAS's own log line says it "will affect
  the next (e.g. /set_reposition) service/action". Offboard velocity setpoints are bounded
  by `MPC_XY_VEL_MAX`, not by this. So contribution #2 (the speed-increase gain `k > 1`,
  Eq 2.30) is not silently disabled in the short-sensing regime.
- **Disk measured, not estimated.** Deduplicated across the three published AAS manifests:
  **17.7 GB compressed** (aircraft 6.4 unique, simulation 6.8 unique, ground 1.4 unique,
  3.2 shared). Expansion on disk is **2.7x**, measured locally — `transitional-ros2-image`
  is 8.5 GB from 3.2 GB of layers. Published `aircraft-image` is built with
  `BUILD_ADVANCED_ODOM=true` (`.github/workflows/aircraft-amd64-build.yml:88`) whereas
  `sim_build.sh` defaults it to `false`, skipping six SLAM stacks, so our build comes in
  under that. Realistic total **30-35 GB** against 45 GB free at session start.
- **The Chapter 3 SITL runs used two real vehicles, not a virtual intruder.**
  `Linux_Testing/startup.sh` runs `gazebo_sitl_multiple_run.sh -n 2` with two
  `mavsdk_server` instances, and `src/main.py:38,47` builds two `System()` objects on
  ports 50040/50041 and arms both. Checked because it decides whether a lighter
  single-vehicle PX4 SITL path would be *closer* to the thesis than AAS. It would not:
  AAS's two-quad setup is the closer structural match, which is why the lighter path was
  not taken.

**NOT verified**

- **Nothing has been run against SITL.** `simulation-image` is not built, the toolkit is
  not installed, and no ROS 2 node has ever been loaded by `rclpy` on this box.
- **The retuned mission timing is arithmetic, not observation.** The ~18 s takeoff is an
  estimate of PX4's climb at `MPC_TKO_SPEED`; every other term is read off the blocking
  semantics. Expect to adjust on the first run.
- Whether PX4 tracks the commanded cruise to within `velocity_tolerance = 0.25` m/s is
  untested. If it does not, the re-plan gate never opens and the law never engages — which
  is why the held-cycle heartbeat log was added, printing `|v-v_targ|` every 2 s.
- No thesis number has been re-measured through this path. The validation gate is
  untouched.

**Next** — see `## Next` above.

## Session 2026-07-31 (the law flies in SITL; three defects that produce nothing rather than fail)

**Did**

1. **Flew the Chapter 3 avoidance law in aerial-autonomy-stack SITL**, three
   encounters. Two resolved a genuine protected-zone breach; the third failed and
   is kept because of how. Table in `## Status`, raw logs and full caveats in
   `results/aas/README.md`.
2. **Found, and fixed, three defects that would each have made a run look like
   nothing happening** rather than like a failure. Two of them were in code this
   repo shipped as "written and unit-tested".
3. Added `aas/encounter.py` (the ROS-free intercept solver), three new tools in
   the node package (`intruder_run`, `record_state`, and `ros2/measure_encounter.py`),
   and **9 tests**, 224 → 233.
4. Rewrote both mission YAMLs and `ros2/README.md` around what actually flies.

**The result**

| run | staged from | conic | turn | unavoided | flown |
|---|---|---|---|---|---|
| 1 | hand-repositioned intruder | ellipse | 49.6° | 0.57 m | **4.16 m** |
| 2 | committed missions | *never engaged* | — | 1.86 m | 1.86 m |
| 3 | committed missions, in the documented order | ellipse | 55.0° | 0.66 m | **4.25 m** |

Run 3 is the one to quote: nothing was done by hand but the trigger. Both
engagements preserve speed at `k = 1` (`|v_target|` = 2.003 and 2.002 m/s against
a 2 m/s cruise), escape upward as D2 requires, turn above Eq (2.32)'s 45° floor,
and cut the **ellipse** — the branch the 47 golden logs validate bit-exactly.
PX4 tracked the commanded escape closely (run 1: commanded `[1.402, 0.575,
−1.310]`, flown `[1.37, 0.59, −1.19]`).

**Three defects, all of the same shape**

- **The shipped mission geometry never engaged the law.** A straight
  antiparallel pass offset 2 m laterally misses by 2.06 m, so `is_collision_imminent`
  is false at every range and the ownship cruises straight through. The unit
  tests passed because `offset_encounter` puts the offset in the **position**
  and then aims the velocity down the line of sight — a collision course at
  every distance — while the mission put it in the **track**. Both read as "2 m
  of lateral offset" in prose. This was caught *before* flying, by replaying the
  mission's own kinematics offline.
- **Pure velocity control let PX4 climb ~0.09 m/s on a commanded `vz = 0`** —
  7 m over an 80 s cruise, against a usable elevation band of 0.3–1.0 m. The
  cruise now holds altitude with a position setpoint on z and reverts to pure
  velocity the instant the law engages. Drift over the flown run-in afterwards:
  **7 cm**.
- **The re-plan gate stopped the law from ever running (run 2).** PX4's vz
  estimate carried a **+0.257 m/s bias** while the altitude was flat to 2 cm;
  the gate compares `|v_target − v_measured|` against Chapter 3's 0.25 m/s
  tolerance. Run 1's bias was 0.15 and its gate opened. **Whether the avoidance
  law executes at all was being decided by estimator bias.** This is the *third*
  convergence gate in this thesis to do far more than it looks, after `ode4.m`'s
  1e-5 and Eq (4.4)/D13.

**Verified**

- **233/233 tests pass**; pyflakes clean; still zero try/except.
- **The engagement is verified from the vehicle logs, not from the node's own
  view.** The node's separation comes from `/tracks` at 1 Hz with dead
  reckoning — that is the law's *view* of the encounter. The numbers above come
  from both aircraft's 100 Hz PX4 local position, differenced through
  `aas.geodesy` using each log's own reference, since PX4's local frame is
  per-vehicle. **Measured spawn offset: N +1.978, E +2.008 m**, matching AAS's
  `PX4_GZ_MODEL_POSE=(2i, 2i)` exactly and confirming the ENU→NED mapping.
- **The counterfactual is stated with its limit.** It freezes the ownship's
  velocity at detection; that velocity carries a small vz bias worth a few tens
  of centimetres over the 2.4 s to closest approach. Both unavoided figures are
  well inside 1 m and both flown figures well outside, so nothing turns on it —
  but 0.571 m should not be read to three digits.
- **Run 2 proves the ownship never deviated:** its flown and unavoided minimum
  separations agree to **1 mm**.
- **The regime guards fired correctly in flight, both of them.** D12 rejected
  four cycles at −1.97° elevation and cleared as the elevation grew; D8 rejected
  every cycle after the intruder passed behind.
- **On a genuine collision course the conic is selected by the APPROACH
  BEARING, not by any miss distance** — and a converging encounter passes
  through **both** branches, ellipse at range and hyperbola from ~6.7 m in, as
  `arcsin(rpz/d_oi)` widens the cone. An encounter is not "an ellipse
  encounter". Pinned by `test_the_approach_bearing_selects_the_conic_on_a_collision_course`.
  This corrects the previous session's reading, which had only looked at first
  engagement.
- **PX4 accepts OFFBOARD from our stream**: `nav_state 14`, `failsafe false`,
  our setpoints at **49.8 Hz** with the DDS agent the sole subscriber and AAS's
  own `px4_offboard` publishing nothing, exactly as the no-patch design
  predicted. Confirmed with `ros2 topic hz`, not by watching the mode change.
- PX4 here is **v1.17.0**.

**Operational hazards, now in `ros2/README.md`**

- A mission node killed mid-`offboard` leaves `/offboard_flag` latched, the node
  streaming and PX4 in OFFBOARD; `land` is **rejected** and there is no cancel
  path. The ownship flew 363 m north unattended. `max_duration_sec` is the
  recovery time: 300 → **90 s**.
- **The bridge never returns to cruise.** Once engaged it holds the escape
  velocity — a climb — for the rest of the window. 292 m on the 300 s run.
  Chapter 3's scenarios simply ended, so the thesis has nothing to say here.
- **The AAS images carry a stale copy of the overlay.** `install_overlay.sh`
  writes the host tree only. The first attempt ran a node predating `cruise_ned`
  and the ownship hovered while the intruder went past. `docker cp` into
  `/aas/aircraft_ws/build/i3dvo_avoidance/` works without a rebuild (egg-link).

**NOT verified**

- **No thesis number has been reproduced.** Three designed encounters at 1 Hz
  sensing is not Table 3.4, and the scope limit above is unchanged and applies
  in full.
- **The hyperbola branch still has no measured coverage.** Run 2 landed on it by
  accident and never engaged, so nothing was learned about it. It remains the
  branch with no golden-log coverage — and it is the thesis's actual
  short-sensing contribution.
- **The gate fix is argued and tested, not compared.** No run has yet been flown
  with `cruise_holds_altitude=False` to measure what the faithful three-axis gate
  costs. That is `## Next` item 1.
- One trigger per run, fired by hand. Nothing here is a sampled population, and
  two engagements is not a rate.

**Next** — see `## Next` above.

## Session 2026-07-31b (Chapter 3 figures regenerated; Table 3.4 audited)

**Did**

1. **Mapped every row of Table 3.4 to its recorded flight directory** and wrote
   the printed table plus the mapping down as data (`flight/table_3_4.py`), with
   the disambiguation rules in comments rather than in a session's memory.
2. **Audited Table 3.4's `Exp d_min` column against the campaign's own traces**
   (`flight/audit_table_3_4.py`), self-check included.
3. **Regenerated the Chapter 3 figures** (`flight/plot_flight_tests.py`) —
   counterparts of 3.8–3.14 plus two new panels, in `results/flight_figures/`.
4. Installed matplotlib (`--user`, 3.10.9); it was not present on this box.

**Why this and not a re-flight**

The user asked for plots "similar to the thesis 16-ish cases" and a comparison.
The Aug-17 log directories are named `InitPos[x_i]`, and `x_i` is Table 3.4's
own column (intruder start relative to the collision point), so the row →
directory map is direct rather than inferred — and those directories cover
**test cases 8–23, exactly 16 of the 23 unique tests**. That makes the printed
numbers checkable against the raw data, which is a stronger deliverable than
replotting alone. **Nothing was re-flown; no thesis result was reproduced.**
This audits the thesis's reporting against its own logs.

**Verified**

- **Table 3.4's `Exp d_min` holds: 18 of 19 rows agree to ≤ 0.05 m**, most to
  ≤ 0.01. The exception is **23c, 0.419 m measured against 0.47 m printed** —
  both below `r_pz`, so the Fail outcome is unaffected.
- **Both gaps in the whole audit are the neighbouring sample.** 23c's printed
  0.47 is the trace sample immediately *before* the minimum (0.473); the Gazebo
  23b's printed 1.02 is the sample immediately *after* its minimum (1.022).
  That is what an off-by-one in whatever extracted `d_min` looks like, and it is
  only visible on the 23 series: one sample either side of the minimum moves
  `d_oi` by ≤ 0.021 m on tests 8–22, against 0.051 / 0.084 / **0.160** m for
  23a/b/c. Offered as the mechanism that fits, **not** a demonstrated one —
  23a and flight-23b match exactly.
- **The falsifiable check passes.** §3.3.1 defines failure as `d_oi < r_pz` and
  names exactly two cases; exactly two of the nineteen measured minima fall
  below 1 m, and they are **16a and 23c**. A third would have meant the
  directory selection or the window was wrong.
- **The scenario window does not matter here:** minimum over Table 3.3's window
  (12 s / 7 s) equals the full-trace minimum in all nineteen runs. Checked
  rather than assumed, because the virtual intruder keeps flying afterwards.
- **The Gazebo IRIS runs ARE Table 3.4's `Sim d_min` column** — an open question
  in `CLAUDE.md`, because they are dated 31 Aug – 3 Sep, *after* the campaign,
  and need `buffer_rate = 2` where the flights need 1. **18 of 19 rows match to
  ≤ 0.01 m** (23b: 0.973 against 1.02). Two rows have two candidate runs and
  there is no ordering rule between them, so both are reported.
- **§3.3.3's explanation of failure 16a is confirmed exactly.** Recomputed from
  the logged VO curves, the centroid offset about `y^φ = 0` is **−0.397 m for
  16a and +0.144 m for 16b**, against the −0.4 and 0.14 the thesis quotes. The
  wind-drift diagnosis is not just plausible, it is in the data.
- **§3.3.4's claim about 23c is confirmed and quantified**: its turn angle is
  **95.5 %** of π/2 against **75.3 %** for 23b — exactly the margin the section
  says 23b had and 23c did not.
- 233/233 tests pass; pyflakes clean; still zero try/except.

**Three discrepancies, none of which changes a result**

- **§3.3.3 transposes `φ` between 16a and 16b.** Text: 0.367 rad for 16a,
  0.902 for 16b. Logs: **0.902 and 0.367**. The labelling is not in doubt —
  the 16a directory is the one the campaign annotated `- fail`, its `d_min`
  matches the 0.97 printed against 16a, and its VO centroid matches the −0.4 the
  *same paragraph* attributes to 16a. Three independent identifiers agree, so it
  is the `φ` pair that is swapped.
- **Table 3.4 row 14's `x_i` z sign.** Printed `[8, −2, 9]`; the flown trace
  starts the intruder at `[7.95, −2.0, −9.0]` and the directory is `[ 8 -2 -9]`.
  The *Gazebo* run for that row is `[ 8 -2  9]` and matches the printed
  `Sim d_min`. So experiment and simulation flew opposite vertical offsets and
  the row prints the simulation's geometry for both columns. Both `d_min`
  figures still match, so nothing downstream moves.
- **A successful flight in no row of the table.**
  `[12  6  7]-2021-08-17 11:37:26.867091 pass` engaged, is annotated `pass`, and
  reproduces bit-exactly under the port — but `[12, 6, 7]` is not a Table 3.4
  row. Two further positions appear only as "no trigger"/"no data". This bears
  on the "27 flights, 23 unique" tally, same class as the undocumented Aug 5 day.

**NOT verified / limits**

- **Figures 3.6 and 3.7 cannot be regenerated at all.** They are tests 5a/5b,
  flown 2021-08-12, and that day's folders hold only PX4 `.ulg` files — the text
  logger was written mid-campaign (`a35ffb9`). Stated in the output rather than
  left as a gap.
- **Figure 3.10 is not the same picture.** The thesis plots lat/lon on a
  satellite basemap; the traces carry local NED, so the regenerated version is
  north–east in metres. Same trajectory, different projection.
- The twelve cases outside 16a/16b and 23a/b/c have **no published figure**, so
  `unfigured_cases_separation.png` is new presentation of old data, not a
  comparison.
- The VO panels plot the **logged** curve, not a recomputation. The golden tests
  already assert the port reproduces those 400 samples to 1e-9; redrawing them
  from the port would turn a data plot into a model plot.
- Nothing here touches Chapter 2 or Chapter 4, and the six-cell Table 2.2 gap is
  untouched.

**Next** — see `## Next` above; unchanged by this session.

## Session 2026-07-31c (Chapter 2 fully tested: all 18 cells, five configurations)

**Did**

1. **Re-ran the complete Table 2.2** at `n_mc = 500`, then three more full
   tables under alternative configurations, then a fifth by recombination.
2. **Wrote the acceptance rule first** (`results/chapter2/CRITERION.md`) and
   committed it before any sweep existed.
3. **Built `sim/table_2_2.py`** — the printed table as data plus a
   two-proportion test with Bonferroni — so the criterion is applied
   mechanically, and **`sim/reachability.py`**, which asks a different question
   from a sweep.
4. Threaded `velocity_saturation` through `run_cell`/`cell_jobs`/the CLI; D15
   had been reachable only inside `simulate`.

**The verdict: 14 of 18, and no configuration reproduces all eighteen**

| configuration | attested | agree | gaps |
|---|---|---|---|
| 1e-5 gate + `main.m` split saturation (baseline) | yes | **14/18** | I-3DVO@4,3,2 m; Dyn@3 m |
| re-plan every step | no | 12/18 | the whole Dyn column |
| saturation 10 both (**Table 2.1 as printed**) | yes | 14/18 | as baseline, far worse |
| both | no | 12/18 | as above, worse at 2 m |
| per-column gate (recombination) | in kind | **16/18** | Dyn@3 m; I-3DVO@2 m |

**Verified**

- **The earlier "12 of 18" was too pessimistic.** It put a Wilson interval on
  the measured side only; the thesis's counts are `n = 500` draws too. Two-
  proportion tests with Bonferroni across the eighteen make 3DVO-Dyn@6 m
  (4 vs 0, p = 0.045) and 3DVO-Kin@2 m (26 vs 10, p = 0.0066) non-significant,
  and 3DVO-Dyn@4 m agrees outright (245 vs 250, p = 0.75).
- **The port has not drifted.** Today's 18-cell table is **identical cell for
  cell** to 2026-07-27 — not "within interval" — through the shared-geometry
  rename, the line/circle de-duplication, the docstring pass and this session's
  API change. The `velocity_saturation` threading was separately checked with
  `tests/fingerprint.py`: **byte-identical** over 13,500 solver records.
- **D15 confirmed at `n = 500`, and it is large.** Table 2.1's printed ±10 m/s
  for both columns takes I-3DVO@4 m from **11/500 to 140/500** and @3 m from 70
  to 370. Previously a 30-run pilot. Table 2.1 as printed is not the
  configuration that produced Table 2.2, and the difference is an order of
  magnitude larger than the difference between the two algorithms.
- **I-3DVO@2 m is unreachable with this controller family, not mis-tuned.** The
  kinematic ownship — same law, zero transient, therefore the ceiling — clears
  **0/200**. Saturation swept 0.5 → 50 never gets below 90 %; the best anywhere
  is 14.5 %, and only with the gate fully open, against a printed 1.8 %. So the
  escape velocities are right and what fails is reaching them in time.
  Established by the ceiling, not by exhausting a search.
- **The two columns want opposite re-plan settings** — the structural finding,
  and the reason no single configuration works. The baseline column reproduces
  under `ode4.m`'s gate (245 vs 250); the I-3DVO column reproduces under
  continuous re-planning (11→2, 70→1). Combined: 16/18. **Fitted, and labelled
  as such** — but attested *in kind*, since D15 shows `main.m` already gave the
  columns different saturation limits.
- **The last gap cannot be closed by the gate, argued rather than swept.**
  Dyn@3 m's printed 343 lies between the 1e-5 result (493) and the
  re-plan-every-step result (148), so some intermediate gate would hit it — but
  the same opening moves Dyn@4 m monotonically *away* from its printed 250
  (245 → 53), and that cell agrees. One knob cannot satisfy both.
- **Every qualitative claim of §2.4.1 reproduces**, unchanged from 2026-07-27.
- 233/233 tests pass; pyflakes clean; zero try/except.

**Two negative results, both worth not re-deriving**

- **`../TonySimulinkCode/quad_sim/` is not a second candidate for Table 2.2.**
  It is an earlier setup: ownship at **2 m/s** not 1, `T_f` 10 s not 15,
  intruder box `|y| ∈ [3,8]` and `|z| ∈ [4.5,6.5]` **with a shared sign** rather
  than uniform ±8, `n_MC = 1000`. Its `PIDFunc.m` is byte-identical to the
  ported one and its `quadrotor.m` is the same 213-line plotting class.
  `Quad_Control_from_Corey/` is a Simulink model with no Monte Carlo. Closes a
  long-standing "not yet inventoried" item.
- **`d_avoid = 10` is set once in `initialization_MC.m` and never overwritten in
  `main.m`.** The archived script runs **one** sensing distance, so Table 2.2's
  six rows cannot come from it as archived — the sweep is something the port
  supplies. The one row it can produce, `d_sens = 10`, reproduces exactly under
  every configuration tested.

**NOT verified / limits**

- **The mixed per-column configuration is a fit, not a finding.** It is the best
  of five and it is still 16/18. No surviving file supports a per-column
  re-plan gate.
- Nothing here says Chapter 2 is wrong. What does not reproduce is the *degree*
  of I-3DVO's advantage at the two shortest sensing distances; the most likely
  reading is the one already established twice — the archived scripts are near,
  not identical to, what produced the published numbers.
- The RNG stream is numpy's, not Matlab's, so individual encounters do not
  correspond and only ensemble statistics are comparable. Unchanged.
- Chapter 4 remains entirely unrun.

**Next** — see `## Next` above; item 1 is rewritten by this session.

---

## Session 2026-07-31d (multi-intruder extension: made explicable, and its central claim measured)

**Did**

1. **Reviewed the multi-intruder extension of the previous session** (`7e3c9eb`)
   on the owner's judgement that it was weak: "does not explain well what you
   are trying to do, nor the collision course, nor how the agent moves; the
   visualizations are not good nor do we understand what is going on." That
   assessment was correct, and the defects were specific rather than stylistic.
   Note the previous session also **skipped this log entirely**, which is why
   there is no `2026-07-31` block for `multi/`.
2. **Fixed the enabling defect first: `figures.py` re-implemented the simulation.**
   It re-flew the exemplar encounter by hand in the plotting code while its own
   docstring claimed "a figure cannot drift from the table it illustrates". It
   could. `simulate.Trace` now records the run — own and intruder states per
   step, the commanded turn, how many obstacles bind, how many intruders are
   live, the breach time — and `run`/`run_stream` take `trace=True`. Every
   exemplar figure is drawn from that record.
3. **Replaced the exemplar-by-seed with an exemplar-by-criterion.**
   `experiment_exemplar_search` scans 400 seeds against four conditions fixed in
   advance (commit-once breaches, re-planning clears, all four intruders flying
   before the breach, ≥2 obstacles binding at once) and breaks the tie on the
   shortest spawn window. It selects seed 331 — the seed already in use, but now
   *derivable* instead of asserted.
4. **Added the figure the paper most needed and did not have: the speed sphere.**
   The method is "each intruder removes a region from the sphere of velocities
   at the current speed; take the surviving point closest to the current
   heading", and there was no picture of it. `sphere.pdf` is a Lambert
   azimuthal equal-area map centred on the current heading, drawn at both
   decisions of the exemplar. Equal-area so the shaded fraction *is* the blocked
   fraction; azimuthal so the great circles the turn search runs along are
   straight radial lines and "minimum turn" reads as "closest to the centre".
5. **Rebuilt the encounter figure and added a time-domain one.** The old one
   was a north–east projection of a manoeuvre that is substantially vertical,
   with unshared axes, no breach marker, and two of four intruders missing
   without explanation. Now: plan *and* elevation, one shared frame across all
   four panels, altitude plotted as up, breach marked, decisions marked,
   intruders numbered consistently everywhere. `timeline.pdf` is new and is what
   answers "how does the agent move" — separation to each intruder under both
   policies, the commands, and the binding count that is the actual trigger.
6. **Wrote the walkthrough section.** The paper went abstract → formalism with
   no concrete instance. §2 now flies one encounter and narrates it second by
   second, with every number pulled from `experiment_walkthrough`.
7. **Measured the paper's central methodological claim, which had never been
   measured.** §"Constructing a scenario" argued that generalising the thesis's
   Monte Carlo to N intruders does not pose a multi-intruder problem, citing "24
   intruders, 18.9°" — a number produced by **no experiment in the module**,
   contradicting `paper/README.md`'s "every number is produced by
   `multi/experiments.py`". `experiment_fixed_point` now sweeps it properly.

**Verified**

- **249 tests pass** (was 245; 4 added), pyflakes clean, still zero try/except.
- **`trace=True` is an observation, not a different simulation** — asserted
  directly (`test_recording_a_trace_does_not_change_the_run`), and the recorded
  history is checked to reproduce every summary number the run reports.
- **The published tables did not move.** `replanning` at `N=2` commit-once
  re-runs to **317/400**, matching the value already in `experiments.json`.
  Re-measurement was scoped with a new `--only` flag that merges into the
  existing JSON, so the four untouched experiments are byte-identical.
- **The exemplar criterion independently selects seed 331**, the seed the
  figures already used. Six seeds qualify; all six breach between 0.91 and
  1.00 m under commit-once.
- **Paper builds**: 12 pp (was 8), no LaTeX errors, no unresolved references.
  All seven figures render and were inspected at page scale, not just as PDFs.

**Measured this session (this machine, 2026-07-31)**

- **The fixed-collision-point construction is flat in N**, 200 runs per point at
  `d_sens = 10 m`, arrivals staggered: median turn **19.5° at N = 1** and
  **21.0° at N = 24**, max 23.6° and 23.7°, **zero collisions and zero
  infeasible cycles at every N**. Adding twenty-three aircraft costs one and a
  half degrees. This is a much stronger statement of the claim than the single
  encounter it replaces, and it supersedes the 18.9° figure quoted in the paper
  and in `stream.py` — that was one run, not a sweep. Both are updated.
- **The exemplar encounter, seed 331**, decision by decision: intruder 1 appears
  at t = 7.85 s; at t = 9.00 s it is 9.96 m out and blocks the current velocity,
  and the law turns **15.4°** (98% of the sphere still clear); intruders 2, 3, 4
  appear at 9.35 / 10.20 / 10.35 s, each aimed at the velocity that first turn
  produced; at t = 11.10 s **two** obstacles bind at once and the law turns
  **19.4°** more, mostly a climb (93% clear). Re-planning clears everyone at
  1.50 m; committing once breaches at **t = 15.15 s, 0.911 m**, against
  intruder 3. The two runs are one run until t = 11.10 s — the geometry is
  identical and the only difference is whether the law is consulted again.

**Not done / still true**

- **Nothing here has been flown**, in SITL or otherwise. Unchanged.
- **Short sensing remains out of scope** — it needs the feasible set intersected
  with a reachable set, and that is the named next step.
- The `--only` flag rewrites the provenance stamp for the whole file even when
  merging one experiment, so `generated` now refers to the newest part rather
  than to all of it. Acceptable but worth knowing when reading the JSON.
- The paper's four aggregate experiments were **not** re-measured this session,
  only the two new ones. That is deliberate: this session was about explanation,
  and re-running sweeps would have made the figures and the tables disagree for
  no reason.

**Next** — see `## Next` above. This session adds one item: the multi-intruder
work is now legible, but it is still simulation-only against a reference that is
itself validated only for N = 1. The obvious next measurement is whether the
minimum-turn policy's smaller turns survive the *dynamic* ownship of Chapter 2
at `d_sens < 6 m`, which is exactly where the paper declines to go.

---

## Session 2026-08-01 (multi-intruder: literature, neutral traffic, speed ladder, 3D figures)

**Did**

Fanned out five subagents on the owner's instruction; three completed, two were
killed by a session limit and their work was finished inline. Owner's brief: put
multiple intruders into the I-3DVO methodology, review the literature, build on
the existing work, regenerate the PDF with clear mathematics and 3D figures
showing neutral intruders on their own missions being dodged, validate by
simulation, come up with original ideas, and explain it so a mechanical
engineering undergraduate can follow it.

1. **Wrote the acceptance rule before the sweep** (`results/multi/SCENARIO_CRITERION.md`),
   on the `results/chapter2/CRITERION.md` pattern, including a section naming in
   advance the measurement that could embarrass the paper.
2. **Literature review, 30 verified references** (`paper/references.bib`,
   `results/multi/literature.md`). No field was copied from the thesis's printed
   bibliography, whose numeric fields are damaged; unverifiable fields are
   omitted rather than guessed, and what could not be verified is listed.
3. **`multi/mission.py` + six scenario families** -- neutral traffic: each
   intruder flies a fixed waypoint leg computed with no reference to the ownship.
4. **`multi/planes.py`** -- Jenie's twelve-plane search set, evaluated against
   the same obstacles and objective, so the comparison isolates the search set.
5. **Generalised the thesis's contribution 2 (the speed gain `k`) to N
   intruders** as a ladder of spheres, in `multi/policy.py`.
6. **`multi/figures3d.py`** -- three figures: the headline 3D encounter flown
   twice, the same encounter as separation against time, and a six-family gallery.
7. **Four new experiments** in `multi/experiments.py`; `speed_gains` and a
   `selector` hook threaded through `simulate.run`/`run_stream`.
8. **Rewrote the paper: 12 pp -> 24 pp**, with a related-work section, a
   plain-terms section for an undergraduate reader, the speed-ladder method and
   results, the twelve-plane comparison, the neutral-mission construction and
   its results, and a bibliography.

**The finding that changed the paper's framing**

**Jenie et al. 2016 -- the thesis's own reference [27], the paper the thesis
corrects two equations in -- already did multi-intruder avoidance**: 3D,
non-cooperative, speed-preserving, minimum-turn, over a union of cones, validated
on 25,000 Monte Carlo samples and an eight-vehicle super-conflict. Verified
against the full text, not a paraphrase. So the multi-intruder capability was
present in the parent method and was **lost** when the thesis replaced the
twelve-candidate plane search with its single closed-form optimal plane, which is
defined for one intruder. The work **restores** a capability rather than
supplying one, and the abstract, related-work section and conclusion now say so.

**Measured this session (this machine, 2026-08-01, seed 20260731)**

- **Neutral mission traffic, six families x 200 seeds: 0 collisions in all 1200
  encounters**, 0 infeasible cycles, median turn 7.2-18.0 deg, largest turn
  anywhere 25.8 deg. Qualifying scenarios under the fixed criterion: 468 of 1200.
- **Two of the criterion's four rules never bind, and this was caught on review
  rather than assumed.** Rules 1-3 hold on *every* seed of *every* family --
  the nominal path always breaches at least two protected zones and the law
  always clears them -- so rule 4 (more than one decision) is the sole
  discriminator and the "qualifying" column counts that and not a collision
  course. The paper's table caption and the scenario section now say so. A
  criterion whose first rule never fails is not testing what it appears to.
- **The re-planning claim is conditional on the traffic model.** Commit-once
  breaches **79%** of converging two-intruder encounters and **23.5%**
  (282/1200) of neutral-mission ones. The criterion named this in advance as the
  measurement that could embarrass the paper; it did, and it is reported in the
  results, in a new paragraph qualifying the re-planning section, and in the
  abstract. What survives both populations: commit-once is safe at `N = 1` and
  unsafe at every `N > 1` in every traffic model measured.
- **Neutral traffic mostly serialises its conflicts.** Two obstacles bind at the
  same instant in ~1% of seeds in five of six families; only `converging_swarm`
  reaches 34/200. Simultaneous multi-intruder conflict is rare unless traffic is
  dense -- which is why the converging construction was needed to exhibit it.
- **The speed ladder removes the empty-feasible-set failure.** Static, 400
  samples per N at `d_sens = 10 m`: empty fraction **73.25% -> 0.50%** at
  `N = 32`, **3.25% -> 0.00%** at `N = 1`. The gain-1 column reproduces the
  published `feasible_fraction` empty fractions **to the digit**, which is the
  check that it is the same population. No turn is traded: encounters resolved
  at `k > 1` turn *less* than those resolved at `k = 1`.
- **Closed loop, the ladder has two halves and the first is a null.** At
  `d_sens = 10 m` it **never fires** in 240 encounters with up to 64 scheduled
  aircraft -- no cycle ever had an empty feasible set. Compress the encounter to
  96 aircraft at `d_sens = 3.5 m` and gain-1 collides **22/80** with 32
  infeasible runs, while the ladder collides **0/80** with 0. **That regime is
  the short-sensing one this work excludes**, where a kinematic ownship is known
  not to be what a rigid-body one does, and the paper labels it as geometry
  rather than as a flyable result.
- **Searching the whole sphere buys very little over twelve planes.** 400
  samples per N: **no case at `N <= 8`** where the twelve-plane search reports an
  empty feasible set and the sphere finds an escape; 5/400 at `N = 16` and 4/400
  at `N = 32`, against 168 and 292 where **both** fail. Median extra turn
  0.03-1.18 deg, falling to ~0.05 deg with 48 planes. Reported as a deflationary
  result in its own subsection and in the conclusion.

**Why**

- *The criterion first, again.* "The ownship was on a collision course and the
  algorithm dodged" is falsifiable only if what counts as a demonstration is
  fixed before the sweep. Rule 1 (>= 2 distinct intruders breach with the law
  off) is what stops the headline figure being one dodge and three fly-bys --
  which is the 2026-07-31 complaint that the visualisations were not
  understandable.
- *The counterfactual is the deliverable.* `simulate.run(avoid=False)` and
  `mission.unavoided_separations` exist so the paper can print, per intruder,
  `0.24 m unavoided -> 1.50 m flown`. That is a measurement; a picture of a
  curved trajectory is not.
- *Delegate code and measurement, not prose.* The paper's voice and its
  measured-vs-printed rules do not survive subagents. Every .tex edit is
  first-hand.

**Verified**

- **264 tests pass** (was 249; 15 added), pyflakes clean over the whole tree
  including the three new modules, and an AST scan confirms **zero try/except**.
- **The published tables did not move.** `--only` merges; every pre-existing key
  in `results/multi/experiments.json` (`replanning`, `single_intruder`,
  `density`, `feasible_fraction`, `walkthrough`, `fixed_point`,
  `exemplar_search`) is **byte-identical** to the committed version, checked by
  diffing the parsed JSON against `git show HEAD:`.
- **The speed ladder is inert at its default.** `speed_gains=(1.0,)` is the
  identical computation; the gain-1 empty fractions reproduce the published
  `feasible_fraction` column exactly, which is an independent confirmation.
- **Every numeral in the new prose traces to `experiments.json`**, checked
  mechanically rather than by eye. **One did not** -- a commit-once median
  separation of 0.99 m taken from a subagent's report, which was a median over
  *qualifying* seeds where the experiment records all 200. Corrected to the
  recorded 1.02 / 1.29 m before the PDF was built.
- **The 3D figures were inspected as rendered images**, not assumed. The first
  render was defective in two ways -- the legend was clipped off the canvas and
  the in-scene closest-approach labels overlapped into an unreadable clump
  because four intruders converge within two seconds. Fixed by moving the misses
  into a per-panel corner block in axes coordinates and rendering with a tight
  bounding box, then re-inspected.
- **Paper builds clean**: 24 pp, no LaTeX errors, no undefined references, no
  undefined citations; 28 of the 30 bibliography entries are cited.

**Not done / still true**

- **Nothing here has been flown**, in SITL or otherwise. Unchanged.
- The `tan2020three` reference is bibliographically verified but its **full text
  was not retrievable** (Springer auth wall). It is the second most
  novelty-relevant reference in the review and should be read before submission,
  because if it also does multi-intruder plane selection it reinforces the
  framing correction above.
- The twelve-plane comparison is of **search sets on a static population**, not
  a reimplementation of Jenie's algorithm, which also orders planes by a danger
  criterion and carries a buffer velocity set. The dynamic comparison was not run.
- The scenario families are **designed envelopes, not a traffic distribution**.
  Nothing estimates how often such encounters occur.
- The speed ladder's gains `(1, 2, 3)` are the thesis's integer steps; no better
  or continuous ladder was searched for.

### Follow-up the same day: three gaps closed on review

The owner asked what development had missed. Three things had, and all three
were measurable rather than speculative.

- **I-3DVO's own rule at `N > 1` had never been measured.** The paper compared
  the sphere against Jenie's *twelve* planes and against nothing else, so it
  could say the capability was lost but not what it cost.
  `planes.select_i3dvo` now carries the thesis's closed-form plane to several
  intruders the only way its construction allows -- one plane for the intruder
  being resolved, escapes admitted only if they clear every obstacle -- and
  **the loss is between one plane and twelve, not between twelve and the
  sphere.** Measured 2026-08-01, 400 samples per N at `d_sens = 10 m`: the
  single plane reports no escape where one exists in **21/400 at `N = 4`** and
  **50/400 at `N = 8`**, against **0/400** for twelve planes; and when it does
  find one it turns a median **4 / 9 / 20 deg** further at `N = 4 / 8 / 16`
  against hundredths of a degree for twelve. This is the quantitative form of
  the framing correction and it is now the answer to "is the thesis good
  relative to Jenie": contribution 1 traded generality for one closed-form
  evaluation instead of twelve, which is defensible on a Pi 2 and was not
  described as a trade.
- **An assertion in the paper was overstated, and measuring it corrected it.**
  The method section claimed that with several obstacles "the upper hemisphere
  is frequently covered in its entirety", justifying turning off the flown
  upward-only escape (D2). Measured: the restriction costs **0.26 % of
  otherwise-feasible encounters at `N = 1` and 9.5 % at `N = 16`** -- real but
  modest, and the median extra turn it imposes is **0.0 deg**, because the
  minimum-turn escape is usually already a climb. The sentence is weakened to
  match and `experiment_upward_only` now backs it.
  **And the two thesis contributions compose:** upward-only *plus* the speed
  ladder is feasible in **400/400** up to `N = 8` and **398/400** at `N = 16`,
  better than lifting the restriction without raising speed. On this evidence
  the restriction Section 3.3.4 blames for failure 16a did not need relaxing;
  it needed contribution 2 applied alongside it, and Section 2.4 applies
  contribution 2 only in the short-sensing branch.
- **The global search is a discretisation and can be beaten by a finer one.**
  Found by a test written to assert the opposite: a single great circle sampled
  at 1 deg occasionally returns a *smaller* turn than the 4096-point lattice,
  by a fraction of a degree. So every twelve-plane median in the plane table is
  at or below the reference's own ~1.8 deg resolution and must be read as **no
  measurable difference**, not a small positive one. Stated in the paper, and
  the test asserts the property with that tolerance rather than silencing it.

### Second follow-up: Figure 1 in 3D, and two questions turned back on the method

Owner: "do not show the 2d plots in figure 1. It is unclear. stick to 3d plots
because we do not understand what is going on."

- **Figure 1 is now `walkthrough3d.pdf`**, one perspective panel per policy
  sharing a frame and a viewing angle, replacing the plan-and-elevation pair.
  The old figure asked the reader to fuse two flat projections into one mental
  trajectory, which is what "we do not understand what is going on" means. Two
  framing defects were found and fixed **by looking at the render**: framing on
  all of `trace.positions` let one long intruder leg stretch the box and squash
  the encounter, and drawing the full 40 s put 20 m of unopposed cruise and 8 m
  of climb into the frame. Both panels now stop 2 s after the last closest
  approach, stated in the caption. `timeline.pdf` stays alongside it, because a
  perspective drawing cannot settle whether a separation went below a metre.
- **What the method costs to compute, measured** (`experiment_cost`): 0.55 ms
  per decision at `N = 1`, 0.97 at `N = 4`, 3.95 at `N = 32` on this machine,
  against the thesis's reported **0.1 ms** on an i7-9700K. Not directly
  comparable, but the gap is structural -- a 4096-point sweep against a closed
  form -- and it is **5 to 40x**. The paper says so, because it criticises
  contribution 1 for buying computation and would otherwise be doing it for
  free. Our own twelve-plane and single-plane baselines are searches too, so
  their timings measure our sampling and are not reported.
- **The default planning margin does not survive the position error the thesis
  measured** (`experiment_sensing_noise`, 200 runs at `N = 4`). Planning against
  states corrupted by Gaussian noise and judging safety against the truth:
  sigma = 1 m -- the drift the thesis reports in flight -- gives **6 collisions
  in 200** at the default `mu = 0.5 m`, and **0** at `mu = 1.0 m`. Design rule:
  **the planning margin must exceed the position error.** Also worth knowing:
  moderate noise *raises* the median miss (1.50 m -> 3.28 m) because a noisy
  obstacle engages the law earlier; the damage is in the tail, which a
  median-based safety argument would miss. Independent per-cycle noise is the
  optimistic case, so this is a lower bound.

**Verified (follow-up)**: 269 tests pass (5 added), pyflakes clean, zero
try/except, paper builds at 26 pp with no undefined references, and the
pre-existing JSON keys are unmoved.

### Third follow-up: the three open items, done

Owner: "do everything you think we should go ahead". The `## Next` list had
reciprocity, the rigid-body ownship, the dynamic plane comparison and SITL.
The first three are done and are the strongest results of the session.

- **`multi/dynamic.py` -- the thesis's own rigid-body ownship, against N
  intruders.** The 21-state model of `sim/dynamics.py` under the Table 2.1
  cascade, RK4 at 0.005 s, the law consulted at **20 Hz** (not every
  integration step, which is what `ode4.m` does and which would be a 200 Hz
  planner). **The transient does not defeat the policy provided it re-plans:
  0 collisions in 480 encounters at `d_sens` 10 / 6 / 4 / 3 m**, even with a
  median velocity tracking error of 1.25 m/s at 3 m -- larger than cruise speed.
  What erodes is the margin, 1.50 m -> 1.20 m at the 5th percentile. **Without
  re-planning the same ownship collides where the kinematic one does not**
  (3, 2, 1 in 60 at 10, 6, 4 m), which is the mechanism Chapter 2 cannot see
  because its 1e-5 gate makes every dynamic run a commit-once run.
  **Not a comparison with Table 2.2** -- different law, one intruder vs four,
  different margin. Said so in the paper.
- **`multi/reciprocal.py` -- what happens if everybody runs it.** Fleets
  converging on a common volume, against a control that is the same geometry
  and law with only one avoider. **Reciprocity degrades safety and the
  degradation grows with the fleet**: at 16 vehicles, 9/40 collisions against
  1/40 for the control, 5th-percentile separation **0.66 m against 1.42 m**, and
  **456 command reversals against 7**. The reversal count identifies it as the
  known VO reciprocal dance rather than crowding. It is **not** an efficiency
  failure -- path penalty stays within 0.25 % of a straight line in every row,
  so the fleet flies almost straight and hits things. Conclusion in the paper is
  blunt: do not fly a fleet on this policy.
- **The dynamic plane comparison, and it deflates the search-set contribution
  further than the static one did.** Flown on converging traffic at `N = 4, 8,
  16`, the sphere, twelve planes and **I-3DVO's single plane** are
  indistinguishable: **0 collisions in 100 runs each, 5th-percentile miss
  exactly 1.50 m in all nine rows, median turns agreeing to a fifth of a
  degree**, no infeasible cycle anywhere. A search set that fails outright in
  50/400 *static* geometries never fails once inside a re-planning encounter,
  because the geometry moves and the next cycle fixes it.
  **Re-planning substitutes for search breadth** -- the third and strongest form
  of the paper's central claim, and simultaneously the most deflationary result
  in it.
  **A methodological catch worth recording:** the first run of this used
  `sample_encounter`, on which all three scored identically -- which is
  uninformative, not reassuring, because Section 5 measures that construction as
  flat in `N`. Re-run on the stream. Choosing the easy population would have
  produced the same headline for the wrong reason.

- **An internal inconsistency between two new tables, caught on review and
  resolved by measurement.** The speed-ladder table showed 22/80 collisions at
  `d_sens = 3.5 m` and labelled that regime one "the kinematic ownship cannot
  speak for"; the rigid-body table showed **0/480 down to 3 m**. Both are
  reachable from the abstract and they point opposite ways about short sensing.
  The confound is **density, not range**: holding `d_sens = 3.5 m` and the
  construction fixed and varying only `N`, the speed-preserving policy collides
  **0/80 at N=4, 0/80 at N=16, 2/80 at N=48 and 22/80 at N=96**. Added to
  `LADDER_REGIMES` as a labelled density control so the table carries its own
  refutation, and the paragraph now points at the rigid-body section instead of
  contradicting it. **Short range alone does not break this policy; short range
  with dense traffic does.**
- **A test that did not test what its name said.** The reciprocal-control guard
  test asserted a pile-up on a *hand-propagated projection* of the other
  vehicles at a fixed time, then separately asserted the control did not
  collide -- so if the geometry ever drifted such that the pile-up fell outside
  the run window, the test would still pass with the guard unexercised. It now
  propagates the same fleet inside the run window and scores every pair, and
  requires the two scorings to disagree.

**Verified (third follow-up)**: 275 tests pass (6 added), pyflakes clean, zero
try/except by AST scan, paper builds at 29 pp with no undefined references, and
every numeral in the two new sections traces to `experiments.json`.

**Still not done: SITL.** The multi-intruder law has never been flown, in AAS or
anywhere. The host prerequisites recorded on 2026-07-30 are unchanged and both
need the owner's password (`nvidia-container-toolkit` absent, `nouveau` bound to
the GPU), and `aas/` is a single-intruder decision layer that would need a
tracks-to-obstacles path written for N. That is the largest remaining gap and it
is a session of work, not a measurement.

**Next** -- see `## Next` above. Three items this session adds:

1. **Read `tan2020three` and re-check the framing.** It is the one
   novelty-relevant reference whose full text could not be retrieved.
2. **Run the twelve-plane comparison dynamically.** The static answer is "the
   sphere buys very little"; whether that survives inside encounters, where the
   plane family is re-chosen every cycle, is unmeasured.
3. **Decide whether the speed ladder should be on by default.** It is inert at
   long sensing and decisive at short sensing. `multi/dynamic.py` now makes this
   answerable with the rigid-body ownship rather than by argument: run
   `experiment_dynamic_ownship` at `d_sens = 3 m` with and without the ladder.
4. **A reciprocal formulation.** Measured as the method's sharpest limitation
   (9/40 collisions at 16 vehicles). Solved in 2D by RVO/ORCA; adapting one to
   the speed sphere is well-defined work.
5. **Fly the multi-intruder law in SITL.** Needs a tracks-to-N-obstacles path in
   `aas/` and the two host prerequisites from 2026-07-30. Largest remaining gap.

## Session 2026-08-01b (the SITL tests: a harness, a criterion fixed first, and the hyperbola branch flown)

**Did**

1. **Wrote `results/aas/SITL_CRITERION.md` and committed it before the harness
   existed** — four outcomes (VOID / FAIL / PASS / RECORDED), four void
   conditions, six universal checks, three scenarios. Same precedent as
   `results/chapter2/CRITERION.md` and `results/multi/SCENARIO_CRITERION.md`.
2. **Built `ros2/sitl_encounter.py`** — one scenario, end to end, unattended:
   overlay refresh, stack up, source-hash verification inside both aircraft,
   both missions in order, the intercept fired from live telemetry, 100 Hz
   recording of both vehicles, measurement, scoring, and teardown on every exit
   path. Plus `ros2/overlay_hash.py`, `aas/decisions.py` (the node's log read
   back as decisions) and `aas/criterion.py` (the criterion applied
   mechanically).
3. **Flew the three scenarios**, plus three runs that did not count and are kept.
4. **Added `tests/test_sitl.py`** — 27 tests that never start a simulator, and
   that re-derive every committed verdict from the CSVs and the node log rather
   than reading `verdict.json`.

**The result**

| scenario | outcome | bearing | conic | turn | k | flown | unavoided |
|---|---|---|---|---|---|---|---|
| `baseline` | **PASS** | 37.4° | ellipse | 53.2° | 1 | 4.531 m | 0.774 m |
| `hyperbola` | **PASS** | 0.4° | **hyperbola** | 54.0° | 1 | 3.334 m | 0.401 m |
| `gate_3axis` | **VOID** (V2) | 37.9° | ellipse | 47.7° | 1 | 4.732 m | 1.367 m |

**Two findings, both about the thesis rather than the harness**

- **The hyperbolic branch has been flown, and it does not behave like the
  ellipse one.** It had no coverage anywhere: all 47 golden logs cut an ellipse,
  the 2021 campaign never flew the geometry, and `tests/test_short_sensing.py`
  only asserts termination and finiteness. On a 0.4° head-on the law selects it
  and resolves a 0.401 m breach to 3.334 m — but **its escape is a lateral turn,
  not a climb**: `v_target = [1.166, 1.622, −0.007]` m/s against the ellipse
  branch's −1.58 m/s of climb. Check U3 passes by 7 mm/s and the honest
  description is *a level turn*. D2 forces `turn_lower`, and on this branch that
  root is nearly horizontal. Also **`k = 1`**: the encounter reaches the branch
  through its *approach bearing*, not through short sensing, so **Eq (2.30)'s
  speed increase has still never fired in flight**.

  **Deliberately repeated, because U3 cleared by seven millimetres per second
  and the sign is what the claim turns on.** The repeat commanded `[1.308,
  −1.524, −0.026]` m/s: the horizontal turn went the *other way* and the
  vertical component was again ~0, so **the level escape replicates on two
  flights**. But the repeat **VOIDed on V2** — the intruder settled 1.6 m
  *above* the ownship (elevation +9.16° against −2.70°), the pair missed by
  1.699 m, and with the vertical geometry that different it was not a collision
  course and cut an **ellipse**. Consistent with "the bearing selects the conic
  *on a collision course*", not against it — but **the hyperbolic selection
  itself has been observed exactly once**, and anything written about this
  branch must say so.
- **The faithful three-axis re-plan gate does not block the law — it destroys
  the geometry.** `## Next` item 2, answered, and not as predicted. The written
  prediction was that PX4's vz estimate bias would decide whether the law ran,
  as on 2026-07-31's run 2 (0.257 against a 0.25 m/s tolerance). It did not: the
  gate error at detection was **0.015 m/s** and the law engaged normally. What
  the faithful form cost was the altitude — pure velocity control on z drifted
  the ownship **+0.555 m in 5 s** against `baseline`'s **+0.025 m**, opening the
  elevation from −3.56° to −8.31° and the counterfactual past `rpz`, so nothing
  was left to avoid. 0.555 m in 5 s is 0.11 m/s, matching the ~0.09 m/s measured
  on 2026-07-31. **The altitude hold is worth keeping, for a different reason
  than that session gave.**

**Five defects, every one of which produced a silent non-event**

This is now the recurring shape of everything on this path, and two of the five
were in code this repo shipped as "written and unit-tested".

- **AAS cannot arm headless.** `ground.yml.erb:71` skips QGroundControl when
  `HEADLESS=true`; PX4 then reports `Preflight Fail: No connection to the GCS`
  indefinitely, `pre_flight_checks_pass` never goes true,
  `px4_interface.cpp:takeoff_handle_goal` rejects every takeoff, and the mission
  node gives up after two rejections. The **fourth** gate-shaped silent
  non-event in this thesis, after `ode4.m`'s 1e-5, Eq (4.4)/D13 and the 0.25 m/s
  vz gate.
- **AAS's takeoff has no retry.** `takeoff_handle_accepted` calls `do_takeoff`
  once and then waits for the altitude to rise. Under the load of rendering two
  cameras, two LiDARs and YOLO alongside Gazebo and QGC, PX4 drops the
  `vehicle_command` (its console prints `vehicle_command_ack lost`) and the FSM
  sits in MC_TAKEOFF forever while the mission log repeats "Active step:
  Takeoff". It cost about one run in two until the unused sensors were turned
  off.
- **The harness waited on the wrong signal.** `wait_for_encounter` watched for
  D8, but `AvoidanceBridge` checks the re-plan gate *before* the regime guard,
  so on a run where the gate never opens — exactly what `gate_3axis` predicts —
  D8 is never reached. The wait would have timed out on the one scenario it
  existed to catch, and thrown that run's data away. It now watches the range
  transition and collects the artifacts either way.
- **The node's startup banner grew and the parser's anchored regex stopped
  matching it.** `controller_name: null` appeared in a recorded run and nothing
  failed, because a banner is not a decision.
- **A VOID verdict discarded its own diagnostics.** The first `gate_3axis` run
  voided and recorded only the scenario name — losing the gate error, the drift
  and the elevation, which are the three numbers that say *which* mechanism
  voided it. A run that tested nothing still measured something.

**Four VOIDs, kept, and three staging changes made because of them**

`results/aas/sitl/superseded/` holds all three with their mechanisms written
out. **The criterion was never touched**; every change was to the fixture.

- One aim from 60 m out on 1 Hz tracks staged a **1.067 m** counterfactual — a
  near miss, not a breach. The intruder is now re-aimed once from half the range.
- The intruder settled **0.99 m** above its commanded altitude, inverting the
  0.5 m split so the upward-only escape climbed *toward* it. The usable band is
  ~0.35–1.0 m of vertical separation against ~1 m of per-vehicle altitude error,
  so `i3dvo_intruder_run` now takes its altitude from the **ownship's tracked**
  altitude, differencing both errors away at once.
- The head-on's re-aim was refused three times running at 13.5 m against a 15 m
  guard: with equal speeds the meeting point sits halfway between the two and
  retreats at the full closing rate, and **a head-on closes at twice the oblique
  rate**. Fixed with more run-in (station 76 → 100 m) and a fall-back to the
  first aim, not with a weaker guard.
- And it happened once more, at the 100 m station, on the deliberate repeat:
  the intruder 1.6 m high again. **The tracked-altitude fix removed the
  inversion at 76 m but not the settling time**, and this is now `## Next`
  item 4 rather than a fourth patch applied without deriving it.

**Verified**

- **302 tests pass** (27 added), pyflakes clean, still zero try/except by AST
  scan — including the subprocess/docker driver, where the reflex is strongest.
- **Every committed verdict re-derives from its raw artifacts.**
  `tests/test_sitl.py` recomputes the measurement from the two CSVs and the
  verdict from the node log, and compares against the stored outcome and failing
  checks — so a change to the criterion, the parser or the measurement parts
  company with the stored result instead of silently agreeing with it.
- **The flown source is identified, not assumed.** `ros2/overlay_hash.py` runs
  inside each aircraft container after the colcon build and is compared against
  the host; all three runs recorded a matching 64-character hash in `run.json`,
  alongside the git head, the AAS submodule sha and PX4 **v1.17.0**.
- **The reason vocabulary is generated, not copied.** `test_every_reason_the_bridge_can_emit_is_attributable`
  drives each branch of `aas.scenario` and checks the parser recognises the
  string it produces, so a reword cannot quietly turn real holds into
  unattributable ones.
- **The gate comparison is controlled.** `baseline` and `gate_3axis` differ in
  one node parameter and nothing else — same mission file, same speed, same
  `rpz`, pinned by a test.

**NOT verified / limits**

- **No thesis number has been reproduced, and none can be on this path.** The
  scope limit is unchanged and applies in full.
- **One run per scenario, and the one repeat that was flown VOIDed.** Three
  encounters are not a rate; both PASSes rest on a single flight each. The
  hyperbola repeat confirmed the level escape and did **not** get a second
  observation of the branch selection.
- **The fixture's vertical geometry is not yet reliable.** Two of the four VOIDs
  are the intruder ending up above the ownship, once before the tracked-altitude
  fix and once after it. `## Next` item 4.
- **`gate_3axis` VOIDed, so its numbers are not a scored result** — the gate
  error and the drift are `reported`, not checked. And the criterion **names the
  wrong check for its own predicted mechanism**: it says drift outside the band
  makes a run V3, but `_voids()` has no elevation test, so it voided on V2 ("no
  conflict to avoid"), which alone reads as *nothing was staged*. Text and code
  disagree about the label, not the finding; the criterion is left as written.
- **The 2026-07-31 blocking vz bias has not been seen again.** Whether it
  recurs is unknown; two runs is not a rate.
- **The hyperbola run reached its branch by bearing, not by short sensing**, so
  the thesis's actual short-sensing contribution — the speed increase, Eq (2.30)
  — remains unflown.

**Next** — see `## Next` above; items 2 and 3 are now marked done and partly
done, and item 4 is new.

## Session 2026-08-01c (contribution 2 measured: it does not fire where the thesis needs it)

**Did**

1. **Asked what actually triggers Eq (2.30)** before staging a SITL run to fire
   it, because `## Next` item 3 asserted an answer ("design the encounter at
   5–6 m sensing") that nothing had measured.
2. **Wrote `sim/experiment_speed_gain.py`** — two experiments. `boundary` maps
   the smallest speed ratio that fires the gain against `rpz/d_oi`, in both
   implementations of the law. `chapter2` walks every Table 2.2 encounter to
   its first engagement and records the conic and the gain.
3. **Wrote `aas/predict.py`** — one AAS encounter flown offline through the real
   `AvoidanceBridge`, 1 Hz tracks and a first-order PX4 model, so a staging can
   be rejected in a second rather than in a twenty-minute run.
4. **Wrote `results/chapter2/SPEED_GAIN.md`** and 14 tests
   (`tests/test_speed_gain.py`), and rewrote `## Next` item 3, whose premise the
   measurement falsified.

**The result**

**Eq (2.30) fires in 0 of 2000 I-3DVO runs at `d_sens ≥ 3` m** — including
`d_sens = 4` and `3` m, the two cells where Table 2.2 reports 0 collisions
against the baseline's 250 and 343 — and in 204/500 at `d_sens = 2` m, the one
I-3DVO cell `results/chapter2/README.md` already showed to be unreachable. In
this reproduction the thesis's short-sensing improvement is carried by
contributions 1 and 3, and contribution 2 is a correct fallback the encounter
population barely reaches.

The mechanism is that the gain is **not a function of sensing distance**. `k`
grows while `|v_own|` is below the distance from the velocity-space origin to
the bounding line, so it trades `rpz/d_oi` against `|v_int|/|v_own|`: ratio 2.8
at `rpz/d_oi = 0.25`, 1.5 at 0.50, and **at equal speeds nothing until
`rpz/d_oi ≳ 0.65`**. Section 2.4's intruders top out at 1.73× the ownship, which
is exactly why the table is quiet above 2 m.

Two things fell out of the same measurement:

- **Contribution 1 suppresses the conditions for contribution 2.** `k` can only
  grow on a non-elliptical section and the optimal plane is chosen to cut the
  most circular one available: at 3 m the twelve-plane baseline needs the gain
  17 times, the optimal plane 0 times. At 2 m it inverts (204 against 96), where
  every plane is hyperbolic — measured, not explained.
- **What short sensing actually changes is the conic**: hyperbolic sections rise
  from 5 % of encounters at 10 m to 100 % at 2 m. The short-sensing contribution
  doing the work across Table 2.2 is the hyperbolic branch, not the speed
  increase inside it.

**Why this shape of session**

*The offline sweep was the deliverable, not preparation for one.* Item 3 named a
scenario to fly; flying it would have produced `k = 1` again and looked like a
fixture problem. The cheapest thing that could have falsified the plan was a
grid over the law itself, and it did.

*The predictor exists because four of the seven SITL runs of 2026-08-01 VOIDed
on staging rather than on the law.* Every one was predictable from the geometry.
It is written as a staging tool and says so in its own docstring: nothing it
produces may be reported as a result.

**Verified**

- **316 tests pass** (14 added), pyflakes clean, zero try/except by AST scan.
- **The method is checked against the existing data, not merely plausible.** The
  `k>1` counts reproduce `results/table_2_2.json`'s `gain_runs` field **exactly**
  — 17, 204 and 96 in the same three cells. That works because a dynamic run
  commands exactly one escape velocity (the 1e-5 gate never re-opens), so a
  straight-line propagation to first engagement recovers its whole gain history.
- **The two implementations agree on the boundary.** The flight law and the
  Chapter 2 law, which are separate code, differ by ≤ 0.25 in the speed ratio at
  every `rpz/d_oi` — asserted in a test.
- **The predictor reproduces both flights of 2026-08-01**, staged to the bearing
  each recorded: right conic both times, turn within 2°, flown miss within
  0.5 m (`4.275` against `4.531`, `3.827` against `3.334`).
- **PX4's velocity loop is measured, not assumed:** `τ = 0.30 s` after 0.10 s of
  dead time, fitted to the `baseline` run's own CSV against the `v_target` in
  its node log (error 0.29 of initial at 0.3 s, 0.098 at 0.7 s, 0.036 at 1.0 s).
  That is ~3× faster than the ~1 s Chapter 2 cascade, so short encounters are
  not out of reach on this path the way they are in `sim/`.

**NOT verified / limits**

- **Nothing was flown this session.** The proposed `k = 2` staging is a
  prediction. PX4's ~1 m altitude-hold error, wind and EKF2 bias are not
  modelled, and two of the four VOIDs of 2026-08-01 were exactly that error.
- **The boundary table is one geometry** — head-on, elevation −3°, one range —
  and the Table 2.2 encounters arrive on every bearing, so it is a reference
  line rather than a threshold. The measured overlap says so: at `d_sens = 2` m
  the lowest firing ratio is 1.14 while the highest quiet one is 1.65.
- **The 2 m inversion (I-3DVO 204 against the baseline's 96) is not explained**,
  only measured.
- The `chapter2` experiment scores the **first** engagement. For the two dynamic
  columns that is the only one; for the kinematic column, which re-plans every
  step, it undercounts (387/500 at 2 m in the full simulation against 204 here).

**Next** — see `## Next` above; item 3 is rewritten around what was measured.

## Session 2026-08-01d (research directions fixed before measuring; a planning margin derived from velocity lag)

**Did**

1. **Wrote `paper/DIRECTIONS.md`** — five candidate research directions, each
   with a novelty argument against the searched literature and **the experiment
   that would refute it**, plus a plan that folds them into one paper.
2. **Derived the planning margin a velocity lag forces on a VO** and built its
   kill experiment: `sim/lag_margin.py`, `sim/experiment_lag_margin.py`,
   `tests/test_lag_margin.py` (9 tests), and a lag option in `sim/integrator.py`.
3. **Searched the two literatures that could sink directions A and B**, and
   narrowed both claims to what survives the search.
4. **Fixed how the sweep's result will be read, before the sweep returned**, and
   turned the validity gate from a sentence into a test.

**Why this and not more measuring**

The session's first finding is about the existing draft, and it is deflationary:
§5's own measurements already say the whole-sphere search buys **nothing** over
Jenie's twelve planes (0/400 empty-where-the-sphere-succeeds at `N ≤ 8`). So the
search cannot be the contribution — it is the tool — and writing that down
before running anything else is what stopped the next sweep from being aimed at
a claim the repo had already refuted.

**The two directions with machinery**

- **A — an exact solver, not a sampled one.** The geometry is checked, not
  asserted: on any turn circle both `w·a` and `|w|²` are affine in
  `(cos φ, sin φ)`, so each obstacle's cone boundary is a quartic in
  `tan(φ/2)` and the blocked arcs have **closed-form endpoints**. Against the
  shipped 4096-point lattice over 120 random encounters the exact-in-azimuth
  solver finds a turn **1.10° smaller on the median**, is better in **99.2 %**,
  and is never worse by more than **0.13°** — inside its own 1° scan step.
  **And it is currently SLOWER than the thing it replaces**: 0.16 ms (`N = 1`)
  to 2.2 ms (`N = 16`) per level circle against 0.01–0.20 ms for the entire
  lattice sweep. That is recorded as the risk that decides the direction, not
  buried: an accuracy claim worth 1.1° is not a paper, because
  `experiment_plane_family_dynamic` already showed a difference that size is
  invisible in closed loop.
- **B — the escape a VO computes is not the escape a quadrotor flies.** For a
  first-order lag the entire first-order effect on the flown path is one bounded
  backward offset, `x(t) − x_ideal(t) = (v₀ − v_t)·τ·(1 − e^{−t/τ})`, so the
  reachability constraint is a **margin with a closed form**, `μ = τ‖Δv‖`,
  larger exactly when the manoeuvre is larger. **Chapter 2's cascade measures
  `τ = 0.43 s` to 1/e** — and the repo's earlier "~1 s" was a settling time, not
  a time constant, which is a correction to this log — putting `μ` at ~0.5 m
  against `rpz = 1 m`: the scale of the dynamic column's collapse the thesis
  reports but never names.

**Novelty narrowed twice, both times by searching rather than by arguing**

- **Direction B cannot claim "inflate by the tracking error".** Tube MPC already
  tightens constraints by a fitted worst-case tracking tube, and inflating an
  obstacle by a fixed radius is routine practice; AVO already builds velocity
  obstacles for an agent that cannot change velocity instantly. What survives is
  sharper than what it replaces: **standard practice inflates by a CONSTANT, and
  the derivation says the inflation must scale with the manoeuvre being
  commanded.** The sweep's constant-margin arm is exactly that test — **and it
  is allowed to win.**
- **Direction A's survival is now a stated condition, not a hope.**
  `guy2009clearpath` describes itself as a quadratic optimisation tested in 3-D
  workspaces. A rests on fixing `|v| = s` making the feasible set non-convex, so
  the problem stops being a QP. If ClearPath already handles a fixed-speed
  constraint in 3-D, **A is an implementation note and gets dropped.**

**Two errors caught before the first result was read**

Both would have produced a plausible-looking table rather than a failure.

- **The sweep drew different encounters from the published cells.** `cell_jobs`
  derives its per-distance seed as `seed + i` over
  `monte_carlo.SENSING_DISTANCES`; the sweep omitted 8 m and indexed its *own*
  list, so every distance after the omission drew a different population. Its
  baseline arm would then have stopped reproducing the published cells — and
  that would have read as **"the margin moved the baseline"**.
- **The validity gate asked for something impossible.** It said the baseline arm
  must "reproduce `table_2_2` cell for cell", but that file is `n = 500` and the
  sweep is `n = 200`. The right check is bit-level: at one seed the two call
  paths draw the same encounters in the same order, so `monte_carlo.run_cell` at
  `n = 200` must return the *identical* count — a prefix of the published cells,
  not agreement within noise. It does, and it is now a test.

**Verified**

- **325 tests pass** (this log's `## Status` said 316 and was stale), pyflakes
  clean over every tracked module including the new `experiment_lag_offset.py`,
  still zero try/except by AST scan.
- **The margin cannot move a reproduced number unless asked.** `lag_tau` and
  `plan_margin` default to 0 and the law is then bit-identical — the published
  tables depend on that, and it is the same discipline as the speed ladder's
  `speed_gains=(1.0,)`.
- **The closed form is verified against a stepped integration**, not against
  itself.
- **The arc decomposition is verified against dense sampling**: it disagrees
  with 2000-point sampling on at most **0.05 %** of samples over 200 random
  circles, and every disagreement is a sample adjacent to an arc endpoint.

**NOT verified — and this is the state the next session inherits**

- **The sweep has not been run.** There is **no lag/margin result anywhere under
  `results/`**. Everything above is a derivation, a prototype and a fixed
  reading; nothing yet says whether the margin helps, and the honest possibility
  that a tuned constant does just as well is live.
- **`sim/experiment_lag_offset.py` has never been run.** It was written in the
  seven uncovered commits and left untracked; this session committed it so it
  could not be lost, which is the only change made to that work. It
  measures how wrong `μ = τ‖Δv‖` is on the real cascade — which is a cascaded
  PID over rigid-body attitude dynamics with thrust saturation, not a
  first-order lag — so the closed form is exact for the *model* and an
  approximation for the *vehicle*. A ratio above 1 means the margin is
  **optimistic**, which is the direction that matters for safety.
- **Four novelty items are still unverified** (`DIRECTIONS.md` §6), and any one
  of them could embarrass the paper: ClearPath's 3-D form, the 2025 *Aerospace
  Science and Technology* 3-D VO paper (403 on this box), `tan2020three`, and a
  spherical-arrangement search never reached. **`CSORCA` (Durand 2018) must be
  cited and is not in `references.bib`.**
- Direction A's real-time claim **rests entirely on making the exact solver
  faster than the lattice**, which has not been attempted.

**Next** — see `## Next` above; this session adds items **0** (run the sweep,
with its reading already fixed) and **0b** (settle ClearPath, which decides
whether direction A survives at all).
