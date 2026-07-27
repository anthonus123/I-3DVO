# SPIKE_LOG — I-3DVO (thesis improvement)

Cross-session handoff log. **Read this first at session start.** End every working session
by updating `## Status` + `## Next` and appending a `## Session YYYY-MM-DD` block
(Did / Why / Verified / Next). Working rules: `CLAUDE.md`.

---

## Status

- **Repo holds the ported core + flight layer**, `pyproject.toml`, 63 passing tests, the
  thesis PDF, `CLAUDE.md` and this log. Stages 3 (`rl/`) and 4 (`sim/`) are not started.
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
- **The port is validated bit-exactly against real flight data**, not eyeballed: 18 of the
  34 recorded August-2021 runs reproduce the logged `[turn_upper, turn_lower, phi]` **and**
  all 400 velocity-obstacle curve samples to 1e-9. The 16 that don't are exactly the runs
  the campaign annotated "no trigger" / "did not engage" / "no data" / "weird".
  `tests/golden_manifest.json` records the mapping.
- **Twelve divergences between the flown code and the thesis text are catalogued** in
  `CLAUDE.md` (D1-D12) and tagged in the source. The port reproduces *what flew*.
- Python env: system `python3` 3.10.12 with `--user` numpy 2.2.6 + pytest 9.1.1.
  `python3 -m venv` does **not** work on this box (`python3-venv` is not installed).
- **STAGE 2 DONE — `flight/`, 63 tests green.** The 865-line `main_virtual_intruder2.py`
  is now four small modules: `intruder.py` (virtual point-mass intruder), `recorder.py`
  (the 21-column campaign log format, preserved exactly so old and new runs stay
  comparable), `mission.py` (MAVSDK offboard scenario, calling `i3dvo`), `run_scenario.py`
  (CLI). The 400-line inline copy of the algorithm is gone. **Zero try/except in the repo**
  — offboard engagement is confirmed with `is_active()` instead of catching `OffboardError`.
  **Not run against a vehicle or SITL.**

## Next

1. **Stage 3 — `rl/`:** lift the collision-avoidance environment out of the vendored
   `VelocityAviary.py` (1053 lines, mostly upstream boilerplate plus commented-out
   experiments) into a standalone env that calls `i3dvo`. Keep obs (10-dim, Eq 4.2), action
   `Discrete(3)`, reward Eq (4.5), and the five termination criteria (four documented + D11).
2. **Stage 4 — `sim/`:** port the Chapter 2 Matlab Monte Carlo. **Priority raised:** all 18
   golden runs cut an *ellipse*, so the HYPERBOLA and PLANE branches — the thesis's actual
   short-sensing contribution — currently have **zero** test coverage. Table 2.2 is the only
   thing that exercises them. Needs `quadrotor.m` (213 lines) + `PIDFunc.m` (150) + `ode4.m`.
3. **Decide what to do about the buffer constant.** `w=1` vs `w=2` splits the golden runs
   13/5, and no surviving script says `w=1`. Undocumented in the thesis. This is a real
   open question about what was flown, not a porting detail.
4. **Not yet inventoried:** `../gym-pybullet-drones2/` has `mvp.m` / `mvp2.m` / `circle.m`,
   `assignments/`, `experiments/`, `ros2/`. Also `../TonySimulinkCode/` has
   `jad source code/`, `Quad_Control_from_Corey/`, `quad_sim/`, `old/` — likely third-party
   or superseded, not opened.

---

## Session history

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
