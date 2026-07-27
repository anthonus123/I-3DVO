# SPIKE_LOG — I-3DVO (thesis improvement)

Cross-session handoff log. **Read this first at session start.** End every working session
by updating `## Status` + `## Next` and appending a `## Session YYYY-MM-DD` block
(Did / Why / Verified / Next). Working rules: `CLAUDE.md`.

---

## Status

- **Repo is scaffolding only.** `main` holds `README.md`, the thesis PDF, `CLAUDE.md` and
  this log. No code, no build, no tests yet. Single commit `ff51009` "Initial commit".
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
- **DIRECTION IS OPEN — this is the blocker.** "Improve the thesis" has not been resolved
  into code work / manuscript work / both. Everything below assumes it is still unanswered.
  See `## Next`.

## Next

1. **Resolve the direction question** (asked at the end of session 2026-07-27, unanswered
   at time of writing). Three branches, each implying a different repo shape:
   - *Code — reproduce & extend:* port Ch 2 Matlab to Python in this repo, re-run the
     Monte Carlo, then attack the defect backlog. Needs the validation gate below.
   - *Manuscript — revise for publication:* journal version of the thesis. Needs a LaTeX
     source, which has **not** been located yet — only the compiled PDF is here.
   - *Both:* code the extensions, then write them up.
2. **Whichever branch: reproduce a baseline before claiming anything.** Highest-value
   single target is Table 2.2 (`3DVO-Dyn-Own` = 250/343/500 collisions at `d_sens` 4/3/2 vs
   `I-3DVO-Dyn-Own` = 0/0/9). Nothing is an "improvement" until this regenerates locally.
3. **Find the LaTeX source** if the manuscript branch is live. Not in this repo and not
   looked for elsewhere yet.
5. **Not yet inventoried:** `../gym-pybullet-drones2/` has `mvp.m` / `mvp2.m` / `circle.m`
   and `assignments/`, `experiments/`, `ros2/` that were not opened this session. Unclear
   which relate to the thesis.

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

**Next** — see `## Next` above. Blocking item is the direction question.
