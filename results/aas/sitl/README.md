# Scripted SITL encounters, 2026-08-01

Flown by `ros2/sitl_encounter.py` against `../SITL_CRITERION.md`, which was
written and committed **before the harness existed and before any of these was
flown**. Each directory holds everything the run produced: both aircraft at
100 Hz (`droneN.csv`), the avoidance node's own log, both mission logs, the
intruder's intercept solves, the harness log, and the three derived files
(`encounter.json`, `decisions.json`, `verdict.json`) plus `run.json`, which
records the git head, the AAS submodule, the PX4 version and the hash of the
source that actually flew.

PX4 **v1.17.0** SITL + Gazebo, two x500 quads, NVIDIA GTX 1070, world
`impalpable_greyness`, no camera / LiDAR / visual odometry, `rpz = 1 m`,
`d_sens = 10 m`, `buffer_rate = 1`, cruise 2 m/s, tracks at 1 Hz,
`velocity_tolerance = 0.25` m/s.

**None of this is a reproduction of Table 3.4** and it must never be written up
as one. The scope limit in `SPIKE_LOG.md` applies in full: 1 Hz `/tracks`
against Chapter 3's 20 Hz, D8 and D12 live and detected-rather-than-fixed, and
designed encounters rather than a sampled population. One run per scenario is
not a repeat, and three encounters are not a rate.

## The runs

| scenario | outcome | bearing | conic | turn | k | flown | unavoided |
|---|---|---|---|---|---|---|---|
| `baseline` | **PASS** | 37.4° | ellipse | 53.2° | 1 | **4.531 m** | **0.774 m** |
| `hyperbola` | **PASS** — *1 flight, repeat VOIDed* | 0.4° | **hyperbola** | 54.0° | 1 | **3.334 m** | **0.401 m** |
| `gate_3axis` | **VOID** (V2) | 37.9° | ellipse | 47.7° | 1 | 4.732 m | 1.367 m |

Every row is one flight. The `hyperbola` row is marked because it was the one
deliberately repeated and the repeat VOIDed without observing the branch again
— see below. `hyperbola/run.json` also predates `fixture_digest()`, so it is the
one run without a `fixture_hash`, and it is the run whose staging differs most
(100 m station, re-aim fallback); its `harness.log` carries the detail.

Re-score any of them without a simulator:

```bash
python3 -m pytest tests/test_sitl.py
```

That re-derives each verdict from the CSVs and the node log rather than reading
`verdict.json`, so a change to the criterion, the parser or the measurement
parts company with the stored result instead of silently agreeing with it.

The history behind these three — two VOIDs and a stale-staging PASS, all kept —
is in `superseded/README.md`. **The criterion was never touched.**

## `baseline` — the control

The branch the 47 golden logs validate bit-exactly, flown from committed files
with nothing done by hand. Every check passes: the source hash matched in both
aircraft (V1), the ownship flew 1.995 m/s against a commanded 2.00 (V4), the
counterfactual was a genuine protected-zone breach at 0.774 m (V2), and the law
turned 53.2° on the **ellipse** at `k = 1` (`|v_target| = 2.0083` m/s), climbing
at 1.58 m/s as D2 requires, to a flown miss of 4.531 m.

**This is not a clean repeat of the hand-driven run 3 of 2026-07-31**, because
the staging changed twice between them (`superseded/`). What repeats is the
*law's* behaviour: ellipse, speed-preserving, upward, above Eq (2.32)'s 45°
floor, resolving a breach — the same qualitative result the 2021 campaign's
ellipse runs show.

## `hyperbola` — the branch with no coverage anywhere, flown

**This is the first time the hyperbolic branch has been exercised by anything
but a constructed unit test.** All 47 runs the port reproduces bit-exactly cut
an ellipse; the 2021 campaign never flew this geometry; `tests/test_short_sensing.py`
asserts only that the branch terminates and stays finite (which is what found
D14). So there is no recorded precedent for any number below.

Staged head-on: the intruder on the ownship's track, 100 m north, approach
bearing **0.4°**. The law selected the **hyperbola** at first engagement, turned
54.0°, preserved speed at `k = 1` (`|v_target| = 1.9976` m/s), and took a
0.401 m breach to a 3.334 m miss. No degenerate solve (D14), no non-finite
command, no D12 rejection.

Three things are worth stating precisely, because there is nothing to compare
them against:

- **The escape is a lateral turn, not a climb.** `v_target = [1.166, 1.622,
  −0.007]` m/s — essentially all of it horizontal, against the ellipse branch's
  −1.58 m/s of climb. Check U3 passes, but it passes by 7 mm/s; the honest
  description is *a level turn*, not an upward escape. D2 forces the choice of
  `turn_lower`, and on this branch that root is nearly horizontal.
  **This one replicates.** A second head-on run (`superseded/hyperbola_second_attempt`)
  commanded `[1.308, −1.524, −0.026]` m/s — the horizontal turn went the other
  way, the vertical component was again ~0. Two runs, two level escapes.
- **The speed increase never fired.** `k = 1`, so contribution 2 (Eq 2.30) was
  not needed: the discriminant was already positive at `d_sens = 10 m`. This
  encounter reaches the hyperbolic branch through its **approach bearing**, not
  through short sensing — the thesis's own route to it is short range, and that
  remains unflown here.
- **The turn is above Eq (2.32)'s 45° floor**, at 54.0°, consistent with the
  ellipse runs. Recorded, not scored: the criterion deliberately declines to
  gate a turn angle on a branch with no precedent.

**The hyperbola PASS rests on one flight, and the repeat did not confirm the
branch selection.** A second attempt at the same scenario VOIDed on V2 — the
intruder settled 1.6 m *above* the ownship (elevation at detection **+9.16°**
against this run's −2.70°), so the pair missed by 1.699 m and there was no
conflict. With the vertical geometry that different it was not a collision
course, and its first engagement cut an **ellipse**. That is consistent with
"the approach bearing selects the conic *on a collision course*" rather than
against it — but it means the hyperbolic selection itself has been observed
exactly once. Anything written about this branch should say so.

## `gate_3axis` — the faithful re-plan gate, and what it actually costs

VOID on V2, and the diagnostics say exactly why. This is the answer to
`## Next` item 2, and it is not the answer the prediction expected.

The scenario changes one flag: `cruise_holds_altitude = false`, which puts z
back into the re-plan gate and flies the cruise on pure velocity control — the
faithful three-axis form of Chapter 3's 0.25 m/s tolerance. The written
prediction was that PX4's vz estimate bias would then decide whether the law
ran at all, as it did on 2026-07-31's run 2 (bias 0.257 against a 0.25
tolerance).

**The prediction was not falsified, and it was not what happened either.** The
gate error at detection was **0.015 m/s**, far under tolerance; the gate opened
and the law engaged normally (ellipse, 47.7°, `k = 1`). The blocking bias did
not reappear.

What the faithful form cost instead was **the altitude**, and the comparison is
clean because `baseline` differs from it in nothing else:

| | altitude drift over the 5 s run-in | elevation at detection | counterfactual |
|---|---|---|---|
| `baseline` (z held by position setpoint) | **+0.025 m** | −3.56° | 0.774 m — a breach |
| `gate_3axis` (z on pure velocity) | **+0.555 m** | −8.31° | 1.367 m — **no conflict** |

0.555 m in 5 s is 0.11 m/s, matching the ~0.09 m/s measured on 2026-07-31. The
ownship climbed away from the intruder before the encounter began, the vertical
separation opened past `rpz`, and there was nothing left to avoid.

**The criterion predicted this mechanism and named the wrong check for it.**
`SITL_CRITERION.md` says "if the drift takes the elevation outside the band, the
run is V3, and *that* is the cost of the faithful gate" — but `_voids()` has no
elevation-band test, so the run voided on **V2** ("no conflict to avoid"), which
on its own reads as *nothing was staged*. The mechanism is in `reported`
(`altitude_drift_before_detect_m`, `elevation_at_detect_deg`) and it is the
drift. The text and the code disagree about the label, not about the finding,
and the criterion is left as written.

So: **the faithful three-axis gate did not stop the law from executing. It
destroyed the encounter geometry instead** — which is a cost the altitude hold
was introduced to avoid, and a reason to keep it, but not the reason the earlier
session gave.
