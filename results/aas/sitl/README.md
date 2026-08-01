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
`impalpable_greyness`, `rpz = 1 m`, `d_sens = 10 m`, `buffer_rate = 1`, cruise
2 m/s, tracks at 1 Hz, `velocity_tolerance = 0.25` m/s.

**None of this is a reproduction of Table 3.4** and it must never be written up
as one. The scope limit in `SPIKE_LOG.md` applies in full: 1 Hz `/tracks`
against Chapter 3's 20 Hz, D8 and D12 live and detected-rather-than-fixed, and
designed encounters rather than a sampled population. One run per scenario is
not a repeat, and three encounters are not a rate.

## The runs

| scenario | outcome | conic | turn | k | flown | unavoided |
|---|---|---|---|---|---|---|
| `baseline` | **PASS** | ellipse | 51.3° | 1 | **4.265 m** | **0.451 m** |

Re-score any of them without a simulator:

```bash
python3 -m pytest tests/test_sitl.py
```

That re-derives each verdict from the CSVs and the node log rather than reading
`verdict.json`, so a change to the criterion, the parser or the measurement
parts company with the stored result instead of silently agreeing with it.

## `baseline` — the control

The branch the 47 golden logs validate bit-exactly, flown from committed files
with nothing done by hand. Every check passes: the source hash matched in both
aircraft (V1), the ownship flew 1.995 m/s against a commanded 2.00 (V4), the
counterfactual was a genuine protected-zone breach at 0.451 m (V2), and the law
turned 51.3° on the **ellipse** at `k = 1` (`|v_target| = 2.0011` m/s),
climbing as D2 requires, to a flown miss of 4.265 m.

**This is not a clean repeat of the hand-driven run 3 of 2026-07-31, and it
should not be quoted as one.** The harness changed between the first automated
attempt and this one — see `superseded/README.md`: the first attempt staged a
conflict that missed by 1.067 m unavoided and VOIDed on V2 with nothing to
avoid, and the intruder is now re-aimed once from half the range. The criterion
was not touched. What repeats qualitatively is the *law's* behaviour: ellipse,
speed-preserving, upward, above Eq (2.32)'s 45° floor, resolving a breach.

One further fact worth recording, because it is the Chapter 2 and Chapter 4
pattern again: the law engaged **exactly once** in the whole encounter. The
re-plan gate opened, the escape was commanded, and the vehicle then never
re-converged on it inside the window — so this is a commit-once encounter, like
`ode4.m`'s dynamic Monte-Carlo runs. `multi/` measures commit-once as unsafe at
every `N > 1`; at `N = 1` it is what both the thesis and this path do.
