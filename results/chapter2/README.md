# Chapter 2 fully tested: all 18 cells, five configurations

Measured 2026-07-31 on this machine (Python 3.10.12, numpy 2.2.6, 8 cores),
`n_mc = 500` per cell, seed 20260727. The acceptance rule is `CRITERION.md`,
**written and committed before any sweep was run**.

## Headline

**14 of 18 cells reproduce Table 2.2**, and **no configuration in the Table 2.1
family reproduces all eighteen.** The 14 is Bonferroni-dependent and says so:
uncorrected at α = 0.05 it is 12/18, and the two cells that flip do so *because*
of the correction across eighteen comparisons — 3DVO-Dyn @ 6 m (p = 0.045) and
3DVO-Kin @ 2 m (p = 0.0066). That is outcome 3 of the criterion, and for
one of the four gaps it is established by physics rather than by an exhausted
search.

The earlier "12 of 18" figure was too pessimistic: it put a Wilson interval on
the *measured* side only, when the thesis's counts are themselves 500-sample
draws. Two-proportion tests with Bonferroni across the eighteen cells make
3DVO-Dyn @ 6 m (4 vs 0) and 3DVO-Kin @ 2 m (26 vs 10) non-significant, and
3DVO-Dyn @ 4 m agrees outright (245 vs 250, p = 0.75).

## The five configurations

| configuration | attested? | cells agreeing | remaining gaps |
|---|---|---|---|
| **baseline** — `ode4.m`'s 1e-5 re-plan gate, `main.m`'s split saturation (3 / 10) | yes | **14 / 18** | I-3DVO @ 4, 3, 2 m; 3DVO-Dyn @ 3 m |
| **A** — re-plan every step | no | 12 / 18 | the whole 3DVO-Dyn column, + I-3DVO @ 2 m |
| **B** — saturation 10 for both columns (**Table 2.1 as printed**) | yes | 14 / 18 | same four as baseline, but far worse |
| **C** — A and B together | no | 12 / 18 | as A, + I-3DVO @ 2 m worse |
| **mixed** — 1e-5 gate for the baseline column, re-plan every step for I-3DVO | in kind only | **16 / 18** | 3DVO-Dyn @ 3 m; I-3DVO @ 2 m |

Reproduce any row with:

    python3 -m sim.table_2_2 results/chapter2/*.json

## Result 1 — the port has not drifted

The full 18-cell table re-run on 2026-07-31 is **identical, cell for cell**, to
the 2026-07-27 run — through the shared-geometry rename, the line/circle
de-duplication, the docstring pass and the `velocity_saturation` threading.
Not "within interval": the same counts.

## Result 2 — D15 confirmed at full sample size, and it is large

Configuration B holds both columns at Table 2.1's printed ±10 m/s. I-3DVO at
`d_sens = 4 m` goes from **11 / 500** (with `main.m`'s ±3) to **140 / 500**;
at 3 m, from 70 to 370. This was previously a 30-run pilot. **Table 2.1 as
printed is not the configuration that produced Table 2.2**, and the difference
is an order of magnitude larger than the difference between the algorithms.

## Result 3 — the I-3DVO cell at 2 m is unreachable, not mis-tuned

`sim/reachability.py`, 200 encounters, `d_sens = 2 m` (full output in
`reachability_2m.txt`):

| ownship | collisions / 200 |
|---|---|
| **kinematic — zero transient, the ceiling** | **0** |
| dynamic, saturation 0.5 / 1 / 2 / 3 | 200 |
| dynamic, saturation 5 | 192 |
| dynamic, saturation 10 | 180 |
| dynamic, saturation 50 | 180 |
| dynamic, saturation 3, re-plan every step | 29 |

Against a printed 9 / 500 = 1.8 %. The kinematic ownship — same law, no
transient — clears every encounter, so **the escape velocities are correct and
what fails is reaching them in time**. Sweeping saturation across two orders of
magnitude never gets below 90 %; the best anywhere in the family is 14.5 %, and
only with the gate fully open. The physical statement: at 2 m sensing there is
~1 s from detection to closest approach and ~1 m of displacement is needed,
against a ~1 s velocity time constant.

## Result 4 — the two columns want opposite re-plan settings

This is the structural finding, and it is why no single configuration works.

| | 3DVO-Dyn @ 4 m | 3DVO-Dyn @ 3 m | I-3DVO @ 4 m | I-3DVO @ 3 m |
|---|---|---|---|---|
| printed | 250 | 343 | 0 | 0 |
| 1e-5 gate | **245** | 493 | 11 | 70 |
| re-plan every step | 53 | 148 | **2** | **1** |

The baseline column reproduces under `ode4.m`'s gate; the I-3DVO column
reproduces under continuous re-planning. Combining them (the `mixed` row above)
gives the best result found, **16 / 18**.

That combination is a **fitted** choice and is labelled as one — but it is
attested *in kind*, because D15 establishes that `main.m` already gave the two
columns different velocity-saturation limits while Table 2.1 prints one value
for both. Whether that extended to the re-plan gate is not something any
surviving file shows.

Cells are independent runs and columns at one sensing distance share a seed, so
the mixed table is a recombination of measured columns, not a separate run.
Rebuild it with:

    python3 -m sim.table_2_2 --mix results/chapter2/table_2_2_rerun_2026-07-31.json \
        results/chapter2/table_replan_every_step.json \
        --mix-column I-3DVO-Dyn-Own --mix-out results/chapter2/table_mixed_per_column.json

## Result 5 — the last gap cannot be closed by the gate

3DVO-Dyn @ 3 m (493 measured, 343 printed) survives every configuration tested.
It also looks unfixable by an intermediate gate value: the printed 343 lies
between the 1e-5 result (493) and the re-plan-every-step result (148), so some
intermediate gate would hit it — but over the same two settings 3DVO-Dyn @ 4 m
moves *away* from its printed 250 (245 → 53), and that cell currently agrees.

**Stated as an argument, not a measurement.** It assumes the gate acts
monotonically on each cell, which two settings cannot establish. Settling it
would take one ~22-minute run at an intermediate gate (1e-2, say); it has not
been done, and until it is, "one knob cannot satisfy both" is an inference from
two points.

## What this says about the thesis

Nothing here contradicts Chapter 2's conclusions. **Every qualitative claim of
§2.4.1 reproduces**: all three methods clean at long sensing, the dynamic 3DVO
baseline collapsing once `d_sens < 6` m while the kinematic one stays clean, and
I-3DVO far ahead of the baseline exactly where the thesis says — 11 vs 245 at
4 m, 70 vs 493 at 3 m. The table's most distinctive number, 250/500, reproduces
at 245.

What does not reproduce is the *degree* of I-3DVO's advantage at the two
shortest sensing distances, and the reachability measurement says the ownship
of `main.m` + Table 2.1 could not have produced the printed 9/500 at 2 m. As
with the flight campaign's buffer constant (D6) and the Matlab's M4/M7, the
most likely reading is that **the archived scripts are near, but not identical
to, what produced the published numbers** — and here the configuration that
would close most of the gap (continuous re-planning for the I-3DVO column) is
one no surviving file supports.

`d_avoid = 10` is set once in `initialization_MC.m` and never overwritten in
`main.m`, so the archived script runs **one** sensing distance; Table 2.2's six
rows cannot come from it as archived. The single row it can produce,
`d_sens = 10`, reproduces exactly in every configuration tested.

## Files

- `CRITERION.md` — the acceptance rule, committed before the sweep
- `table_2_2_rerun_2026-07-31.json` — baseline, all 18 cells
- `table_replan_every_step.json`, `table_saturation_10_both.json`,
  `table_replan_and_saturation_10.json` — configurations A, B, C
- `table_mixed_per_column.json` — the recombination
- `reachability_2m.txt` — `sim/reachability.py` output
