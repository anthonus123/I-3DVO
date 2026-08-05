# Criterion: does the precomputed settling table carry information that turn magnitude alone does not?

**Written 2026-08-04, before the harness existed and before any row was
produced.** Same precedent as `results/chapter2/CRITERION.md` and
`results/multi/MARGIN_CRITERION.md`. Where this document and a later reading of
the results disagree, this document wins.

## What is being tested, and why the previous pass did not test it

`T_SETTLE_HEURISTIC.md` evaluated two rules and rejected both:

- a **clearance gate** — reject an escape whose settling time exceeds the time
  budget. Infeasible: at `d_sens = 3 m` the *best available* turn is still late
  in 52 % of encounters, so the gate fires on half the population with nothing
  to switch to. **That finding stands and is not re-tested here.**
- a **uniform blend** `turn' = (1-w)|turn| + w*(pi/2)`, the same `w` for every
  encounter. `w = 0.75` improved collisions 12/60 -> 2/60 at 3 m, but the
  document correctly refused to read it as support for the settling idea: a
  larger turn improves settling time and geometric miss together, and `w -> 1`
  is a degenerate always-90-degree limit that any turn-raising rule would win.

Neither is the proposal. The proposal is that the escape's **direction** decides
how expensive it is, so the commanded magnitude should depend on the plane the
law chose. `T_SETTLE_HEURISTIC.md` §3 identified exactly that rule — "overturn
further in diagonal and vertical planes and less in horizontal ones" — and then
§5 asserted that the only experiment separating settling from geometry is one
that changes plane selection. **That assertion is wrong, and this document
exists because of it.** Matching the two arms on achieved median turn controls
the confound directly: if two rules command the same amount of turn on the same
encounters and one collides less, the difference is in *where* the turn was
spent, which is the only thing the settling table claims to know.

## The arms

All arms replace Eq (2.32)'s turn magnitude and nothing else. The safe plane
`phi` is whatever contribution 1 hands over, untouched, in every arm.

| arm | rule |
|---|---|
| `eq232` | `turn' = (|turn| + pi/2)/2` — Eq (2.32) exactly, the baseline |
| `conditioned` | `turn'` = the magnitude in `[|turn|, pi/2]` that the precomputed settling table says is fastest **in this encounter's plane** |
| `uniform` | `turn' = (1-w_u)|turn| + w_u*(pi/2)`, with `w_u` chosen so its **median commanded turn matches `conditioned`'s** |

`uniform` is the control. It is *not* a fixed `w = 0.75`: its whole purpose is
to spend the same turn budget without knowing the direction.

## The settling table the conditioned arm reads

A precomputed grid over (turn magnitude, clock angle), measured once from the
Table 2.1 cascade at 3 m/s saturation, exactly as `ANISOTROPY.md` measured it.
Two constraints on its construction, both fixed here:

- **No censored cells.** `T_SETTLE_HEURISTIC.md`'s 4 m and 3 m rows ran on a
  3 s horizon and report a ceiling for responses that never settled, so those
  medians are floors rather than measurements. The table this rule reads must
  use a horizon long enough that no grid cell hits it, and the check that none
  does is reported with the results.
- **The table is measured, never fitted.** No parameter of it is tuned against
  the collision outcome. It is built once, before the sweep, and frozen.

## Pre-registered readings

**The discriminating comparison is `conditioned` against `uniform`, at matched
median turn.** Not against `eq232`, which either arm can beat by turning more.

1. **The direction carries information** if `conditioned` collides strictly less
   than `uniform` at `d_sens = 3 m` while their median commanded turns agree to
   within **1.0 degree**, and neither must-not-regress cell is worse.
2. **The direction is decoration** if the two arms are within each other's
   binomial noise at 3 m. This is a real and reportable outcome, and it is the
   same verdict `mu = tau*||dv||` earned. It must be written up as such and not
   softened.
3. **The comparison is void** if the median turns cannot be matched to 1.0
   degree, or if the per-arm checks below fail. A void is not a negative result;
   it is a failed experiment and must be re-run or abandoned, not interpreted.

## Cells

- **Discriminating: `d_sens = 3 m`.** The only cell with headroom — 10 m and 6 m
  are flat at zero in every arm ever run here, 2 m is saturated and outside the
  settling table's validity (204/500 gain firings), and 4 m sits at 1-2/60.
- **Must-not-regress: `d_sens = 4 m` and `10 m`.** An arm that wins at 3 m and
  loses at either does not pass.
- `n = 500` per arm per cell, RNG reset per arm so every arm flies the identical
  encounter population and the comparison is paired.

## Per-arm checks that must pass before any row is read

Both are failures of the experiment, not results, and both void the comparison:

- **No arm may recruit contribution 2.** `_turns_from_bounding_lines_ch2` loops
  while `abs(turn) > pi/2`, so a rule that pushes past `pi/2` where another does
  not would fire Eq (2.30)'s speed increase in one arm only. Measured per arm;
  the reference is 0 firings and max `k` = 1, per `SPEED_GAIN.md`'s 0/2000 at
  `d_sens >= 3 m`. This is the mechanism that killed the lag margin.
- **The `eq232` arm must reproduce the regenerated baseline in-harness**, within
  binomial noise of `table_2_2.json`'s 70/500 at 3 m and 11/500 at 4 m.
  Otherwise the harness is not flying Chapter 2's law and nothing in it is
  comparable to anything.

## The turn ceiling, kept despite the matching

Matched medians already prevent an arm from winning by turning more, so this
costs nothing to satisfy. It is retained so that no later reader has to take the
matching on trust: **an arm whose median commanded turn exceeds `eq232`'s by
more than 15 degrees fails regardless of its collision count.** Turn median and
IQR are reported in the same table as collisions, for every arm.

## What a win would and would not establish

A win establishes that the commanded magnitude should depend on the escape
direction, on this vehicle model, on Section 2.4's encounter population, at one
sensing distance. It would **not** establish that the settling table transfers
to another airframe, and it must not be carried onto the `aas/` path: `tau` is
per-vehicle and AAS measured the *vertical* axis as the sloppy one (+0.555 m in
5 s), which is the opposite sign from this table.
