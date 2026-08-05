# Does the precomputed settling table carry information turn magnitude does not?

**No. Measured 2026-08-04 on this box at `n = 500` per arm per cell, scored
against `results/chapter2/DIRECTION_CRITERION.md`, which was committed before
the harness existed.** At the discriminating cell a direction-conditioned rule
is indistinguishable from a control that spends the same turn budget knowing
nothing about direction (54/500 against 58/500, `z = -0.40`), and at both
must-not-regress cells it is far worse (66/500 against 0/500 at 4 m, `z = 8.4`;
12/500 against 0/500 at 10 m, `z = 3.5`). The criterion's reading 2 fires:
**the direction is decoration.** Reading 1 fails on both of its conditions.

`sim/experiment_direction.py`, `results/chapter2/direction.json`, 1011 s.

**Harness note, 2026-08-05.** The `uniform` control was removed from
`sim/experiment_direction.py` when the `w` blend was dropped from the repo, so
the rows below are **no longer regenerable from that file** -- the two-arm
harness reproduces `eq232` and `conditioned` only. The recorded result stands;
the code that produced the control column is at commit `9fce24f`, and
`direction.json` retains its numbers.

## The result

Every arm flies the identical paired population; `eq232` is Eq (2.32) exactly.

| `d_sens` | arm | collisions | turn median | turn IQR | survivor sep p5 | match |
|---|---|---|---|---|---|---|
| **3 m** *(discriminating)* | `eq232` | 70/500 | 75.37° | 8.37° | 1.065 m | — |
| | `conditioned` | 54/500 | 76.64° | 8.85° | 1.081 m | |
| | `uniform` (`w = 0.547`) | 58/500 | 76.74° | 7.59° | 1.074 m | 0.11° |
| **4 m** *(must-not-regress)* | `eq232` | 11/500 | 69.55° | 4.99° | 1.133 m | — |
| | `conditioned` | **66/500** | 75.23° | 8.86° | 1.562 m | |
| | `uniform` (`w = 0.633`) | **0/500** | 74.98° | 3.66° | 1.339 m | 0.25° |
| **10 m** *(must-not-regress)* | `eq232` | 0/500 | 60.45° | 1.82° | 3.645 m | — |
| | `conditioned` | **12/500** | 70.91° | **45.00°** | 1.980 m | |
| | `uniform` (`w = 0.680`) | **0/500** | 71.07° | 1.17° | 4.341 m | 0.16° |

All three matches are inside the 1.0° tolerance, so no cell is void. No arm
recruited contribution 2 anywhere (`k > 1` in 0 runs, max `k` = 1) -- the
mechanism that killed the lag margin, checked per arm rather than inherited.

## Why it fails, and it is the variance rather than the mean

At 10 m the conditioned arm's commanded-turn **IQR is 45.00° against the
control's 1.17°**, at the same median. Its *median* survivor separation is the
best in the row (4.709 m) while its **5th percentile is the worst** (1.980 m
against 3.645 and 4.341). So the rule is not systematically under-turning; it
is under-turning on a *subset*, and that subset is where the collisions come
from.

The mechanism is visible in `ANISOTROPY.md`'s own table. The settling surface
has its cheap region at **small turns in near-vertical planes** -- 0.210 s at
15°, against 1.310 s horizontal. Where the safe plane is near-vertical, the
scan over `[raw, 90°]` therefore takes a magnitude close to the geometric
minimum. That is the fastest escape to *fly*, and it is also the escape with no
miss-distance margin left. At 3 m the cone already forces large turns, so the
window is narrow and the rule cannot do much harm; at 4 m and 10 m the window
is wide and it does.

This is the earlier finding arriving with consequences: **`eps` is an
achieved-miss margin** (`T_SETTLE_HEURISTIC.md` §4: removing Eq (2.32) collapses
3 m to 38/60). Optimising settling time alone spends exactly the quantity
Eq (2.32) exists to buy.

## What is left standing

- **The anisotropy is real** and `ANISOTROPY.md` is unaffected. A 15° vertical
  escape does settle 6.2x faster than the same turn taken horizontally.
- **Turn magnitude matters, and so does applying it consistently.** The
  `uniform` control is the best arm in the table: 0/500 at both 4 m and 10 m
  against Eq (2.32)'s 11 and 0, at a turn median ~5° larger and an IQR *smaller*
  than Eq (2.32)'s at 4 m. That is the `w` retune of `T_SETTLE_HEURISTIC.md` §4
  arriving through an independent implementation whose baseline arm reproduces
  `table_2_2.json` exactly.
- **It is still the confounded comparison.** `uniform` beats `eq232` by turning
  more, which is the degenerate direction the criterion's turn ceiling exists to
  bound. It is inside the ceiling (5.4° at 4 m, 10.6° at 10 m, both under 15°),
  but "turn more" is not a discovery about direction.

## Two implementation defects found on the way, both recorded

Neither is a property of the idea; both are why an earlier run of this file
reported 41/500 at 3 m and 56/500 at 4 m, which are **void and discarded**.

- **A single seed across sensing distances.** `monte_carlo.cell_jobs` gives each
  distance `seed + i`, so a harness seeding every cell alike flies a different
  population from the regenerated baseline. Caught by the criterion's second
  per-arm check: the `eq232` arm read 98/500 where the table gives 70/500.
- **Patching `ellipse_turns` changes three things, not one.**
  `_select_ellipse_turn` reads a near-zero turn as *this side is unavailable*
  (`DEAD_BAND = 0.1` rad) and otherwise takes the smaller-magnitude side.
  Eq (2.32) emits near-zero exactly when the raw escape needed ~90° the other
  way, so a rule that never emits it silently overrides **availability** and
  **side selection** as well as magnitude. The ellipse fraction varies strongly
  with `d_sens`, which is what made the first run's 3 m and 4 m rows disagree in
  a way that made no physical sense.

  The fix: the law runs **unpatched**, and the arm re-magnitudes the turn it
  already selected. Eq (2.32) is affine and therefore exactly invertible,
  `raw = 2*turn - sign(turn)*pi/2`, so nothing is lost. Three checks hold:
  the inversion is exact to 1e-15; `eq232` reproduces `table_2_2.json` exactly
  (70 / 11 / 0); and `uniform` at `w = 0.5`, algebraically Eq (2.32), is
  bit-identical to it in all three cells, which is what validates the `v_target`
  rebuild and the gain handling. The last is kept as a regression test.

Separately: `results/chapter2/overturn.py` applies `abs()` to the signed
`arctan(y/x)` in its copy of `ellipse_turns`, so its `w` sweep is not exactly
Eq (2.32) on elliptical encounters. Recorded, not inherited.

## What this does and does not close

It closes the direction-conditioned **magnitude** rule: given the plane, using
the settling table to choose how far to turn is measured to be worthless at the
discriminating cell and harmful elsewhere. It does **not** speak to
`T_SETTLE_HEURISTIC.md` §5's plane-selection experiment, which changes
contribution 1 and is a different intervention.

A variant that floors the scan at Eq (2.32)'s own turn -- using the table only
to choose among magnitudes that already satisfy the margin -- is a **post-hoc
hypothesis formed after seeing these rows** and is not scored here. It would
need its own criterion committed in advance. Note what these rows predict for
it: with the floor in place it can only ever turn more than `eq232`, which is
what `uniform` already does better, so the honest prior is that it reproduces
`uniform` rather than beating it.
