# The margin and the re-planning rate are complements, not substitutes

Measured 2026-08-02 on this box, `n = 80` per cell, seed 20260801, 912 s on
7 cores. Raw output: `results/multi/margin_rate.json`. Criterion, fixed before
the harness existed and amended before any row existed:
`results/multi/MARGIN_CRITERION.md`.

**Both pre-registered kill conditions fired — including the one on this
session's own amendment.** Direction B of `paper/DIRECTIONS.md` is dead at
`N > 1` as it was at `N = 1` (`results/chapter2/LAG_MARGIN.md`), and the
substitution hypothesis that replaced it is dead too. What survives is a
different result, and a more useful one.

---

## The table

Collisions per 80. Rigid-body ownship (`sim/dynamics.py`, Table 2.1 cascade,
±3 m/s per D15), converging `stream` traffic at `count = 16`, `d_sens = 6 m`,
`rpz = 1 m`, `t_final = 40 s`. Every arm is scored against `rpz`; the margin
inflates only what the law plans against.

| margin arm | 20 Hz | 4 Hz | 1 Hz | commit-once |
|---|---|---|---|---|
| none | 80 | 80 | 80 | 80 |
| const 0.05 m | 63 | 73 | 80 | 80 |
| const 0.10 m | 36 | 64 | 80 | 80 |
| const 0.15 m | 10 | 41 | 79 | 80 |
| const 0.25 m | 2 | **1** | 65 | 80 |
| const 0.50 m | **1** | **0** | **2** | 80 |
| scaled `τ = 0.25` | 33 | 70 | 80 | 80 |
| scaled `τ = 0.43` (headline) | 7 | 33 | 78 | 80 |
| scaled `τ = 0.60` | 3 | 7 | 58 | 80 |
| scaled `τ = 0.43` + ladder | **1** | 14 | 73 | 80 |

`τ = 0.43 s` was measured by `sim.experiment_lag_margin.velocity_time_constant()`
from the same dynamics the sweep then flew, and was not a swept parameter. The
harness re-read it at run time and confirmed 0.43.

## Kill condition 1 fired: the margin is not substitutable by re-planning

§A required: "**At 20 Hz all margin arms must converge.** If they do not,
substitution is wrong and this amendment's finding is dead."

They do not converge. At 20 Hz the arms run from **80 to 1** — the largest
single effect anywhere in this experiment. **The substitution finding is dead**,
and it was this session's own hypothesis, formed from a calibration run and
written into the criterion before any collision was scored. It was wrong.

## Kill condition 2 fired: a constant beats the manoeuvre-scaled form everywhere

§A required the scaled arm to separate from every constant, with no single
constant matching it at both ends of the rate axis.

`const 0.50 m` matches or beats `scaled τ = 0.43` at **every** decision rate:
1 against 7 at 20 Hz, 0 against 33 at 4 Hz, 2 against 78 at 1 Hz, tied at
commit-once. **The scaling claim is dead**, in the exact words §6.5 fixed for
this outcome: the derived, manoeuvre-scaled form is decoration.

It also loses the conservatism tie-breaker, which §A stated with its direction
named in advance ("equal or better 5th-percentile separation at a strictly
smaller median commanded turn"). At the sparse density both `const 0.10` and
`scaled τ = 0.43` clear 0/80, and the scaled arm turns slightly less (median
0.55° against 0.65°) but achieves **worse** separation (5th percentile 1.0000 m
against 1.0803 m). Smaller turn, less clearance, same collisions. Not a win.

### Why the scaled form loses, mechanically

Its inflation is `τ‖v_target − v_own‖`, which collapses as the vehicle
converges onto its target — mean applied inflation 0.057 m at 20 Hz against
`const 0.50`'s 0.50. But **the moment the vehicle is settled is exactly when the
next intruder arrives**, and converging traffic launches intruders throughout
the run. A margin indexed to the manoeuvre in progress is smallest when the
geometry is about to change. A constant is not.

The peak tells the same story from the other side: the scaled arm's *maximum*
applied inflation reaches 1.15 m — more than twice `const 0.50` — so it is not
that the scaled arm was starved of margin. It had more available at its peak and
still lost, because the peak arrives during a manoeuvre rather than before one.

## The result that survives: they are complements

The 2×2 the table contains, and it is unambiguous:

| | commit-once | 20 Hz re-planning |
|---|---|---|
| **no margin** | 80/80 | 80/80 |
| **`const 0.50 m`** | 80/80 | **1/80** |

Neither is sufficient and both are necessary. Re-planning at 20 Hz with no
inflation collides in **every** run; a 0.5 m margin without re-planning collides
in **every** run; together they collide in one. `const 0.50` at 4 Hz clears
0/80, so the requirement is not extreme rate — it is *some* re-planning plus
*some* margin.

### Repeated at the one density that does not saturate

The moderate baseline sits at 80/80, which is a ceiling rather than headroom, so
the 2×2 above is measured against a saturated corner. It was therefore re-run at
the **sparse** density (`N = 4`, `d_sens = 10 m`), where the no-margin arm is
36/80 and nothing is at a ceiling. Same seed as the sparse rows of the main
sweep, `n = 80`, run 2026-08-02; `results/multi/margin_rate_sparse.json`:

| | commit-once | 20 Hz re-planning |
|---|---|---|
| **no margin** | 80/80 | **36/80** |
| **`const 0.50 m`** | 80/80 | **0/80** |

It holds, and it is **sharper** here, because the two mechanisms are no longer
symmetric:

- **re-planning alone helps but is not enough** — 80/80 → 36/80;
- **the margin alone does not help at all** — 80/80 → 80/80;
- **together they clear every run** — 0/80.

So the asymmetry is worth stating with the result: re-planning is partially
effective on its own and a margin is not effective on its own, and the
combination is what works. `const 0.10` also clears 0/80 here, so the sparse
density does not discriminate between margin sizes — only between having one and
not.

The conservatism numbers at this density are meaningful (collisions are 0, so
the separation percentile is computed over survivors rather than over runs cut
off at `rpz`):

| arm @ 20 Hz | collisions | median turn | 5th-pct separation |
|---|---|---|---|
| none | 36/80 | 0.42° | — (saturated with collided runs) |
| `const 0.10` | 0/80 | 0.65° | 1.080 m |
| `const 0.50` | 0/80 | 0.66° | **1.479 m** |
| `scaled τ = 0.43` | 0/80 | 0.55° | 1.000 m |

`const 0.50` buys 0.48 m more clearance than `const 0.10` for **0.01° more
turn**, and the manoeuvre-scaled arm buys the least clearance of the three. That
is the conservatism axis of §A answering against the scaled form a second time.

This corrects a reading the repo was drifting toward. `experiment_dynamic_ownship`
scores 0/480 with a rigid-body ownship and was being read as "re-planning
absorbs the vehicle's lag". It does not. That experiment runs at the `multi/`
default `margin = 0.5`; the margin was doing the work and the re-planning was
getting the credit. With the margin removed and everything else held, the same
class of ownship collides 80/80.

## The composition arm: confirmed

§A predicted that the margin would **raise** infeasible-decision counts (a wider
cone is a smaller feasible set) and that the speed ladder — the thesis's
contribution 2 generalised to `N` — would return them toward zero without giving
back the collision reduction. Both held:

| arm (20 Hz) | runs with an infeasible cycle | collisions |
|---|---|---|
| none | 0/80 | 80 |
| scaled `τ = 0.43` | **19/80** | 7 |
| scaled `τ = 0.43` + ladder | **1/80** | **1** |

The ladder removes 18 of the 19 emptied feasible sets and improves collisions
from 7 to 1 rather than trading them away. So the thesis's own contribution 2
composes with an inflated protected zone, which is a result about the thesis's
law and not about the margin form that happened to host it.

### The ladder on the constant margin too — measured 2026-08-02

The paragraph here previously said the ladder had been run only on the scaled
arm, that whether it also improves `const 0.50` was untested, and that the
composition was therefore demonstrated rather than shown optimal. That gap is
now closed. `results/multi/margin_rate_ladder.json`, same seeds, `n = 80`:

| density / rate | arm | collisions | infeasible cycles | 5th-pct sep | median turn |
|---|---|---|---|---|---|
| moderate 20 Hz | `const 0.50` | 1 | 14/80 | 1.3095 m | 5.622° |
| moderate 20 Hz | **+ ladder** | **0** | **0/80** | **1.3369 m** | **5.613°** |
| moderate 4 Hz | `const 0.50` | 0 | 35/80 | 1.2207 m | 9.842° |
| moderate 4 Hz | **+ ladder** | **0** | **0/80** | **1.2540 m** | **9.419°** |
| moderate 1 Hz | `const 0.50` | 2 | 30/80 | 1.0518 m | 21.065° |
| moderate 1 Hz | **+ ladder** | **0** | **0/80** | **1.0845 m** | **20.797°** |
| sparse 20 Hz | `const 0.50` | 0 | 0/80 | 1.4793 m | 0.660° |
| sparse 20 Hz | **+ ladder** | 0 | 0/80 | 1.4793 m | 0.660° |

**The ladder is a strict improvement on every axis measured, and free where it
is not needed.** It removes *every* infeasible cycle (14, 35 and 30 → 0), takes
the residual collisions to zero at all three rates, and does so at a **slightly
smaller** median turn and a **slightly larger** clearance — so it is not buying
safety with aggressiveness. At the sparse density, where `const 0.50` already
has no infeasible cycles, the two arms are **identical to four decimal places**:
the ladder never fires, which is exactly the inertness `multi/policy.py`
promises for `speed_gains` that are not reached.

So the composition claim is now a recommendation and not only a demonstration:
**a margin, re-planning, and the speed ladder, together.** The margin makes the
law safe, costs feasibility, and the thesis's own contribution 2 buys that back.

**The default is deliberately not changed.** `multi/policy.py`'s
`speed_gains=(1.0,)` is bit-identical to the pre-ladder behaviour and the
paper's published tables depend on that. Changing it to `(1, 2, 3)` on the
strength of this table would silently move numbers already in print. The
recommendation is recorded here and in `paper/README.md`; the decision to move
the default belongs to whoever re-runs those tables.

## Mechanism check: the prediction held, the conclusion it supported did not

§A's stated mechanism was that a constant must fail *because the manoeuvre
distribution widens with density*. The distribution does widen, as predicted —
commanded turn IQR at 20 Hz with no margin:

| density | `N` | `d_sens` | turn IQR | median turn |
|---|---|---|---|---|
| sparse | 4 | 10 m | 2.20° | 0.42° |
| moderate | 16 | 6 m | 7.11° | 3.03° |
| dense | 48 | 4 m | 13.37° | 10.73° |
| very dense | 96 | 3.5 m | 13.01° | 16.83° |

— and the effect it was supposed to produce did not appear. §A said what this
means: the mechanism is real and the conclusion drawn from it is not. A wide
manoeuvre distribution does **not** defeat a constant margin, because the
margin's job is a distance buffer against the geometry changing, not a
correction indexed to the manoeuvre in progress.

At the two dense rows everything collides (69–80 of 80 in every arm) and the
scaled margin empties the feasible set in 73/80 and 80/80 runs. Those rows carry
no comparison and are reported only for the IQR trend.

## Two defects in this harness, stated rather than buried

- **`min_separation_p5` is computed over all runs, including collided ones.**
  `CLAUDE.md` warns about exactly this: a collided run is cut off the instant it
  crosses `rpz`, so its minimum separation is always ≈ `rpz` and means nothing.
  The column is therefore meaningful **only** in the low-collision cells, which
  is where it is used above (the sparse density and `const 0.50`), and is
  garbage in the rest. It should be recomputed over survivors before it is
  quoted anywhere else.
- **The constant bracket did not span the scaled arm's maximum.** §A set the
  rungs to bracket `μ_max ≈ 0.12 m` from a one-run calibration; over 80 runs the
  population's `μ_max` is 1.15 m, ten times larger. The bracket does span the
  scaled arm's *mean* (0.057–0.141 m against rungs 0.05–0.50 m). This does not
  threaten the conclusion, and the direction matters: the constants that beat
  the scaled arm are **smaller** than its peak, so it lost while having more
  inflation available, and adding larger constants could only widen the gap.

## The densities are the criterion's, unchanged

Fixed before any row existed and not revised after: sparse (4, 10 m), moderate
(16, 6 m), dense (48, 4 m), very dense (96, 3.5 m). The rate grid runs at the
moderate density, which the calibration confirmed had headroom; the scoping
split is recorded in `multi/experiment_margin_rate.py`'s docstring and was
decided before any row existed. The density rows are not seed-paired with the
moderate row (each density draws its own stream), which is fine for a trend
across independent samples and is stated so no one reads them as paired.
