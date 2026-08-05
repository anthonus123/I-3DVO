# Projecting the encounter forward by `t_settle` to set the overturn

**Exploratory, measured 2026-08-05 on this box at `n = 200` per arm per cell.
No criterion was fixed in advance and nothing here is scored.** The rule's form
was corrected twice while looking at these very numbers, so this population
cannot also be its evidence. What it establishes is that the direction is worth
a pre-registration; it does not establish that it works.

`sim/experiment_projected.py`, `results/chapter2/projected_n200.json`, seed
20260727, 438 s.

## The rule

Eq (2.32) overturns by a fixed blend, `(|turn| + pi/2)/2`, in which the
ownship's actual response appears nowhere. The proposal puts the response in,
and it enters through the **geometry** rather than as a correction term:

> the cone says 40 degrees — but you will not *be* at 40 degrees for `t_settle`
> seconds, so ask what the cone demands at the configuration you will be in by
> then.

Holding the safe plane `phi` that contribution 1 chose:

    turn <- what the law commands now
    repeat:
        t_s  <- t_settle(turn, phi)              # ANISOTROPY.md's table, as-is
        if t_s >= t_cpa: turn <- pi/2; stop      # decided before you get there
        advance both aircraft by t_s on their current courses
        turn <- max(turn, what the cone demands THERE)

`d_oi` shrinks under the projection, so `alpha_vo` widens and the re-solve hands
back a larger turn directly. **There is no scan over candidate angles**: the only
loop is the fixed point between `turn` and `t_settle(turn)`, monotone by
construction, and it converges in a median of **1 iteration**.

## The result

Paired; every arm flies the identical population. `w75` is the retune of
`RETUNE_CRITERION.md` at a fixed `w = 0.75`; `always90` is its degeneracy
control. Turn is the median commanded, in degrees.

| `d_sens` | `eq232` | `projected` | `always90` | `w75` |
|---|---|---|---|---|
| **10 m** | 0/200 — 60.45° | **0/200 — 60.45°** | 0/200 — 90.00° | 0/200 — 75.23° |
| **6 m** | 0/200 — 64.09° | **0/200 — 65.91°** | 0/200 — 90.00° | 0/200 — 77.05° |
| **4 m** | 1/200 — 69.96° | **0/200 — 90.00°** | 0/200 — 90.00° | 0/200 — 79.98° |
| **3 m** | 27/200 — 75.00° | **0/200 — 90.00°** | 0/200 — 90.00° | 2/200 — 82.50° |

McNemar exact, one-sided, against `eq232`: at 3 m the projection saves **27
encounters and loses 0**, `p = 7.5e-9`.

**The baseline arm reproduces the population.** `eq232` gives 27/200 = 13.5 % at
3 m against `results/table_2_2.json`'s 70/500 = 14.0 %, and 1/200 against
11/500 at 4 m. So the harness is flying Chapter 2's law.

### What the table says

**The projection matches `always90` on collisions — zero everywhere — at a
median 29.6 degrees less turn at 10 m and 24.1 less at 6 m.** At 10 m it adds
*nothing at all*: 60.45° is Eq (2.32)'s own median, i.e. the projection looked at
4 s of budget against 1.4 s of settling and correctly asked for no overturn. At
3 m it saturates in 91.5 % of runs and asks for everything. That is the
"spend it only where it is needed" profile, and it is the axis on which both
blind rules lose:

- against **`w75`** — equal or better collisions (0 against 2 at 3 m) at
  **14.8 degrees less turn at 10 m** and 11.1 less at 6 m;
- against **`always90`** — identical collisions at 29.6 degrees less at 10 m.

At `d_sens = 4 m` the commanded-turn **IQR is 16.82** with 59.5 % saturated, so
the arm is genuinely resolving per encounter there rather than switching on
`d_sens`.

**Minimum turn is preserved where the dynamics do not threaten it**, which is
the objective the parent method [27] and contribution 1 both exist to serve, and
which the `w` retune abandons uniformly.

## Two defects found on the way, both mine, both recorded

Neither is a property of the idea. Both produced a *silent wrong answer* rather
than an error, and the second is why the first version of this file would have
reported the direction dead.

- **Projecting past closest approach.** Separation *grows* again after `t_cpa`,
  so an advanced configuration taken from beyond it looks clear when what
  actually happened is that the encounter was decided while the ownship was
  still turning. Caught by smoke test: a 3 m encounter that should saturate
  reported no overturn at all. Fixed by clamping the projection at `t_cpa`.
- **Seeding the fixed point at the inverted raw turn.** `raw = 2*turn -
  sign(turn)*pi/2` is exact to 1e-15, but on the ellipse path a near-zero raw is
  `_select_ellipse_turn`'s **sentinel** for "this side is unavailable"
  (`DEAD_BAND = 0.1` rad), not a geometric escape. Two things then go wrong at
  once: the arm commands the sentinel (~4°) as if it were a turn, and
  `t_settle(sentinel) ~ 0` makes the projection conclude there is time to spare.
  Measured at 3 m: the 7.5 % of runs left unsaturated held **11 of that arm's 11
  collisions** — a 73 % rate against 13.5 % for the cell. `DIRECTION.md` had
  already documented this trap and it was walked into anyway.

  Fixed by seeding at the turn the law commands, which is also the literal form
  of the proposal ("if I command *this*, will I have got there in time?").

The raw-seeded arm is kept in the harness as `projected` and its numbers are
reported here, because they are the measurement that located the sentinel:

| `d_sens` | `projected` (raw-seeded) | median turn |
|---|---|---|
| 10 m | 3/200 | 38.18° |
| 6 m | 8/200 | 70.98° |
| 4 m | 9/200 | 90.00° |
| 3 m | 11/200 | 90.00° |

At 10 m it under-turns to 38° and collides where Eq (2.32) does not. That is
`T_SETTLE_HEURISTIC.md` §4's kill reading firing for a third time: `eps` buys
**achieved-miss margin**, not transient absorption, so any rule that reclaims it
on dynamics grounds gives the margin away.

## What this does NOT establish

- **It is not scored.** No criterion existed before the harness. The rule's form
  was corrected twice against this population — that is exactly the
  researcher-degrees-of-freedom problem `CRITERION.md`,
  `DIRECTION_CRITERION.md` and `MARGIN_CRITERION.md` exist to prevent, and it
  disqualifies these rows as evidence for the rule. **A pre-registration and a
  scoring run on a disjoint population are required before any claim.**
- **`n = 200`, not 500.** `CLAUDE.md` already calls 500 small for rates in the
  low percent. The 1-vs-0 at 4 m is nothing; only the 27-vs-0 at 3 m is large.
- **The projection SUPPLEMENTS Eq (2.32); it does not replace it.** The floor at
  the law's own turn is load-bearing — removing it is the `projected` column
  above. So this is not "the vehicle's response replaces the constant", which
  was the original framing. Eq (2.32) is still doing the achieved-miss work and
  the projection adds the dynamics on top.
- **2 m is not run**, and the settling table is invalid there anyway: 204/500
  gain firings (`SPEED_GAIN.md`) put the encounter outside the fixed-speed
  response the table was measured from.
- **Nothing here transfers to `aas/` or to the flight path.** `t_settle` is
  per-vehicle, AAS measured the *vertical* axis as the sloppy one (+0.555 m in
  5 s, the opposite sign from this table), and `i3dvo.dynamics_heuristic` is on
  the 47-run bit-exact golden path.

## What a pre-registration would have to fix

- **A disjoint tuning/scoring split**, as `RETUNE_CRITERION.md` does — the rule
  has no free constant, but it now has a *form* that was chosen here.
- **The turn ceiling applies to this arm too.** It passes trivially at 10 m
  (+0.0°) but the ceiling must still be declared, or the arm is scoring itself
  on a metric `always90` maximises.
- **`always90` and `w75` are the controls**, both mandatory. The interesting
  comparison is no longer against Eq (2.32) — every arm beats it at 3 m — but
  against `always90` **on turn at equal collisions**, which is the only axis
  where the projection claims anything.
- **`d_sens = 8 m` and `2 m`** to complete the column, and `n = 500`.
