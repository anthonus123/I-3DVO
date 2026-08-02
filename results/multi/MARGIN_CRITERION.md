# How the N-intruder margin experiment will be read

Written 2026-08-02, **before `multi/dynamic_stream.py` existed and before any
row was produced**. Same discipline as `results/chapter2/CRITERION.md`,
`results/aas/SITL_CRITERION.md` and `results/multi/SCENARIO_CRITERION.md`: the
claim, the arms, and the reading are fixed here so the result cannot be talked
into working afterwards.

> **AMENDED 2026-08-02, after a calibration run and before any collision row
> existed.** The bracket-validation step below did what it was written to do:
> it fired, and it revealed that the question posed underneath was the wrong
> one. §A at the end of this file records the calibration numbers, the finding,
> and the corrected experiment. **Everything between here and §A is the
> original text and is left standing unedited** — it is superseded, not
> retracted, and the audit trail is the point. Where the two disagree, §A wins.

---

## Why this experiment exists, and why the N = 1 version is not enough

`paper/DIRECTIONS.md` §2 (direction B) claims that a velocity obstacle must be
inflated by a margin that **scales with the size of the commanded manoeuvre**,
`μ = τ‖Δv‖`, rather than by a constant. §6.5 of that file already conceded the
part that is not novel: tightening a constraint by a tracking-error bound is
what tube MPC does, and inflating an obstacle by a fixed radius is routine. So
the entire contribution rests on **scaled beating constant**, and nothing else.

`sim/experiment_lag_margin.py` tests that at `N = 1`, on Chapter 2's encounter
population. That is a Chapter 2 erratum with a fix. This file is about the
claim that makes it a multi-intruder paper, and it is a *different* claim with
a *different* mechanism:

**At `N = 1` the required manoeuvre is narrowly distributed; at `N > 1` it is
not.** Chapter 2's construction is one intruder from a fixed spawn box, so the
turn the law commands varies over a small range and a constant margin tuned to
the middle of it is wrong by little. With several intruders the turn is set by
the *union* of the cones: it is near zero when one distant intruder binds and
approaches `π` in dense converging traffic. A margin that must cover the largest
manoeuvre is then grossly over-conservative for the smallest, and one tuned for
the smallest is unsafe for the largest. **The wider the manoeuvre distribution,
the worse a constant must do** — so the multi-intruder case is where the scaling
claim is decidable, and the single-intruder case is where it is nearly
untestable.

That mechanism is a prediction, and it is checked directly (see "Mechanism
check" below), not merely invoked.

## The host, and why it had to be built

The margin is about a vehicle that cannot reach its commanded velocity
instantly. That rules out every kinematic runner in `multi/` — for them `τ = 0`
by construction and the margin can only ever be dead weight. The host must
therefore be:

- **the rigid-body ownship** — `multi/dynamic.py`, the thesis's own 21-state
  Spiri under the Table 2.1 cascade at `±3 m/s` (D15), decisions at 20 Hz; and
- **converging traffic** — `multi/stream.py`, each intruder launched at the
  ownship's live velocity, because `multi/scenario.py`'s fixed-collision-point
  construction is measured flat in `N` (19.5° at `N = 1`, 21.0° at `N = 24`) and
  therefore cannot pose the problem.

No runner combines those two. `experiment_dynamic_ownship` flies the rigid body
on `sample_encounter` (the flat construction) and scores **0 collisions in 480**
— no headroom, so it cannot show an improvement whatever is true.
`experiment_ladder_closed_loop` flies converging traffic but with a kinematic
ownship. `multi/dynamic_stream.py` is the missing cell, and it is written for
this experiment.

## `τ` is measured, not swept

The headline arm's `τ` is **not a free parameter**. The harness calls
`sim.experiment_lag_margin.velocity_time_constant()`, which fits the time to
1/e from the same dynamics and the same gains the sweep then flies, with no
reference to any collision outcome. It returns **0.43 s** on this box. That
number goes into the headline arm and nothing about the sweep may change it.

Two flanking arms at `τ = 0.25` and `τ = 0.60` are **sensitivity, and are
labelled as such**. They exist so a reader can see the result is not a
knife-edge at 0.43. They are not permitted to become the headline: if the
0.43 arm fails and a flanking arm succeeds, **the claim has failed**, because
the claim is that the vehicle's own measured constant is the right margin.

## The arms

| arm | margin applied when planning |
|---|---|
| `none` | 0 — the paper's law with no inflation at all |
| `const 0.25` … `const 1.50` | a fixed inflation, six rungs |
| `scaled τ=0.43` | `τ‖v_target − v_own‖`, **τ measured** — the headline |
| `scaled τ=0.25`, `scaled τ=0.60` | sensitivity flanks |
| `scaled τ=0.43 + ladder` | the headline arm with `speed_gains=(1,2,3)` |

The collision test is scored against `rpz` in every arm. The margin inflates
only what the law *plans* against. Inflating the scoring radius too would be
marking its own homework, and `sim/lag_margin.py` already makes that choice for
the same reason.

## The constant bracket must span the scaled arm — this is the crux

A constant margin that is simply *smaller on average* than the scaled one is
not a control; it is a straw man. So:

**The harness records the mean and the 95th percentile of the inflation each
arm actually applied.** The constant rungs are then required to bracket the
scaled arm's mean from both sides. If the scaled arm's mean applied inflation
falls outside `[0.25, 1.50]`, the bracket is wrong and **the sweep is void and
must be re-run with a corrected bracket** — not interpreted.

This is the single condition most likely to be attacked in review, and it is
the one fixed hardest here.

## The reading, fixed now

1. **The discriminating comparison is the scaled arm against the BEST CONSTANT
   ARM, across every density at once.** Not against `none`, which any inflation
   beats. A constant that wins at one density and loses at another is not a
   competitor. **A single constant that matches or beats the scaled arm at every
   density kills the claim**, and the write-up then says the derived form is
   decoration — which `DIRECTIONS.md` §6.5 already declared an allowed outcome.
2. **Headroom is a precondition, not a result.** If the `none` arm collides in
   fewer than 5 % of runs at every density, there is nothing to improve and the
   sweep is **VOID** — reported as such, with no claim either way. Chasing a
   harder density *after* seeing the rows is forbidden; the densities are fixed
   in the table below and may not be changed once a row exists.
3. **Over-conservatism is measured, not waved at.** Every arm reports median
   commanded turn and 5th-percentile separation. A margin that removes
   collisions by turning hard in every encounter is not an improvement, and the
   sparsest density is where that shows.
4. **`n = 80` per cell is small.** Differences of one or two collisions are not
   results. A difference is called only when a two-proportion test clears
   Bonferroni across the cells reported.

## Mechanism check (the prediction that makes this multi-intruder)

The claim above says a constant must fail *because the manoeuvre distribution
is wide*. That is checkable independently of the collision counts: the harness
records the **interquartile range of the commanded turn** at every density. The
prediction, recorded before the run:

- the turn IQR grows with density; and
- the density at which the scaled arm's advantage over the best constant is
  largest is a **high-IQR** density, not a low-IQR one.

If collisions favour the scaled arm but the IQR is flat across densities, then
the stated mechanism is wrong even though the result came out — and the
write-up must say the effect is real and the explanation is not established.

## The composition arm (`scaled + ladder`)

`DIRECTIONS.md` §2 notes that the margin can **empty** the feasible set, and
calls the thesis's own contribution 2 the honest fallback. `multi/policy.py`'s
speed ladder is that contribution generalised to `N`. Nobody has run the two
together. The prediction:

- the scaled margin **raises** `infeasible_decisions` against `none`, because a
  larger inflation is a wider cone; and
- the ladder returns it toward zero **without** giving back the collision
  reduction.

Read as: if the ladder restores feasibility but collisions rise back to the
`none` arm's level, the composition has failed and the two mechanisms are in
conflict — a reportable negative result, and an interesting one.

## Densities (fixed; may not be changed after a row exists)

Converging `stream` traffic, `spawn_range` tracking `d_sens`, `t_final = 40 s`,
`rpz = 1 m`, ownship 1 m/s, `n = 80` runs per cell, seed `20260801`.

| label | `count` | `d_sens` | `spawn_range` |
|---|---|---|---|
| sparse | 4 | 10.0 | 12.0 |
| moderate | 16 | 6.0 | 7.0 |
| dense | 48 | 4.0 | 5.0 |
| very dense | 96 | 3.5 | 4.0 |

Chosen because `experiment_ladder_closed_loop` measured a kinematic ownship at
`N = 96, d_sens = 3.5 m` colliding **22/80**, so headroom exists at the bottom
of this table, and a rigid-body ownship can only do worse. `sparse` is the
over-conservatism control and is expected to be near zero in every arm.

---

# §A. Amendment, 2026-08-02 — the calibration fired, and it changed the question

Written after the calibration run below and **before any collision row of the
amended experiment existed**. No arm had been scored when this was written.

## What the calibration measured

`multi/dynamic_stream.py` was smoke-run at `count = 16`, `d_sens = 6 m`,
`spawn_range = 7 m`, `τ = 0.43 s`, no fixed margin, and the inflation it
actually applied was recorded per decision:

| statistic of the applied `μ` | value |
|---|---|
| mean | **0.040 m** |
| median | 0.025 m |
| p90 | 0.088 m |
| p95 | 0.098 m |
| **max** | **0.117 m** |

Against a pre-registered constant bracket of `[0.25, 1.50]` and the paper's own
default `margin = 0.5`. So the bracket condition fired: the scaled arm's mean
inflation is a **sixth** of the smallest constant rung it was to be tested
against. Under the original text that voids the sweep.

## Why `μ` is small, and why that is not a bug

The obvious reading — that the closed form is being mis-discretised, with the
current velocity substituted for the velocity at which the command was issued —
was checked and is **wrong**. The instrumented decision trace:

| `t` [s] | turn [deg] | `μ` [m] | tracking error [m/s] |
|---|---|---|---|
| 3.95 | 15.59 | 0.117 | 0.000 |
| 4.00 | 13.26 | 0.099 | 0.228 |
| 4.05 | 11.54 | 0.087 | 0.202 |
| 4.20 | 5.83 | 0.044 | 0.104 |
| 4.45 | 2.28 | 0.018 | 0.041 |

`corr(turn, μ) = 0.9999` across all 71 decisions, and the first cycle of the
manoeuvre carries the full value: a 15.59° turn at 1 m/s is `‖Δv‖ = 0.272 m/s`,
so `τ‖Δv‖ = 0.117 m`, which is exactly what was applied. The decay afterwards is
correct, not lossy, because **`obstacle.build` is called with the ownship's
actual current position and velocity every cycle**. The displacement already
accrued is therefore in the geometry, and `μ` only ever has to cover the
displacement still to come. Planning from where you are and inflating by the
offset you will accrue from here is self-consistent.

## The finding: the margin and the re-plan rate are substitutes

That is the result, and it is worth more than the comparison it displaced.

A vehicle that **commits once** must carry the whole manoeuvre's lag offset in
its margin — Chapter 2's `ode4.m` gate is exactly that, and it collides 245/500
at `d_sens = 4 m`. A vehicle that **re-plans at 20 Hz** never accumulates the
offset in the first place, because every cycle re-plans from the displaced state
it has actually reached. Its peak required inflation here is `0.117 m` against
`rpz = 1 m` — about a tenth of the protected zone.

This names a mechanism the repo had already measured three times without
connecting: `experiment_dynamic_ownship`'s 0 collisions in 480 with a rigid-body
ownship (re-planning absorbed the lag), Chapter 2's dynamic-column collapse
(commit-once did not), and `paper/DIRECTIONS.md` §5's "re-planning is what
matters". It also closes the multi-intruder chain: commit-once breaches 79 % of
converging `N = 2` encounters, so one **must** re-plan at `N > 1` — and
re-planning is what makes the margin nearly free.

## The corrected experiment

**Decision period on one axis, margin arm on the other.** The original design
held the decision period at 20 Hz, which is precisely where the margin cannot
matter, so it could only ever have returned "the constant wins" as an artefact.

Kill conditions, and this design has somewhere they can actually fire:

1. **At 20 Hz all margin arms must converge.** If they do not, substitution is
   wrong and this amendment's finding is dead.
2. **At long decision periods the scaled arm must separate from every constant**,
   with no single constant matching it at both ends of the decision-period axis.
   If one does, the scaling claim is dead — the outcome `DIRECTIONS.md` §6.5
   already declared allowed — and the honest report is that the derived form is
   decoration and re-planning is the whole story.
3. **Headroom, unchanged from the original text**, and now confirmed rather than
   assumed: the calibration run collided at `t = 9.27 s` at `count = 16`,
   `d_sens = 6 m` with no margin at all. The precondition is met at moderate
   density, not only at `count = 96`.

Decision periods: **0.05 s (20 Hz), 0.25 s, 1.00 s, and commit-once**
(`replan=False`), fixed now.

**Corrected constant bracket.** Constants must bracket the scaled arm's
**maximum** applied inflation, `μ_max ≈ 0.12 m`, not its mean — the max is the
quantity that has to be covered. Rungs: **0.05, 0.10, 0.15, 0.25, 0.50 m**. The
0.50 rung is retained because it is `multi/`'s own published default and a
reader will ask what it does here.

## The conservatism axis, with its direction named

Stated now so it cannot become a post-hoc consolation prize. A tie on collisions
is a **positive** outcome for the scaled arm if and only if it also shows:

> **equal or better 5th-percentile separation at a strictly smaller median
> commanded turn** than the best constant, at the sparse density.

Anything less than both is a tie, and is reported as a tie.

## What carries over unchanged from the original text

`τ = 0.43 s` is still measured by `sim.experiment_lag_margin.velocity_time_constant()`
and is still not a swept parameter. The collision test is still scored against
`rpz` in every arm. The densities in the table above are unchanged. The
mechanism check (turn IQR against density) is unchanged. `n = 80` per cell and
the Bonferroni requirement are unchanged.

## Relation to the `N = 1` sweep

`sim/experiment_lag_margin.py` runs Chapter 2's population under the `1e-5`
re-plan gate, which commands exactly one escape per run. That is the
**commit-once end of this experiment's decision-period axis**, on a different
population and a different law. The two are therefore not a caveat on each
other — they are the two ends of one curve, and the write-up should present them
that way.
