# Does planning against the vehicle's own lag fix Chapter 2's dynamic column?

**No.** Measured 2026-08-02 on this box, `n = 200` per cell, seed 20260727,
1016 s on 8 cores, numpy 2.2.6 / Python 3.10.12. Raw output:
`results/chapter2/lag_margin.json`.

This is the kill experiment for direction B of `paper/DIRECTIONS.md`, and the
pre-registered kill condition fired. The reading below is the one fixed in
`DIRECTIONS.md` §2 ("How the result will be read") **before the sweep was run**,
applied without amendment.

---

## The table

Collisions per 200, I-3DVO optimal plane, dynamic ownship, `rpz = 1 m`,
velocity-loop saturation ±3 m/s (D15). The margin inflates only what the law
plans against; every arm is scored against `rpz`.

| configuration | 10 m | 6 m | 4 m | 3 m | 2 m |
|---|---|---|---|---|---|
| baseline (`τ = 0`, no margin) | 0 | 0 | **1** | **27** | 200 |
| lag `τ = 0.25` | 0 | 0 | 6 | 37 | 163 |
| lag `τ = 0.50` | 0 | 0 | 6 | 36 | 150 |
| lag `τ = 1.00` | 0 | 0 | 1 | 30 | 196 |
| const 0.25 m | 0 | 0 | 7 | 39 | 192 |
| const 0.50 m | 0 | 0 | 6 | 35 | 161 |
| const 0.75 m | 0 | 0 | 6 | 37 | **138** |
| const 1.00 m | 0 | 0 | 3 | 33 | 200 |
| const 1.25 m | 0 | 0 | 7 | **27** | 200 |
| kinematic ceiling | 0 | 0 | 0 | 0 | 0 |

The measured time constant of Chapter 2's cascade is **`τ = 0.43 s`** to 1/e,
re-fitted by the harness from the same dynamics it then flies. No arm sits at
0.43; 0.25 and 0.50 bracket it, exactly as §2 required, so **`τ = 0.50` must not
be quoted as this vehicle's constant**.

## Applying the pre-registered reading

**1. `d_sens = 10 m` is the discriminating cell, and it is flat.** §2 fixed
this: "If lag and the constants are all ~0 there, then there is **no evidence
for scaling** and the write-up must say that rather than lean on the
short-sensing cells." Every arm is 0 at both 10 m and 6 m. So: **there is no
evidence for scaling.** Said plainly, as required.

**2. A single constant matches the best lag arm everywhere.** The discriminating
comparison §2 fixed is lag against the best constant *across all five distances
at once*. Taking the best lag arm (`τ = 0.50`: 0, 0, 6, 36, 150) against
`const 0.75 m` (0, 0, 6, 37, 138) — the constant ties at 10 m, 6 m and 4 m,
loses by one collision at 3 m, and **wins by twelve at 2 m**. There is no
distance at which the lag arm is meaningfully ahead. §2's verdict for this case
was written in advance: "**a tuned constant does just as well**, in which case
the derived, manoeuvre-scaled form is decoration". It is decoration.

**3. The margin does not remove the dynamic column's collapse — it makes it
worse.** This is the result §2 named first and it goes the wrong way. At
`d_sens = 4 m` the baseline collides **1/200** and **seven of the eight margin
arms are worse** (3 to 7); the eighth, `lag τ = 1.00`, ties it at 1 — and
`τ = 1.00` is more than double the vehicle's measured 0.43 s, so the one arm
that does not lose ground is the one furthest from the derivation being tested.
At 3 m the baseline is 27/200 and the best margin arm ties it. The only cell where any margin helps is `d_sens = 2 m` —
and `results/chapter2/README.md` already established that cell as unreachable
rather than mis-tuned.

**4. The kinematic ceiling is 0 everywhere**, unchanged. The escape directions
were never the problem, which is what made the direction worth testing; it is
also what makes this a clean negative rather than an ambiguous one.

## Why the margin backfires: it fires contribution 2

Not left as a bare negative. The mechanism is visible in the sweep's own
`gain_runs` field — how many runs raised `k` under Eq (2.30):

| configuration | 10 m | 6 m | 4 m | 3 m | 2 m |
|---|---|---|---|---|---|
| baseline | 0 | 0 | **0** | **0** | 74 |
| lag `τ = 0.50` | 0 | 0 | 4 | 113 | 173 |
| const 0.75 m | 0 | 0 | 17 | 124 | 178 |
| const 1.25 m | 0 | 0 | 92 | 166 | 74 |

`results/chapter2/SPEED_GAIN.md` measured that Eq (2.30) fires in **0 of 2000**
I-3DVO runs at `d_sens ≥ 3 m`, because the optimal plane is chosen to cut the
most circular conic available and `k` can only grow on a non-elliptical one.
A margin breaks that. Inflating `rpz` widens `α_vo = arcsin(rpz / d_oi)`, which
pushes the conic hyperbolic, which hands the encounter to the short-sensing
fallback — at `d_sens = 3 m`, from 0 firings to 113. The escape then comes from
a speed increase rather than from the optimal plane's small turn, and for this
vehicle that is a worse manoeuvre.

So the margin does not simply add conservatism to the existing law: **it moves
encounters into a different branch of it.** That interaction is not in
`DIRECTIONS.md` §2's list of three ways the direction could die, and it is the
one that actually happened.

At the largest margins the mechanism reverses again — `const 1.25 m` and
`lag τ = 1.00` fall back to 74 firings at 2 m, the baseline's count, because the
intruder is then inside the inflated zone often enough that no cone can be built
at all and `sim/lag_margin.py` returns the un-inflated solution.

## What this does and does not settle

**Settled.** The manoeuvre-scaled margin `μ = τ‖Δv‖` is not a contribution at
`N = 1` on Chapter 2's population. It does not beat a tuned constant at any
sensing distance, and the cell that would have been evidence for scaling is
flat. Any revision that presents it as an improvement to Chapter 2 is
contradicted by this table.

**Not settled by this table.** Chapter 2 commands **one** escape per run — the
`ode4.m` 1e-5 re-plan gate — so this is the commit-once end of the
decision-period axis, on one intruder. `results/multi/MARGIN_CRITERION.md` §A
takes the same question to `N` intruders with the decision period as an explicit
axis, on the reading that the margin and the re-plan rate are substitutes.
That experiment is separate and its result stands or falls on its own; this one
is not evidence for it.

## Validity gate

`DIRECTIONS.md` §2.4 required, before anything here is interpreted, that the
baseline arm be **bit-identical** to `sim.monte_carlo.run_cell` on the same
seed — not "agrees within noise". `tests/test_lag_margin.py::test_the_baseline_arm_is_bit_identical_to_the_published_pipeline`
pins that at `n = 40` and is green in the 341-test suite.

**Re-checked directly at `n = 200`, the size actually swept (2026-08-02), and it
passes:**

| `d_sens` | sweep baseline | `monte_carlo.run_cell` | `gain_runs` | |
|---|---|---|---|---|
| 4 m | 1 | 1 | 0 / 0 | GATE OK |
| 3 m | 27 | 27 | 0 / 0 | GATE OK |

Equality, not agreement within noise. So the baseline arm **is** the published
law reached through a different call path, the 200 encounters are a prefix of
the published 500-run cells, and nothing other than the margin differs between
the arms above.
