# Criterion: is Eq (2.32)'s 50/50 blend undertuned?

**Written 2026-08-05, before the harness existed and before any row was
produced.** Same precedent as `results/chapter2/CRITERION.md`,
`results/chapter2/DIRECTION_CRITERION.md` and
`results/multi/MARGIN_CRITERION.md`. Where this document and a later reading of
the results disagree, this document wins.

## The claim

Eq (2.32) is `turn' = (|turn| + pi/2)/2` — a fixed 50/50 blend between the
geometric turn the cone requires and a straight-up 90 degrees. Contribution 3
justifies it as absorbing the ownship's transient. **The claim to be scored is
that the 50/50 is undertuned: a single retuned blend weight `w`, held fixed
across the whole table, reduces collisions in the I-3DVO-Dyn-Own column at short
sensing without regressing any cell, at a stated cost in commanded turn.**

Generalised, `turn' = (1-w)|turn| + w*(pi/2)`, so `w = 0.5` is Eq (2.32) exactly
and `w = 0` removes it.

## Where the claim comes from, and why neither source can score it

Two exploratory runs point the same way. **Neither is admissible as evidence for
this claim**, for the same reason in both cases: the value of `w` was chosen
after looking at the population it was then scored on.

- `T_SETTLE_HEURISTIC.md` §4, `n = 60`: `w = 0.75` gives 0/60 at `d_sens = 4 m`
  and 2/60 at 3 m, against Eq (2.32)'s 2/60 and 12/60. Its `w` grid was
  `{0, 0.5, 0.75}` on seed 20260727 — the scoring seed. Its harness
  (`results/chapter2/overturn.py`) also applies `abs()` to the signed
  `arctan(y/x)`, so its sweep is not exactly Eq (2.32) on elliptical encounters.
- `DIRECTION.md`, `n = 500`: the `uniform` control gives **0/500 at 4 m against
  Eq (2.32)'s 11/500**, and 0/500 at 10 m, on a correct implementation whose
  baseline arm reproduces `table_2_2.json` exactly. But its `w` was **calibrated
  per cell** (0.547 / 0.633 / 0.680) to match another arm's median turn on that
  same population. A per-cell `w` calibrated on the scored data is a fit with
  three points and three knobs, not a rule. `CRITERION.md` already fixed the
  standard: *"Per-cell tuning is not an explanation; it is a curve fit."*

So the number in the headline — 11/500 to 0/500 — is real and was correctly
measured, and it is **not yet an improvement claim**. This document exists to
turn it into one.

## Selection and scoring are on disjoint populations

`w` is chosen on a **tuning** population and scored on the **frozen** one. Both
are fixed here.

- **Tuning seed `20260805`.** Cells `d_sens in {10, 6, 4, 3} m`, `n = 500`,
  I-3DVO-Dyn-Own only. Per-distance seeds are `20260805 + i` in the order
  `sim.monte_carlo.SENSING_DISTANCES` lists them, exactly as `cell_jobs` does —
  a harness that seeds every distance alike flies a different population from
  the baseline, which is the defect `DIRECTION.md` caught and voided a run over.
- **Scoring seed `20260727`.** The population `results/table_2_2.json` was
  regenerated on. Nothing is selected on it.

### The selection rule, fixed now

Grid: `w in {0.55, 0.60, 0.65, 0.70, 0.75, 0.80}`. Then, on the tuning
population:

1. Discard any `w` whose median commanded turn exceeds the `w = 0.5` arm's by
   more than **15 degrees at any tuning cell** (the ceiling, below). This is
   applied at selection so the scoring run is not spent on an arm already
   disqualified.
2. Among the survivors, keep those with **zero collisions at 4 m, 6 m and
   10 m**.
3. If that set is non-empty, take the **smallest** such `w`.
4. If it is empty, take the smallest `w` minimising `collisions(4 m) +
   collisions(3 m)` subject to zero at 6 m and 10 m; if no `w` achieves zero at
   6 m and 10 m, **the selection fails and no scoring run is made** — that
   outcome is reported as it stands.

Smallest-`w` tie-breaking is not cosmetic. Minimum turn is the objective the
parent method [27] and contribution 1 both exist to serve, so the rule must
prefer the least departure from it; without that, the selection drifts toward
`w = 1` for free.

**The selected `w*` is written into this file's companion results document
before the scoring run starts, and is not revisited.** One value, one run.

## The arms of the scoring run

| arm | rule | role |
|---|---|---|
| `eq232` | `w = 0.5` | baseline, regenerated in-harness |
| `retune` | `w = w*` from the tuning run | **the claim** |
| `always90` | `w = 1.0` | degeneracy control |
| `floor` | `turn' = max(\|turn\|, T*)`, `T*` = `retune`'s median commanded turn on the **tuning** population, per cell | mechanism control |

`always90` and `floor` are controls, not candidates. Neither can win this
document's claim; each exists to constrain how the claim may be worded.

## Cells

- **Primary: `d_sens = 4 m` and `3 m`.** The only two cells of the I-3DVO column
  with headroom — regenerated at 11/500 and 70/500.
- **Must-not-regress: `10 m`, `8 m`, `6 m`.** All three regenerate at 0/500.
- **Reported, not scored: `2 m`.** Regenerates at 500/500, so it cannot regress,
  and it is the one cell where Eq (2.30)'s speed increase fires heavily
  (204/500, `SPEED_GAIN.md`), which makes the arms non-comparable there. An
  improvement at 2 m is reportable and does **not** count toward the claim.
- **Reported, not scored: 3DVO-Dyn-Own at 4 m and 3 m.** See "the scope
  question" below.

`n = 500` per arm per cell, RNG reset per arm, so every arm flies the identical
encounter population and every comparison is paired.

## The implementation constraint, inherited and not negotiable

`DIRECTION.md` established that **patching `dynamics_heuristic` or
`ellipse_turns` changes three things, not one**: `_select_ellipse_turn` reads a
near-zero turn as *this side is unavailable* (`DEAD_BAND = 0.1` rad), and
Eq (2.32) emits near-zero exactly when the raw escape needed ~90 degrees the
other way, so a rule that never emits near-zero silently overrides
**availability** and **side selection** as well as magnitude.

The law therefore runs **unpatched**, and the arm re-magnitudes the turn the law
already selected. Eq (2.32) is affine and exactly invertible,
`raw = 2*turn - sign(turn)*pi/2`, so nothing is lost. Reuse
`sim/experiment_direction.py`'s wrapper; do not write a second one.

Two consequences to carry into the write-up rather than rediscover:

- The recovered `raw` on the hyperbolic path is `FIRST_PASS_GAIN * arctan(...)`
  with `FIRST_PASS_GAIN = 1.1`, not the bare geometric turn. Any "excess over
  the geometric minimum" reported here is excess over that.
- `raw` is **signed**, and on the ellipse path `arctan(y/x)` can carry the
  opposite sign to its bound. The blend must be written `(1-w)*raw +
  w*bound*pi/2`, not `sign(turn)*((1-w)|turn| + w*pi/2)`.

## Per-arm checks that must pass before any row is read

All four are failures of the experiment, not results. Any one of them voids the
comparison; a void is re-run or abandoned, never interpreted.

- **The `eq232` arm reproduces `results/table_2_2.json` exactly** in the I-3DVO
  column: 0 / 0 / 0 / 11 / 70 / 500 at 10 / 8 / 6 / 4 / 3 / 2 m. `DIRECTION.md`
  achieved exact reproduction with this wrapper, so exactness is demanded, not
  agreement within noise.
- **`retune` at `w = 0.5` is bit-identical to `eq232`** in every cell. This is
  what validates the `v_target` rebuild and the gain handling, and it is kept as
  a regression test.
- **No arm recruits contribution 2 at `d_sens >= 3 m`**: 0 gain firings, max
  `k = 1`, per `SPEED_GAIN.md`'s 0/2000. `_turns_from_bounding_lines_ch2` loops
  while `abs(turn) > pi/2`, and every arm here compresses toward `pi/2` rather
  than past it, so the clause should stay inert — measured per arm, not assumed.
  This is the mechanism that killed the lag margin.
- **No arm introduces degenerate runs** (D14) beyond the baseline's count of 0.

## The turn ceiling

**An arm whose median commanded turn exceeds `eq232`'s by more than 15 degrees
at any scored cell fails, regardless of its collision count.** Re-checked on the
scoring run even though the selection already applied it.

The ceiling has teeth here and is not a formality. Predicting it from
`DIRECTION.md`'s scoring-seed medians — a prediction only; the selection uses
the tuning run's own medians — at 10 m `eq232` commands 60.45 degrees, so the
recovered raw is ~30.9 and `w = 0.75` commands ~75.2, **+14.8 degrees, just
inside**, while `w = 0.80` commands +17.7 and is **out**. Anything above
`w ~ 0.755` is expected to be disqualified at 10 m before its collisions are
looked at. 10 m is the binding cell because it is where the cone asks least and
so where a fixed blend adds most.

`always90` breaches the ceiling by construction (~+29.6 degrees at 10 m). That
is expected of a degeneracy control and is not a void; it is the point of
including it.

Turn median, turn IQR, and median excess over the recovered raw are reported in
the same table as collisions, for every arm and every cell.

## The test

The design is paired — all arms fly the identical encounters — so the test is
**McNemar's exact test on discordant pairs, one-sided**, at each primary cell.
Per-run collision booleans are recorded so the pairing is real and not asserted.
Two primary cells, so **Bonferroni alpha = 0.025**.

Unpaired two-proportion tests are not used and their p-values are not reported;
they throw away the pairing the harness pays for.

## Pre-registered readings

1. **The retune is an improvement** if all of: fewer collisions at **both** 4 m
   and 3 m, each significant at McNemar Bonferroni 0.025; **zero** collisions at
   10 m, 8 m and 6 m; the turn ceiling holds at every scored cell; and every
   per-arm check passes.
2. **The retune is a partial improvement** if it is significant at one primary
   cell and not worse at the other, with the must-not-regress cells and the
   ceiling still holding. This is a weaker result and must be written as
   weaker — not as reading 1 with a caveat.
3. **The retune is not an improvement** if it fails to improve significantly at
   either primary cell, or if it puts a single collision into 10 m, 8 m or 6 m,
   or if it breaches the ceiling. This is a real and reportable outcome and it
   is the one `mu = tau*||dv||` and the direction-conditioned rule both earned.
   It must be written up as such and not softened.
4. **Void** if any per-arm check fails.

## Three readings that constrain the wording, whatever the outcome

These are fixed now because they are the outcomes most likely to tempt a
favourable rewrite later.

- **The degeneracy verdict.** If `always90` is not significantly worse than
  `retune` at **any** scored cell — collisions or ceiling — then the measurement
  does not support a *tuned* blend. It supports abandoning minimum turn, and
  must be reported that way, with `always90`'s own turn cost stated. A tuned `w`
  may only be called tuned if turning further measurably costs something.
- **The mechanism verdict.** If `floor` matches `retune` within noise at every
  cell, then the blend's proportionality to the raw turn carries no information
  and the rule is "turn at least `T`". The simpler rule is then the finding, and
  the write-up says so instead of presenting the blend.
- **Improvement or reconstruction.** Table 2.2 prints **0** for I-3DVO at 4 m
  and 3 m where this box regenerates 11 and 70. If `w*` brings the whole I-3DVO
  column into agreement with the printed table, the honest reading is not only
  "an improvement" — it is that the archived Matlab is again *near* rather than
  identical to what produced the published numbers, which is the same finding as
  D6's buffer constant and M4 / M7. Both framings must be offered, with the
  weight on the reconstruction reading if agreement is exact, because `w = 0.5`
  is what the thesis prints and an unattested `w*` would be a **third**
  undocumented constant on these paths. Any `w* != 0.5` is unattested: no value
  in `main.m`, `initialization_MC.m`, `ode4.m` or Table 2.1 supports it.

## The scope question, decided here rather than after the fact

`_turns_from_bounding_lines_ch2` is **shared** between the twelve-plane search
(the 3DVO baseline) and the optimal-plane search (I-3DVO), so a global change to
Eq (2.32) moves the 3DVO-Dyn column too — even though the thesis lists the
dynamics heuristic as **contribution 3 of I-3DVO**, which the Jenie [27]
baseline does not have. The archived Matlab shares the code; the thesis text
does not share the contribution.

**The claim is scoped to the I-3DVO-Dyn-Own column.** 3DVO-Dyn-Own is run at the
two primary cells and **reported**, so a reader can see what the shared code
path does. If the retune improves 3DVO-Dyn-Own by a comparable margin, that is
reported prominently and it *weakens* the framing — the finding would then be
about the shared turn rule, not about contribution 3.

## What a win would and would not establish

A win establishes that on **this** simulator, **this** population and **this**
vehicle it is better to overturn further than Eq (2.32) does. Specifically:
Chapter 2's Table 2.1 cascade at the D15 saturation of 3 m/s, the `ode4.m` 1e-5
re-plan gate, one intruder, `rpz = 1 m`, `n_mc = 500`.

It would **not** establish:

- **Anything about the flight path.** `i3dvo.dynamics_heuristic` is on the
  47-run bit-exact golden path. Any implementation must take `w` as a parameter
  defaulting to 0.5 and be **bit-identical when unasked**, on the
  `lag_tau` / `plan_margin` precedent. No reproduced table may move unless a
  caller asks.
- **Anything on the `aas/` path.** `tau` is per-vehicle and AAS measured the
  vertical axis as the sloppy one (+0.555 m in 5 s), the opposite sign from
  Chapter 2's. A Chapter 2 constant must not leak there.
- **Anything about settling time.** `DIRECTION.md` closed the direction-
  conditioned rule: the settling table carries no information turn magnitude
  does not. If this claim wins, it wins as a **geometric** result —
  `T_SETTLE_HEURISTIC.md` §4's kill reading fired in Eq (2.32)'s favour, so
  `eps` is an achieved-miss margin, and the retune buys more of it. The write-up
  may not reintroduce the dynamics justification as support.

And it costs minimum turn, which is the objective of the parent method and of
contribution 1. **That cost is part of the result, not a caveat appended to it.**

## Bounds fixed in advance

- `n_mc = 500` per cell is already called small in `CLAUDE.md` for rates in the
  low percent. A 0-versus-2 difference is not a result; the primary cells are
  primary because 11 and 70 are large enough to move.
- The tuning run costs roughly 6 x 4 x 500 encounters and the scoring run
  4 x 6 x 500 plus two 3DVO cells; `DIRECTION.md`'s 3 x 3 x 500 took 1011 s, so
  budget on the order of an hour and a half in total on this box.
- Every number produced under this criterion is a **measurement on this
  machine**, dated, and is quoted as such — never blurred with the thesis's own
  printed numbers.
