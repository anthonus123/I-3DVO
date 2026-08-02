# Contribution 2 does not fire where the thesis's short-sensing result is made

Measured 2026-08-01 on this machine (Python 3.10.12, numpy 2.2.6), 500
encounters per cell, seed 20260727 — the same seeds `results/table_2_2.json`
was generated under, so these are the *same encounters*, cell by cell.

    python3 -m sim.experiment_speed_gain          # ~5 min, writes speed_gain.json

## Headline

**Eq (2.30)'s speed increase never fires at `d_sens ≥ 3` m in the I-3DVO
column — 0 of 2000 runs — and the two cells that carry the thesis's
short-sensing claim (`d_sens = 4` m and `3` m, where Table 2.2 reports 0
collisions against the baseline's 250 and 343) are inside that range.** The
gain fires only at `d_sens = 2` m, in 204 of 500 runs, and that is the one
I-3DVO cell that does not reproduce here at all (500/500 collisions measured
against 9 printed; shown unreachable in `README.md`).

So in this reproduction, the thesis's headline short-sensing improvement is
carried by contributions 1 and 3 — the optimal plane and the dynamics heuristic
— and **not** by contribution 2. That is a statement about where the credit
lies, not a claim that Eq (2.30) is wrong: it is a correct and necessary
fallback that this encounter population almost never reaches.

## Why: the gain is not a function of sensing distance

`discriminant(m, px, py, s) = s²(m² + 1) − (m·px − py)²`, so `k` grows exactly
while

    |v_own|  <  the distance from the origin of velocity space to the bounding line

and that distance is set by the intruder's velocity and by the cone's
half-angle. `d_sens` enters **only** through `α_vo = arcsin(rpz / d_oi)` — a
ratio — and it competes against the speed ratio `|v_int| / |v_own|`. The two
trade off directly:

| `rpz/d_oi` | `α_vo` | smallest `|v_int|/|v_own|` that fires the gain |
|---|---|---|
| 0.10 | 5.7° | 5.0 |
| 0.20 | 11.5° | 3.3 |
| 0.25 | 14.5° | 2.8 |
| 0.30 | 17.5° | 2.4 |
| 0.40 | 23.6° | 1.9 |
| 0.50 | 30.0° | 1.5 |
| 0.60 | 36.9° | 1.2 |
| 0.65 | 40.5° | 1.1 |
| 0.70 | 44.4° | 0.9 |

(head-on, elevation −3°, buffer rate `w = 1`; the Chapter 2 law agrees with the
flight law to ≤ 0.25 in every row, and `w = 2` shifts the whole column down by
about 0.4 — both are in `speed_gain.json`.)

Read the table the other way: **at equal speeds the gain cannot fire until
`rpz/d_oi ≳ 0.65`**, i.e. until the intruder is closer than about 1.5 `rpz`.
With Chapter 3's `rpz = 1` m that is 1.5 m, well inside the protected zone's
own scale.

## What that predicts for Table 2.2, and what was measured

Section 2.4's encounters fix the speed ratio: the intruder must cross from
`x_i ∈ [10,13], y_i, z_i ∈ [−8,8]` to the origin in the same 10 s the ownship
takes, so `|v_int| ∈ [1.00, 1.73]` m/s against an ownship at 1 m/s. **The
population tops out at 1.73**, so the table above says the gain should be
essentially unreachable until `rpz/d_oi ≈ 0.45`, i.e. `d_oi ≈ 2.2` m.

Measured, at the first engagement of every encounter — which for the two
dynamic columns is also the *only* engagement, because the 1e-5 re-plan gate
never re-opens inside the 15 s run:

| `d_sens` | ellipse | hyperbola | `k>1`, optimal plane | `k>1`, twelve planes | boundary ratio |
|---|---|---|---|---|---|
| 10 | 473 | 27 | **0** | 0 | 3.3 |
| 8 | 442 | 58 | **0** | 0 | 3.1 |
| 6 | 412 | 88 | **0** | 0 | 2.7 |
| 4 | 306 | 194 | **0** | 0 | 2.1 |
| 3 | 150 | 350 | **0** | 17 | 1.7 |
| 2 | 0 | 500 | **204** | 96 | 1.2 |

The `k>1` columns reproduce `results/table_2_2.json`'s `gain_runs` field
**exactly** — 17, 204 and 96 — for **the two dynamic columns only**, which is a
check on the method rather than a coincidence: a straight-line propagation to
first engagement recovers a dynamic run's entire gain history, because a dynamic
run commands exactly one escape velocity. The kinematic column re-plans every
step and is *not* comparable this way; the full simulation records 20 and 387
against the 0 and 204 here.

Two further things in that table:

- **The conic distribution is the real short-sensing effect.** Hyperbolic
  sections go from 5 % of encounters at 10 m to 100 % at 2 m. The short-sensing
  contribution that *is* doing work across Table 2.2 is the hyperbolic branch
  (§2.4.1), not the speed increase inside it.
- **Contribution 1 suppresses the conditions for contribution 2.** At
  `d_sens = 3` m the twelve-plane baseline needs the gain 17 times and I-3DVO's
  optimal plane needs it **zero** times — `k` can only grow on a non-elliptical
  section, and the optimal plane is chosen to cut the most nearly circular one
  available. At 2 m the relation inverts (204 against 96) because *every* plane
  is hyperbolic there and the two searches then pick different bounding lines;
  that inversion is measured, not explained.

## Consequences for flying it

`aas/predict.py` was written to answer the staging question offline, and it
reproduces both flights of 2026-08-01 — right branch, turn within 2°, flown
miss within 0.5 m, when staged to the bearing each run recorded
(`tests/test_speed_gain.py` pins this).

Its answer: **at Chapter 3's parameters — `rpz = 1` m, both aircraft at
2 m/s — no sensing distance fires the gain**, which is the same statement as
the table above. Firing it in SITL therefore requires leaving those parameters,
and the cheapest departure that stays inside everything else the fixture needs
is

| | value | why |
|---|---|---|
| ownship cruise | **1.0 m/s** | halves the speed ratio without touching the intruder |
| intruder speed | **2.0 m/s** | unchanged from the flown fixture |
| `rpz` | **3.0 m** | `rpz/d_sens = 0.3`, where ratio 2.0 clears the boundary |
| `d_sens` | **10 m** | unchanged |
| vertical split | **0.8 m** | inside the ~0.35–1.0 m band PX4 can hold |

predicted: hyperbola, **`k = 2`**, turn 61°, counterfactual 0.80 m against
`rpz = 3` m, flown miss **5.04 m**, 3.37 s from detection to closest approach
(against a PX4 velocity step that settles in ~1 s, measured off the `baseline`
run's own CSV).

**What makes that worth flying is the margin, not the point estimate.** V2, U3,
U4 and U5 all clear, but they do not clear equally: the counterfactual is the
one predicted quantity with a *known* bias, since PX4's ~1 m altitude-hold error
is not modelled and the two flown runs came in at 0.774 m and 0.401 m against a
commanded 0.5 m split. U5 (`flown − unavoided ≥ 1.0`) is predicted at 4.24 m and
V2 (`unavoided < rpz`) at 0.80 against 3.0, so ±0.3 m of that bias changes
neither. The flown miss itself carried ±0.5 m against the two runs. A staging
whose margins were thinner than those numbers would not be worth a run.

**It is not a reproduction of anything in the thesis, and the departure is the
point:** the thesis's own Chapter 3 geometry cannot reach its own contribution
2, and neither can 16 of the 18 cells of its Chapter 2 table.

One more thing the predictor turned up, which the repo's own staging notes get
wrong outside the flown regime: **the "0–8° hyperbola / ≥11° ellipse" rule is
specific to `α_vo ≈ 5.7°`** (`rpz = 1` m at 10 m). At `rpz = 3` m the cone is
17.5° wide and a 22.4° approach bearing still cuts a hyperbola. The bearing
that selects the branch scales with the cone, not with degrees.
