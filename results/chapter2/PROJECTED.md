# Dynamics-aware overturn by forward projection

**Status: measured, not scored.** `n = 200` per arm per cell, this box,
2026-08-05, seed 20260727. No criterion preceded the harness, so this is
evidence that the method is worth pre-registering, not evidence that it works.
See `## Limits`.

`sim/experiment_projected.py` · `projected_n200.json` · `settling_table.json`

---

## The problem

Eq (2.32) sets the commanded turn as a fixed blend,

    turn' = (|turn| + pi/2) / 2

Section 2.2 justifies this as absorbing the ownship's transient — but the
ownship's response appears nowhere in it. It is a constant, applied identically
at `d_sens = 10 m`, where the vehicle has four seconds to settle, and at `3 m`,
where it has under one.

## The method

The cone constrains the velocity the ownship *achieves*. It commands `v_cmd`
and arrives some time later. So evaluate the cone at the configuration the
encounter will be in by then:

    turn <- what the law commands now
    loop:
        t_s <- t_settle(turn, phi)                  # precomputed table
        if t_s >= t_cpa:  return pi/2               # decided before you arrive
        advance both aircraft by t_s on their current courses
        turn <- max(turn, what the cone demands at that configuration)
        until turn stops growing

Advancing shrinks `d_oi`, which widens `alpha_vo = arctan(r_vo/d_vo)`, so the
re-solve returns a larger turn **directly**. There is no scan over candidate
angles: the only loop is the fixed point between the turn and its own settling
time, and it is monotone by construction.

Three properties:

- **Converges in a median of 1 iteration**, capped at 4. Cost is ~2x Eq (2.32).
- **`phi` is untouched.** The safe plane is whatever contribution 1 chose, so
  this changes the turn magnitude and nothing else.
- **Saturation is the honest failure signal.** When `t_settle >= t_cpa` no
  commandable turn is flown in time; the method returns `pi/2` and records it.

### The precomputed table

`t_settle(turn, phi)` is an 18 x 13 grid over turn magnitude (5-90 deg) and
plane angle (-90 to +90 deg), measured once from the Table 2.1 cascade at the
D15 saturation of 3 m/s, `v0 = [1,0,0]` m/s. Settling is time-to-within-0.1 m/s
*and never leaving again*; no cell is censored inside the 10 s horizon. It is
`ANISOTROPY.md`'s measurement, unchanged, and it is measured, never fitted.

The law rotates `v_own` about `plane_normal(phi) = [0, -sin phi, cos phi]`,
which carries `[1,0,0]` to `[cos t, sin t cos phi, sin t sin phi]` — so the
table's clock angle *is* `phi`, and no calibration connects the two.

## The result

Paired; every arm flies the identical population. Collisions — median commanded
turn, degrees.

| `d_sens` | Eq (2.32) | **projection** | `always90` | `w = 0.75` |
|---|---|---|---|---|
| **10 m** | 0/200 — 60.45 | **0/200 — 60.45** | 0/200 — 90.00 | 0/200 — 75.23 |
| **6 m** | 0/200 — 64.09 | **0/200 — 65.91** | 0/200 — 90.00 | 0/200 — 77.05 |
| **4 m** | 1/200 — 69.96 | **0/200 — 90.00** | 0/200 — 90.00 | 0/200 — 79.98 |
| **3 m** | 27/200 — 75.00 | **0/200 — 90.00** | 0/200 — 90.00 | 2/200 — 82.50 |

McNemar exact, one-sided, against Eq (2.32) at 3 m: **27 encounters saved, 0
lost, `p = 7.5e-9`.**

**Baseline check.** The Eq (2.32) arm gives 13.5 % at 3 m against
`results/table_2_2.json`'s 70/500 = 14.0 %, and 1/200 against 11/500 at 4 m. The
harness is flying Chapter 2's law.

### What the numbers say

**The method matches the safest blind rule at materially less turn.**
`always90` also collides 0/200 everywhere; the projection does it at **29.6 deg
less turn at 10 m** and 24.1 less at 6 m. Against the tuned blind rule
`w = 0.75`, it is equal or better on collisions (0 against 2 at 3 m) at
**14.8 deg less turn at 10 m**.

**At 10 m it adds nothing, and that is the result.** Its median is 60.45 deg —
Eq (2.32)'s own, to two decimals. Four seconds of budget against 1.4 s of
settling correctly demands no overturn.

**At 4 m it resolves per encounter, not per cell**: 59.5 % saturated, commanded
turn IQR 16.8 deg. At 3 m, 91.5 % saturated.

So minimum turn — the objective the parent method [27] and contribution 1 both
exist to serve — is preserved wherever the dynamics do not threaten it. A tuned
constant cannot do that: it spends the same turn everywhere.

## Limits

- **Not scored.** No criterion existed before the harness, and the method's form
  was corrected twice against this population (`HISTORICAL_TRIALS.md` §5). A
  pre-registration and a scoring run on a disjoint seed are required before any
  claim. `SPIKE_LOG.md` item **0---**.
- **`n = 200`.** `CLAUDE.md` calls 500 small for rates in the low percent. The
  1-vs-0 at 4 m is nothing; only 27-vs-0 at 3 m is large.
- **It supplements Eq (2.32); it does not replace it.** The floor at the law's
  own turn is load-bearing — removed, the method collides 3/8/9/11. So `eps`
  still does the achieved-miss work and the projection adds the dynamics on top.
- **`d_sens = 8 m` and `2 m` are not run.** 2 m is outside the table's validity:
  204/500 gain firings (`SPEED_GAIN.md`) put the encounter off the fixed-speed
  response the table was measured from.
- **Chapter 2 only.** `t_settle` is per-vehicle; AAS measured the *vertical*
  axis as the sloppy one (+0.555 m in 5 s), the opposite sign from this table.
  `i3dvo.dynamics_heuristic` is on the 47-run bit-exact golden path, so any
  shipped form takes a parameter defaulting to the unmodified law.

## To score it

The discriminating comparison is **against `always90`, on turn at equal
collisions** — not against Eq (2.32), which every arm beats at 3 m. A rule whose
claim is "same safety, less turn" cannot be scored on collisions alone.
Tune on seed 20260805, score on 20260727, `n = 500`, full column, with
`always90` and `w = 0.75` as mandatory controls.
