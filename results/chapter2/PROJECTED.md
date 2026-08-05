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

Paired; every arm flies the identical population. `always90` commands `pi/2`
unconditionally and is the control: it is what the projection *becomes* when it
saturates, so it bounds both the safety and the turn cost from above.

| `d_sens` | Eq (2.32) | **projection** | `always90` |
|---|---|---|---|
| **10 m** | 0/200 | **0/200** | 0/200 |
| **6 m** | 0/200 | **0/200** | 0/200 |
| **4 m** | 1/200 | **0/200** | 0/200 |
| **3 m** | 27/200 | **0/200** | 0/200 |
| **3 m, `n = 500`** | **70/500** | **0/500** | 0/500 |

**Baseline check.** The Eq (2.32) arm returns **exactly 70/500** at 3 m — the
regenerated `results/table_2_2.json` value — and 1/200 against 11/500 at 4 m.
The harness is flying Chapter 2's law.

The zeros have margin. Survivor minimum separation at 3 m, `n = 500`, against
`rpz = 1 m`: Eq (2.32) p1 = 1.021 m with **50 runs inside 1.1 m**; the
projection p1 = 1.175 m with **0**.

### The commanded turn, which is where the method differs

A median and IQR are the wrong summary here — the distribution piles up at the
`pi/2` boundary, and an IQR of zero says only that the middle half sits on it.
The saturated fraction and the tail:

| `d_sens` | at exactly 90 deg | the rest: min / median / max |
|---|---|---|
| **10 m** | **0 %** | 45.3 / **60.5** / 78.2 deg |
| **4 m** | 59.5 % | 66.9 / 72.8 / 88.1 deg |
| **3 m** | 91.5 % | 74.8 / 77.2 / 86.0 deg |

**At 10 m the method adds nothing, and that is the whole result.** It never
saturates, and its median of 60.5 deg is Eq (2.32)'s own to two decimals: four
seconds of budget against 1.4 s of settling correctly demands no overturn. That
is **29.6 deg less turn than `always90`** at identical collisions.

**At 4 m it resolves per encounter**, 59.5 % saturated with the remainder spread
over 67–88 deg.

**At 3 m it is `always90` in 91.5 % of runs, and the 3 m row is not evidence for
the method.** Turning maximally resolves that cell on its own; the projection
merely agrees. The mechanism is that at 3 m there is ~0.9 s to closest approach
and the turn never completes, so what matters is lateral displacement during the
transient. `ANISOTROPY.md` measured that the velocity loop's output *is* the
roll setpoint in radians and pegs at the ±3 m/s clamp for a **0.5 deg** turn, so
every command saturates the inner loop and only the *duration* of saturation
differs — which scales with commanded magnitude. Hence bigger is better, without
any dynamics reasoning.

So the claim is narrow and it is about turn economy: **minimum turn — the
objective the parent method [27] and contribution 1 both exist to serve — is
preserved wherever the dynamics do not threaten it**, and no constant can do
that, because a constant spends the same turn everywhere.

### One hypothesis this closes

`always90` gives 0/500 at both 4 m and 3 m, where the thesis *prints* 0 and this
box regenerates 11 and 70 — which made "the thesis effectively commanded much
harder turns" a live reconstruction hypothesis. **It is false.** At `d_sens =
2 m` the thesis prints 9/500; measured here, Eq (2.32) gives 500/500 (matching
the regenerated table) and `always90` gives **374/500**. Turning maximally does
not reach the printed column.

## Limits

- **Not scored.** No criterion existed before the harness, and the method's form
  was corrected twice against this population (`HISTORICAL_TRIALS.md` §5). A
  pre-registration and a scoring run on a disjoint seed are required before any
  claim. `SPIKE_LOG.md` item **0---**.
- **`n = 200`** except at 3 m, which was re-run at 500. `CLAUDE.md` calls 500
  small for rates in the low percent. The 1-vs-0 at 4 m is nothing.
- **The 3 m cell does not discriminate.** The method is `always90` there in
  91.5 % of runs, so its zero is `always90`'s. Only 10 m and 6 m, where it never
  saturates, and 4 m, where it is mixed, say anything about the method itself.
- **It supplements Eq (2.32); it does not replace it.** The floor at the law's
  own turn is load-bearing — removed, the method collides 3/8/9/11. So `eps`
  still does the achieved-miss work and the projection adds the dynamics on top.
- **`d_sens = 8 m` is not run, and the projection is not run at 2 m** — 2 m is
  outside the settling table's validity, since 204/500 gain firings
  (`SPEED_GAIN.md`) take the encounter off the fixed-speed response it was
  measured from. The 2 m figures quoted above are `eq232` and `always90`, which
  read no table.
- **Chapter 2 only.** `t_settle` is per-vehicle; AAS measured the *vertical*
  axis as the sloppy one (+0.555 m in 5 s), the opposite sign from this table.
  `i3dvo.dynamics_heuristic` is on the 47-run bit-exact golden path, so any
  shipped form takes a parameter defaulting to the unmodified law.

## To score it

The discriminating comparison is **against `always90`, on turn at equal
collisions** — not against Eq (2.32), which every arm beats at 3 m. A rule whose
claim is "same safety, less turn" cannot be scored on collisions alone, and the
primary cells must be **10 m and 6 m**, where the method does not saturate.
Tune on seed 20260805, score on 20260727, `n = 500`, full column, `always90` the
mandatory control. Report the saturated fraction and the unsaturated tail, never
a median and IQR — the distribution piles up at `pi/2` and those two statistics
hide it.
