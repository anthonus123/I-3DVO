# Is the quadrotor's escape response direction-dependent?

**Yes, by 6.2x — but only below Eq (2.32)'s own 45 deg floor, which is to say
only where the heuristic forbids the law to go.** Measured 2026-08-02 on
this box, `sim/experiment_anisotropy.py`, Chapter 2's Table 2.1 cascade at
velocity saturation 3 m/s (D15), speed-preserving turns from `[1,0,0]` m/s.

This is exploratory: a measurement of the vehicle model, not a scored
experiment against a criterion. Nothing in the law changed and no reproduced
table can move.

## Why this is not direction B again

`results/chapter2/LAG_MARGIN.md` killed the manoeuvre-scaled margin
`mu = tau*||dv||`. Its measured kill mechanism was specific: a margin inflates
`rpz`, which widens `alpha_vo`, pushes the conic hyperbolic and hands the
encounter to Eq (2.30) — 0 gain firings at 3 m in the baseline against 113 at
`tau = 0.50`. A **direction cost never touches `rpz`**; it reorders candidates
*within* the feasible set the cone already defines. It cannot fire that
mechanism. The two directions share a motivation and share no mechanism.

## The measurement

Escapes are parameterised as the law commands them: a turn angle from straight
ahead, and a clock angle about the `x` axis — which is the safe plane `phi`.
Clock 0 is a horizontal turn, +90 straight up, -90 straight down.

Chapter 2's Spiri is 1 kg carrying `diag(2, 2, 4)` kg-m^2, and `vx` and `vy` are
the *same* PID `(7, 0, 2)` with `Ixx == Iyy`. So the horizontal plane is
isotropic **by construction**, and the *axes* the model can distinguish are only
horizontal against vertical and up against down. That does **not** make the cost
a two-number property — see finding 2 below, where the diagonals turn out to be
the worst cells in the table. A table indexed on a horizontal/vertical pair
would mispredict most real escapes.

### Time to settle within 0.1 m/s of the commanded velocity, seconds

This is the statistic the cone needs — a velocity obstacle constrains the
velocity *vector*, not a ratio to its own initial error. All nine clock rows,
unaveraged, because the surface is not monotone in clock:

| clock | 15 deg | 30 deg | 45 deg | 60 deg | 90 deg |
|---|---|---|---|---|---|
| 0 (horizontal) | 1.310 | 1.635 | 1.460 | 1.690 | 2.360 |
| +30 | 1.160 | 1.845 | 1.615 | 1.575 | 1.850 |
| +45 | 0.950 | 1.690 | 1.850 | 1.725 | 1.500 |
| +60 | 0.585 | 1.395 | 1.885 | **2.055** | 1.965 |
| **+90 (straight up)** | **0.210** | **0.620** | 1.430 | 1.595 | 0.595 |
| −30 | 1.160 | 1.850 | 1.580 | 1.585 | 2.275 |
| −45 | 0.950 | 1.690 | 1.855 | 1.675 | 2.110 |
| −60 | 0.585 | 1.395 | 1.885 | **2.035** | 2.300 |
| **−90 (straight down)** | **0.210** | **0.620** | 1.430 | 1.565 | 2.120 |

Three things to read off it, and only the first was expected:

1. **Vertical is dramatically cheaper at small turns.** 15 deg: 0.210 s straight
   up or down against 1.310 s horizontal — **6.2x**. At 30 deg it is 2.6x. By
   45 deg the two are within 2 % and the advantage is gone.
2. **Mid-size turns are uniformly expensive, and the diagonals are the worst
   cells in the table.** At 60 deg, clock ±60 costs 2.055 / 2.035 s — slower
   than horizontal (1.690) *and* vertical (1.595). So the cost surface is
   non-monotone in clock, and the law's escapes sit at whatever `phi` the safe
   plane hands them, not at 0 or 90.
3. **Up/down symmetry holds at small turns and breaks at 90 deg.** ±90 agree to
   the timestep at 15, 30 and 45 deg; at 90 deg they are 0.595 against 2.120.
   Reversing 1 m/s of forward flight while also climbing needs a pitch-up that
   tilts the thrust vector, and the coupling differs in sign between the two.
   The D2 finding below rests on the *pure-axis-from-hover* test, which is
   clean, and not on this row.

**Settling time, not first crossing.** Four cells — every one of them a 90 deg
turn — dip inside 0.1 m/s and come back out, the worst by 0.15 m/s for 1.8 s.
Scored on first crossing, horizontal 90 deg reads **0.535 s** instead of 2.360,
and would look like one of the fastest cells in the table when it is the
slowest. Same class of artifact as the 1/e statistic, caught the same way.

### Time to 1/e of the initial error — and why it misleads here

| clock | 15 deg | 30 deg | 45 deg | 60 deg | 90 deg |
|---|---|---|---|---|---|
| 0 (horizontal) | 1.355 | 1.000 | 0.590 | 0.490 | 0.385 |
| +90 (up) | 0.225 | 0.270 | 0.380 | 0.405 | 0.340 |
| −90 (down) | 0.225 | 0.270 | 0.380 | 0.405 | 0.365 |

Read alone this says horizontal turns get *faster* as they get bigger, which is
an artifact: 1/e of a larger initial error is a larger absolute error, reached
sooner while the vehicle slews at a fixed rate. Quote the settling table.

`sim/experiment_lag_margin.velocity_time_constant` reports **0.43 s** for this
cascade. That fit is a single horizontal turn — one cell of this table, not a
vehicle constant. It should be described as such wherever it is quoted.

## Two findings that stand on their own

### 1. D2's stated justification does not hold at Chapter 2's speeds

The upward-only escape restriction is justified as "quadrotors can't thrust down
near hover" (§2.2, contribution 3). Measured from hover, 1 m/s commanded:

|  | 1/e | settle within 0.1 m/s |
|---|---|---|
| straight up | 0.245 s | 0.520 s |
| straight down | 0.245 s | 0.520 s |

**Identical to the timestep.** The vertical loop's authority is bounded by the
±3 m/s velocity-loop clamp long before thrust reaches either the 0 N floor or
the 30 N ceiling — the collective sits at 9.81 ± 3 N throughout. So at these
speeds the asymmetry the restriction is premised on **is not present in the
model**, and up/down is a free choice on response-time grounds.

This does not by itself say D2 should be lifted — §3.3.4 blames upward-only for
failure 16a and possibly 23c, which is a separate argument in its favour being
wrong. It says the *physical* justification given for it is not operative here.

### 2. The horizontal axis is rate-limited, not first-order

The velocity loop's output **is** the roll setpoint, in radians, clamped at the
saturation value. Peak roll setpoint commanded, horizontal turns:

| turn | 0.5 deg | 5 deg | 15 deg | 30 deg | 45 deg | 90 deg |
|---|---|---|---|---|---|---|
| peak roll setpoint (rad) | 3.000 | 3.000 | 3.000 | 3.000 | 3.000 | 3.000 |

It is **pegged at the clamp for a 0.5 degree turn**. `k_p = 7` on a 0.009 m/s
error already commands 172 deg of roll. The horizontal response is therefore in
slew-rate limit from the first step in every case the law can produce, which is
why time-to-1/e is flat at 1.355 s for every turn from 0.5 deg to 15 deg — the
signature of a rate limit, not of a time constant.

Consequence for "compute the response time directly instead of characterising
it": **available, but not as a first-order `tau`.** There is no linear regime to
linearise about on the horizontal axis at this vehicle's gains. The right closed
form is a slew-rate/inertia argument (`Ixx = 2` kg-m^2 on a 1 kg body, torque
±30), and the first-order form that `sim/lag_margin.py` derives is a description
of the *vertical* axis only.

This also gives D15 a mechanism. CLAUDE.md records that ±3 m/s saturation is
*better* than ±10 (11/500 against 140/500 at `d_sens = 4` m) and attributes it
to clamping the outer loop damping the attitude command. At ±10 the same 0.5 deg
turn commands 573 deg of roll setpoint. Both are absurd; ±3 is less absurd.

## Why it matters: the settling time is the same size as the time available

Section 2.4's population makes the deadline exact. Both vehicles reach the
origin at `t = 10 s`, so separation shrinks linearly and the time from detection
until the separation reaches `rpz` is

    t_budget = (d_sens - rpz) / |v_rel|,    |v_rel| = |x_int - x_own_0| / 10.

Flying the escape the law actually commands, as a real step response from
`[1,0,0]` m/s, against that budget (120 encounters per cell, seed 20260727,
`scratchpad/budget.py` — **not committed**, see the caveat below):

| `d_sens` | commanded turn, median | `t_settle` median | `t_budget` median | too slow, I-3DVO | too slow, 3DVO |
|---|---|---|---|---|---|
| 10 m | 60.5° | 1.72 s | 4.05 s | 0 % | 0 % |
| 6 m | 64.1° | 1.50 s | 2.25 s | 0 % | 0 % |
| 4 m | 69.8° | 1.34 s | 1.35 s | 50 % | 68 % |
| 3 m | 74.4° | 1.42 s | 0.90 s | 74 % | 92 % |
| 2 m | 75.0° | 1.70 s | 0.45 s | 100 % | 100 % |

**The two curves cross at `d_sens = 4` m** — exactly where Table 2.2's dynamic
column starts to collapse. The onset, the ordering and the saturation all
reproduce, and the baseline column's magnitudes land close to the printed ones
(68 % against 250/500 = 50 % at 4 m, 92 % against 343/500 = 69 % at 3 m, 100 %
against 500/500 at 2 m).

**It over-predicts I-3DVO by 3–5x** (50 % / 74 % against a regenerated 11/500
and 70/500), and the reason is the honest limit of the whole measurement: this
is a **velocity-domain proxy for a position-domain failure**. Arriving late at
the commanded velocity is not the same as colliding — a partial turn already
displaces the vehicle, and an escape that leaves the collision plane may clear
`rpz` on a fraction of its commanded `Δv`. Read this as a diagnostic that tracks
the collapse, not as a predictor of it. The position-domain form of the same
intuition is `mu = tau*||dv||`, and that is already a measured negative
(`LAG_MARGIN.md`) — which is a reason to be careful here, not to be encouraged.

Note also that the commanded turn never falls below ~44°: that is Eq (2.32)'s
floor, and the settling table says 44° is already past the point where the
direction advantage has vanished.

Two defects were found and fixed in this measurement before the numbers above
were taken, both of which had made an earlier run look better than it was: the
budget was computed to separation zero rather than to `rpz`, and the detection
state sat exactly on the `d_oi < d_sens` boundary, so engagement was decided by
floating-point rounding and each row was scored over a different 27–59 of 120
encounters.

## What this does and does not license

**Does:** the anisotropy is large enough to be worth exploiting, and it is
concentrated below 45 deg. That is an argument *for* the direction, because the
thing standing in its way — Eq (2.32)'s floor — is the same thing §4.3.2 already
calls over-conservative, and the RL agent resolved the same conflict class with
23 deg. A direction-aware rule would let a small vertical escape be taken at its
true cost instead of being rounded up to 45 deg.

**Does not:** none of this shows a direction-aware rule collides less. Under the
`ode4.m` 1e-5 re-plan gate each dynamic run commands exactly **one** escape
velocity, so Eq (2.32)'s overturn is the only margin that run ever receives.
Cutting the turn where the response is fast may simply remove that margin. The
honest reading if it collapses is fixed here in advance: **`eps` is an
achieved-miss margin that has been misattributed to dynamics.**

**Does not transfer to the AAS path.** `tau(direction)` is a per-vehicle
property and the two vehicles here plausibly order oppositely — AAS measured the
*vertical* axis as the sloppy one (+0.555 m of drift in 5 s, ~0.09 m/s bias,
`results/aas/sitl/README.md`). A Chapter 2 table must not leak into `aas/`.

## If this is taken further, the cell is 3 m

From the tables already run: 10 m and 6 m are flat at zero in every arm ever
measured, and 2 m is saturated. `d_sens = 4` m has a baseline of 1/200 and no
headroom. **`d_sens = 3` m is the only discriminating cell**; 4 m and 10 m are
must-not-regress. The baseline must be regenerated inside whatever harness
scores it — `table_2_2.json`'s 11/500 and `LAG_MARGIN.md`'s 1/200 at 4 m are not
directly comparable to each other, so neither is a scoring reference.
