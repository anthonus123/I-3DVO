# Can `t_settle` be derived instead of tabulated?

**Yes, two ways, and they answer different questions. The closed-form poles are
exact and cost nothing, but their regime excludes >90 % of the law's own
escapes. A five-state reduced model is table-free, covers everything, and
reproduces the measured grid to RMS 0.020 s.** Measured 2026-08-05 on this box.
Exploratory: nothing in the law changed, no reproduced table moved, and no arm
here is scored against a criterion fixed in advance.

`sim/settling_model.py` · `tests/test_settling_model.py` · `seam_settling.py`

The reference throughout is `results/chapter2/settling_table.json` — 18 turns ×
13 clocks, measured once from the full 21-state model at `v0 = [1,0,0]` m/s,
velocity saturation 3 m/s (D15), tolerance 0.1 m/s, horizon 10 s. **Nothing
below is fitted to it**; it is the held-out reference.

---

## Why bother — the table's cost is not the problem

A bilinear lookup is **23.8 µs**. Nothing is bought by making it faster. What
the table cannot do is answer outside where it was measured:

- It is taken at `v0 = [1,0,0]` m/s, so it is **invalid whenever Eq (2.30) has
  raised `|v_own|`** — `k > 1`, which fires 204/500 at `d_sens = 2 m`
  (`SPEED_GAIN.md`). `T_SETTLE_HEURISTIC.md` already records this caveat.
- It is invalid at any other cruise speed, and D6 establishes the law is not
  scale-free, so the caveat is not academic.
- It is tied to one airframe and one gain set. Re-tabulating for the AAS
  vehicle means re-flying 234 cells.

A derivation is parameterized by `(v0, v_cmd, m, J, g, the six gains, sat)` and
has none of those holes. That is the payoff — not speed.

---

## 1. The closed-loop poles are available in closed form, and they are exact

The cascade linearises about hover by hand. For one horizontal axis, writing `e`
for the velocity error and eliminating tilt through `e' = -g φ`:

    e''' + (kda·kdv·g + kda)/J · e''
         + (kpa·kdv·g + kpa + kda·kpv·g)/J · e'
         + (kpa·kpv·g)/J · e = 0

The vertical loop's output is a **force in newtons** added to the collective
(`dynamics.thrust`), not an attitude setpoint, so that axis is first order at
`-kpz/(m + kdz)`. Yaw is a plain second-order loop on `Izz`.

Against a numerical linearisation of the *discrete* 21-state closed loop —
differencing the real step map, so the one-step cascade lag and the raw-
difference D-terms are all included:

| mode | derived | numerical |
|---|---|---|
| horizontal, dominant | **−0.9959** | −0.9935 (×2, one per axis) |
| horizontal, second | −3.4963 | −3.4618 (×2) |
| horizontal, fast | −98.608 | (in the fast cluster) |
| vertical | −4.6667 | −4.6831 |
| vertical, integral (`ki = 0.01`) | −0.00143 | −0.0014 |
| yaw | −0.375 ± 1.536j | −0.3733 ± 1.5395j |

**Every pole in the closed loop's spectrum is accounted for.** Two consequences
worth not re-deriving:

- **`sim/experiment_lag_margin.velocity_time_constant`'s 0.43 s is not any of
  these.** `ANISOTROPY.md` already says it is a single-cell fit; it is now
  visible that the horizontal channel's actual dominant time constant is
  **1.004 s** and the vertical's is **0.214 s**.
- **The slowest mode in the whole closed loop is yaw** (τ = 2.67 s, ζ = 0.24),
  and it never enters the velocity error at hover. Any future attempt to read a
  "vehicle time constant" off a step response must exclude it deliberately.

### The small-signal settling time, derived

A step from steady flight starts at `(e, e', e'') = (|Δv|, 0, 0)`. The
Vandermonde solve gives the dominant mode's share directly:

    C = λ₂λ₃ / ((λ₁−λ₂)(λ₁−λ₃)) = 1.4126

    t_settle = ln(C·|Δv| / tol) / |λ₁|

`C` is *derived*, not regressed. **This is a single-axis horizontal formula**:
it models the cubic and nothing else, so it applies to the grid's horizontal
escapes only. On every one of them that is also unsaturated — all 11, not a
selection — the errors run **−0.031 to +0.026 s, median 0.000**:

| turn | clock | \|Δv_h\| | formula | measured | error |
|---|---|---|---|---|---|
| 10 | 0 | 0.174 | 0.866 | 0.880 | −0.014 |
| 15 | 0 | 0.261 | 1.294 | 1.310 | −0.016 |
| 20 | 0 | 0.347 | 1.587 | 1.605 | −0.018 |
| 25 | 0 | 0.433 | 1.809 | 1.825 | −0.016 |
| 25 | ±15 | 0.419 | 1.774 | 1.795 | −0.021 |

The residual is the discretisation of the measured statistic (settling is
recorded on the 0.005 s step grid). **Cost: 44 µs.**

**Applied outside that — to an escape that also climbs — it errs short**, which
is the unsafe direction: `25°/±90` reads 0.000 s against a measured 0.415 s,
because the vertical channel carrying 0.42 m/s of the change is not in the
formula at all. `tests/test_settling_model.py` pins this as a limitation rather
than leaving it to be rediscovered. Combining the two axes needs a scalar root
find on a sum of exponentials; the reduced model below does the same job
without the surface area, so the closed form is left single-axis deliberately.

### And its regime excludes the region the law operates in

The velocity loops clamp **their own outputs**, so saturation begins *per axis*
at `sat/kpv = 0.4286` m/s. Since `Δv_x = cos(turn) − 1`, the x axis alone
saturates for any turn beyond **55.1°**. `T_SETTLE_HEURISTIC.md` §2 records the
law's commanded turns with a p10 of **56.5–63.3°** at every sensing range.

**So more than 90 % of the law's own escapes are saturated, and the closed form
does not cover them.** Past that point a hand-spliced saturated phase
(constant-setpoint tilt, then hand back to the linear modes) drifts by **+1.0 to
+1.5 s** on the large-turn cells. `small_signal_settle` therefore returns `None`
once clamped rather than returning the splice — see "erring long" below for why
that matters more than it looks.

The per-axis structure is what makes the region legible, and it explains a cell
that looks impossible otherwise: `65°/+90` and `55°/+60` carry near-identical
horizontal error (0.577 vs 0.591 m/s) and settle in **1.255 s vs 2.140 s**.
`65/+90` puts all of it on one axis, which clamps; `55/+60` splits it as
0.426/0.410, and *neither* axis clamps. A model on the error norm cannot see
this.

---

## 2. The reduced model: table-free and accurate everywhere

Rather than splice the saturated phase analytically, integrate it. The 21-state
rigid body is replaced by the five states the controller actually closes,
keeping every clamp, the one-step cascade lag and the tilt/thrust coupling
exactly as `sim/dynamics.py` has them:

    t_b  = m·g/cos α + u_z                        α = total tilt
    v_z' = u_z·cos α / m
    v_y' = (g/cos α + u_z/m)·sin(roll)
    v_x' = −(g/cos α + u_z/m)·sin(pitch)

with attitude a double integrator on `Ixx = Iyy` driven by the same `sim.pid.PID`
objects. Yaw is dropped as decoupled. **The controller is not re-implemented —
it is imported**, so the gains, clamps, windup and update order cannot drift.

Against all 234 measured cells:

| statistic | value |
|---|---|
| mean error | +0.000 s |
| median error | +0.000 s |
| RMS error | **0.020 s** |
| within 0.05 s | **225 / 234** |
| within 0.10 s | 231 / 234 |
| worst cell | 0.175 s (`75°/−15`) |

Cost **39.8 ms** at a 6 s horizon, 19.7 ms at 3 s, 6.6 ms at 1 s — in Python,
where the step loop is interpreted. That is 1670× the lookup and ~400× the
avoidance law's own 0.1 ms. **It is not free, and that is the real trade.** Two
things take the edge off: the horizon can be passed as `t_cpa`, since the caller
only needs "settles in time or not", and the loop is 1200 iterations of scalar
arithmetic that a compiled implementation would run in tens of microseconds.

### One defect this found, in the model itself

Passing `t_cpa` as the horizon is only safe because of a fix the tests forced.
Several large-turn responses **dip inside the tolerance and come back out**. An
implementation that returns "the last time it was outside" will, when the
horizon truncates such a run mid-dip, report it as having settled *exactly in
time*. `response` therefore returns `None` whenever the error is outside the
tolerance at the final step, and never `t_max`. This is the same silent-non-
event shape as D14 and the four AAS gate findings.

---

## 3. The seam test: does swapping the table change the method?

`settle_seconds` in `sim/experiment_projected.py` is the only place the table is
consulted. Swap that one function for the reduced model, change nothing else,
and re-fly the identical population (`projected_floor`, `n = 200`, seed 20260727
per cell).

**The table arm reproduces `PROJECTED.md` cell for cell** — 0/200 at every cell,
saturated fractions 0.000/0.025/0.595/0.915, and 45.3 / 60.5 / 78.2° at 10 m.
The harness is the published one.

| `d_sens` | arm | collisions | sep p5 | saturated | unsaturated turn min/med/max |
|---|---|---|---|---|---|
| **10 m** | table | 0/200 | 3.6698 | 0.000 | 45.3 / **60.5** / 78.2 |
| **10 m** | model | 0/200 | **3.6698** | **0.000** | 45.3 / **60.5** / 70.9 |
| 6 m | table | 0/200 | 2.1542 | 0.025 | 44.1 / 65.9 / 89.3 |
| 6 m | model | 0/200 | 2.1802 | 0.010 | 44.1 / 65.9 / 89.1 |
| 4 m | table | 0/200 | 1.5739 | 0.595 | 66.9 / 72.8 / 88.1 |
| 4 m | model | 0/200 | 1.5596 | 0.565 | 44.1 / 71.8 / 84.2 |
| 3 m | table | 0/200 | 1.2832 | 0.915 | 74.8 / 77.2 / 86.0 |
| 3 m | model | 0/200 | 1.2280 | 0.780 | 72.4 / 77.6 / 87.8 |

**At 10 m — the cell that decides the claim — the two are indistinguishable.**
Nothing saturates there, so `t_settle` passes straight through to the commanded
turn, and that is where the projection's "matches `always90`'s zero at 29.6°
less turn" lives. Collisions 0/200 both, survivor separation p5 identical to
four decimals, saturation flags agreeing 200/200, median turn 60.5° both. Only
the extreme tail moves (max 78.2° → 70.9°, largest single-command shift 7.27°).

**Where the two differ is the short cells, and the model turns less.** Saturated
fraction 0.915 → 0.780 at 3 m and 0.595 → 0.565 at 4 m: the model resolves the
fast large-turn responses that bilinear interpolation across a 5°/15° grid
smears, so ~27 more runs at 3 m are judged to have time and are left unturned.
Collisions stay 0/200 and survivor separation p5 stays clear of `rpz`, but
**it moved in the less-conservative direction and that must not be buried.**

Stated as the quantity a scoring run would have to move: at 3 m the model
leaves **27 more of 200 runs unturned** and survivor separation p5 falls
**1.283 m → 1.228 m**. That is the specific number that must be shown not to
degrade before the swap is defensible — and **a 0/200-vs-0/200 collision
comparison cannot show it**, because at a 14 % baseline rate (`table_2_2.json`,
70/500) `n = 200` has no power against a change of this size. `CLAUDE.md`'s
rule that `n = 500` is already small for low-percent rates applies with more
force here, not less. Until that run exists, the swap is unjustified at the
short cells regardless of how well it does at 10 m.

---

## 4. The measured grid is knife-edge in exactly the cells the formula misses

Rebuilding the grid at tolerance 0.09 and 0.11 instead of 0.10:

| tolerance | max shift | cells moving > 0.5 s | > 1.0 s |
|---|---|---|---|
| 0.09 | 0.840 s | **4 / 234** | 0 |
| 0.11 | 0.775 s | **2 / 234** | 0 |

and the cells that move are precisely the anomalously fast large-turn ones:

    tol 0.09:  80/−90  0.590 -> 1.270      85/+30  0.620 -> 1.450
               80/−45  0.730 -> 1.365      90/+90  0.595 -> 1.435
    tol 0.11:  75/+15  1.390 -> 0.675      80/+15  1.395 -> 0.620

These read fast only because a secondary hump peaks 12–13 % *under* tolerance;
a 15 % larger excursion moves them from ~0.6 s to ~1.4 s. So the target is
ill-posed there, and no closed form should reproduce it. The reduced model does
track them (worst cell 0.175 s) because it integrates the same hump.

**One consequence for a claim already in the tree.** `T_SETTLE_HEURISTIC.md` §3
opens with "a 90° turn straight up settles in **0.595 s** and does not
dip-and-re-exit, where the same turn taken downward (2.120 s) and horizontally
(2.360 s) both do." That is cell `90/+90`, and at tolerance 0.09 it reads
**1.435 s**. The finding it supports was already negative — §3 concludes the
ridge is confined to within ~10° of vertical and the law never sits there — so
nothing downstream changes. But the 0.595 s number is tolerance-fragile and
should not be quoted as a vehicle property.

---

## What this does and does not license

**Does:** `t_settle` is a derived quantity, not a measurement, at every point
this repo needs it. The poles come from the gains, the small-signal law is exact
with a residue that is calculated rather than fitted, and the reduced model
closes the `k > 1` and cruise-speed holes the table has always had.

**Does not:** none of this shows the *projection* is better with a model than
with a table. The seam test says the method is unchanged where its claim lives
and slightly less conservative where it does not — which is a reason for care,
not a result.

**Does not authorise swapping the table in `experiment_projected.py`.**
`SPIKE_LOG.md` item **0---** pre-registers the projection with the table it was
measured with. Changing the method now would put an unscored substitution inside
the thing being scored. The sequencing decision is the owner's; the default
taken here is that `sim/settling_model.py` is a **follow-on**, and
`experiment_projected.py` is untouched.

**Does not transfer to `aas/`.** Same reason `ANISOTROPY.md` gives: these are
Chapter 2's gains on Chapter 2's airframe. The model is parameterized, so it
*could* be re-pointed at the AAS vehicle — but that needs that vehicle's gains
and inertia, and AAS measured the vertical axis as the sloppy one, which is the
opposite ordering. Do not carry these numbers across.
