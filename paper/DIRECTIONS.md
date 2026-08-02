# Research directions: what could be published, and what would kill each one

Written 2026-08-01, before any of the experiments below were run. Same
discipline as `results/chapter2/CRITERION.md` and `results/aas/SITL_CRITERION.md`
— the claim and the test that refutes it are fixed first, so a direction cannot
be talked into working after the fact.

Every novelty argument here is made **against `results/multi/literature.md`**
(30 verified references) plus the searches recorded in §6. Where a search was
partial, it says so. This repo has a standing rule against first-of-its-kind
claims, and it applies to everything below.

---

## 0. The problem with the current draft, stated first

`paper/multi_intruder.pdf` presents the continuum generalisation of Jenie's
twelve-plane search as its contribution. Its own measurements then say:

- searching the whole sphere buys **0 cases in 400** over twelve planes at
  `N ≤ 8`, median extra turn 0.03–0.12°; and
- in closed loop the sphere, twelve planes and I-3DVO's single plane are
  **indistinguishable** over 900 encounters.

A reviewer will read the contribution and then read those rows. The measurements
are right; the contribution is what is wrong. **The sphere search is the tool,
not the result.** Everything below assumes that decision, and treats the existing
1200-encounter apparatus as the experimental backbone that supports a *different*
claim.

What survives from the current draft as genuinely defensible, and should be
retained as supporting results rather than headline ones: re-planning as a
structural requirement, the margin, the flat-benchmark negative result, and the
loss I-3DVO's single plane actually incurs (21/400 at `N = 4`, 50/400 at `N = 8`).

---

## 1. Direction A — an exact solver, not a sampled one

> **BUILT AND MEASURED 2026-08-02. Condition 1 passes, condition 2 fires, and
> the direction dies on the terms set below.** `multi/exact.py`,
> `results/multi/EXACT.md`.
>
> The geometry is right and now proved rather than prototyped: the azimuth
> reduces to a real quartic and the arc decomposition disagrees with dense
> sampling on **0 of 400,000** samples. Condition 1 holds — a 65536-point
> lattice never beats it, at any `N` from 1 to 32.
>
> But the accuracy it buys is **0.02–0.08° of median turn**, not the 1.10° the
> lost prototype reported. The prototype was comparing against a version of
> itself that dropped double roots; fixing that made the comparison fair and the
> advantage almost vanished. This section already fixed the verdict for that
> case — "an accuracy claim worth 1.1° is not a paper" — and 0.03° is forty
> times smaller.
>
> Condition 2 fires outright: **9.2× slower at `N = 1` rising to 24.7× at
> `N = 32`** (5.2 ms against 0.57 ms; 149 ms against 6.0 ms). No Pi-class
> measurement is needed to call it.
>
> The fallback claim built to survive this — that the lattice reports spurious
> empty feasible sets and so fires the speed ladder unnecessarily — is **also
> unsupported**: 0 spurious empties in 900 encounters spanning `N = 1…32`.
>
> **What the direction produced instead is a negative result about the shipped
> method, and it is worth more than the algorithm would have been:** the cheap
> 4096-point lattice is within 0.03° of the exact optimum and never wrongly
> reports infeasibility. Together with §5's plane-family measurements that is a
> complete ablation of the *search* — breadth does not matter and exactness does
> not matter. Do not resurrect this as an algorithms contribution.

**Claim.** The minimum-turn, speed-preserving escape from a union of `N`
three-dimensional velocity obstacles can be computed **exactly**, in closed
form, rather than by sampling the sphere.

**The geometry, and it is checked (2026-08-01, prototype).** Fix a turn angle
`θ` from the current heading; the candidate directions form a circle. Write a
point on it as `u(φ) = cos θ·û + sin θ·(cos φ·e₁ + sin φ·e₂)` and let
`w(φ) = s·u(φ) − v_j`. Because `|e₁| = |e₂| = 1` and `e₁·e₂ = 0`, **both**
`w·a_j` and `|w|²` are affine in `(cos φ, sin φ)`:

    w·a  = p + q cos φ + r sin φ
    |w|² = |P|² + s² sin²θ + 2(P·Q) cos φ + 2(P·R) sin φ

so the cone boundary `(w·a)² = cos²α·|w|²` is a **quadratic** in `(cos φ, sin φ)`
— a quartic in `t = tan(φ/2)`, with closed-form roots. Each obstacle therefore
blocks a set of arcs with **closed-form endpoints**, and the feasibility oracle
on a level circle is exact in the azimuth dimension instead of sampled.

**Measured today**, `scratchpad/exact_arc.py`, against the shipped
`multi.obstacle.blocked_mask` as ground truth:

- the arc decomposition disagrees with dense sampling (2000 points per circle)
  on at most **0.05 %** of samples over 200 random circles, and every
  disagreement is a sample adjacent to an arc endpoint;
- against the shipped 4096-point lattice over 120 random encounters, the
  exact-in-azimuth solver finds a turn **1.10° smaller on the median**, is
  better in **99.2 %** of encounters, and is never worse by more than **0.13°**
  — which is inside the 1° resolution of its own outer scan.

**The risk, measured and not hidden.** As prototyped it is **slower** than the
thing it replaces: 0.16 ms (`N = 1`) to 2.2 ms (`N = 16`) per level circle,
against 0.01–0.20 ms for the entire 4096-point lattice sweep. The cost is
`numpy.roots` (a companion-matrix eigenvalue per obstacle) and a Python loop
classifying intervals. **The real-time claim rests entirely on fixing that**,
by a closed-form quartic, vectorised interval classification, and replacing the
180-step `θ` scan with exact event enumeration.

**What would kill it.**

1. *Optimality.* Exact event enumeration must never be beaten by a 65536-point
   lattice on any encounter in the existing sweeps. If the lattice ever wins by
   more than its own resolution, the boundary characterisation is wrong.
2. *Speed.* It must beat the lattice at `N = 1…32` by a stated factor on this
   desktop **and** on Pi-class hardware (the thesis flew a Pi 2). If it does
   not, the real-time contribution dies and only an accuracy claim survives —
   and an accuracy claim worth 1.1° is not a paper, because
   `experiment_plane_family_dynamic` already showed that in closed loop a
   difference of that size is invisible.
3. *Novelty.* See §6: the constant-speed case is done in the plane
   (`CSORCA`, Durand 2018) and the exact case is done in the plane
   (`ClearPath`, Guy 2009). If an exact 3-D constant-speed treatment exists,
   this reduces to an implementation note.

**Cost.** ~2 days for the exact enumeration and its proof; ~1 day for the
benchmark. **Venue.** RA-L / ICRA, as an algorithms contribution.

---

## 2. Direction B — the escape a VO computes is not the escape a quadrotor flies

> **RUN 2026-08-02, AND THE KILL CONDITION FIRED. `results/chapter2/LAG_MARGIN.md`.**
> The reading fixed below was applied without amendment and it says: **no
> evidence for scaling.** The discriminating cell (`d_sens = 10 m`) is flat at
> zero in every arm; `const 0.75 m` matches or beats the best lag arm at every
> distance; and at `d_sens = 4 m` the margin makes things *worse*, taking the
> baseline's 1/200 to 3–7/200 in seven of the eight margin arms, the eighth
> tying at 1. Per the wording fixed
> in §6.5, the manoeuvre-scaled form is **decoration** at `N = 1`.
>
> The mechanism was not on this section's list of three ways to die: a margin
> widens `α_vo`, which pushes the conic hyperbolic, which hands the encounter to
> Eq (2.30)'s speed increase — 0 firings at `d_sens = 3 m` in the baseline
> against 113 with `τ = 0.50`. The margin does not add conservatism to the law;
> it moves encounters into a different branch of it.
>
> **What survives is not this claim but the question underneath it**, and it
> moved to `N > 1` with the decision *rate* as the axis rather than the margin
> alone — `results/multi/MARGIN_CRITERION.md` §A. Chapter 2 commits once, so the
> table above is the commit-once end of that axis. Do not cite this section's
> claim anywhere; cite the negative result.

**Claim.** The feasible set must be intersected with the set of velocities the
vehicle can *reach before closest approach*, and the required time constant is
measurable rather than assumed. A reachability-constrained selection should
remove most of Chapter 2's dynamic-column collapse without touching the law.

**Why this repo can make the claim and others cannot.** The evidence is already
measured here and it is unusually clean:

- **The law is right and the vehicle is the problem.** A *kinematic* ownship
  clears **0/500** at every sensing distance including 2 m; the same escape
  velocities with the Table 2.1 cascade collide **245/500** at `d_sens = 4` m.
  The escape directions are correct; getting to them in time is what fails.
- **Two independently measured time constants for the same law**: `τ ≈ 0.30 s`
  after 0.10 s of dead time for PX4 v1.17.0 on an x500 in SITL (fitted to the
  `baseline` run's own CSV), against **~1 s** for Chapter 2's cascade. A factor
  of three, between two vehicles both called "a quadrotor".
- **A validated dynamics model** (`sim/dynamics.py`) and **47 recorded flights
  reproduced bit-exactly**, so a proposed constraint can be replayed against
  real recorded encounters rather than only against simulation.

**The mechanism, derived 2026-08-01 and now in `sim/lag_margin.py`.** For a
first-order velocity lag the entire first-order effect on the flown path is a
single bounded offset:

    x(t) − x_ideal(t) = (v₀ − v_t)·τ·(1 − e^{−t/τ}),   so   μ = τ‖v_t − v₀‖

— the flown path is the planned path displaced *backwards along the change*.
So the reachability constraint is not a set intersection but a **margin with a
closed form**, and one proportional to the size of the manoeuvre, which couples
it to the minimum-turn objective and makes it a fixed point. Chapter 2's
cascade is measured here at **τ = 0.43 s** to 1/e (the repo's earlier "~1 s" is
a settling time, not a time constant), putting μ at ~0.5 m against `rpz = 1 m`.

**Novelty: narrower than it looks, and this must be said before a reviewer says
it.** Tightening a constraint by a bound on the tracking error is standard —
it is what tube MPC does — and **AVO** (`vandenberg2011acceleration`) already
builds velocity obstacles for an agent that cannot change velocity
instantaneously. What is specific here is (i) the closed form for the case a VO
actually creates, a *step* velocity command under a first-order loop, (ii) that
μ scales with the manoeuvre and therefore has a fixed point with the minimum-turn
objective, and (iii) the empirical claim, which is the part nobody else can
make: two measured time constants for the same law on two vehicles, and a
published table whose failure it predicts. **Frame it as an explanation with a
constructive fix, not as a new constraint type.**

**What would kill it.** Run Table 2.2's dynamic cells with the margin enabled,
everything else fixed. Three ways it dies, and the experiment is built to show
each: collisions at `d_sens = 4` m do not fall substantially below the measured
245/500; or they fall only by making the law conservative everywhere, which the
`d_sens = 10` m control would show; or **a tuned constant margin does just as
well**, in which case the derived, manoeuvre-scaled form is decoration. That
last is the control that decides whether there is a contribution at all, and it
is in the sweep. A fourth, watched but not fatal: the margin can *empty* the
feasible set, and the thesis's own contribution 2 is then the honest fallback.

### How the result will be read — fixed 2026-08-01, before the sweep returned

Four arms and five distances admit many stories after the fact, so the reading
is fixed here first.

1. **The discriminating comparison is lag against the BEST constant, across all
   five distances at once** — not lag against baseline, which any inflation
   wins. The claim is that the margin must scale with the manoeuvre, so it
   survives only if **no single constant matches the lag arm at every
   distance**. A constant that wins at 4 m and loses at 10 m is not a
   competitor; a constant that matches everywhere kills the scaling claim.
2. **`d_sens = 10` m is the discriminating cell**, because that is where a
   constant margin should over-turn and a manoeuvre-scaled one should not. If
   lag and the constants are all ~0 there, then there is **no evidence for
   scaling** and the write-up must say that rather than lean on the
   short-sensing cells.
3. **No arm sits at the measured `tau = 0.43 s`** — 0.25 and 0.50 bracket it.
   That is enough to read a trend and not enough to quote `tau = 0.50` as the
   vehicle's constant. Do not.
4. **Validity gate, checked before anything is interpreted.** The baseline arm
   at `n = 200` must give *identical* collision counts to
   `monte_carlo.run_cell` at `n = 200` on the same seed — a prefix of the
   published 500-run cells, so the check is bit-level equality, not agreement
   within noise. If it fails, something other than the margin differs between
   the two call paths and every row is suspect.

### The approximation a reviewer will find

`mu = tau*||dv||` is exact for a **first-order** lag. Chapter 2's ownship is a
cascaded PID over rigid-body attitude dynamics, and `tau` measured to 1/e
summarises it *as if* it were first order. So the closed form is exact for the
model and an approximation for the vehicle. Bound it rather than wait to be
asked: replay encounters with `trajectory=True` and compare the actual position
offset at closest approach against `tau*||dv||`. If the real offset is
systematically larger, the margin is optimistic, and that is a limitation to
state — not a bug.

**Cost.** ~1 day for the first decisive run — the machinery exists.
**Venue.** The empirical core of the same RA-L/ICRA paper as A.

---

## 3. Direction C — reciprocity for constant-speed minimum-turn escapes in 3-D

**Claim.** A reciprocal version of the constant-speed 3-D rule, with a
no-oscillation property, fixes the failure this repo already measured: with
every vehicle avoiding, 16 vehicles give **9/40** collisions against 1/40 for a
single-avoider control, 5th-percentile separation 0.66 m against 1.42 m, and
**456** command reversals against 7.

**Novelty risk: the highest of the four.** RVO, HRVO and ORCA are the standard
answers and ORCA has a 3-D form; `CSORCA` (Durand 2018) is reciprocal *and*
constant-speed but planar and linearised. "3-D + constant speed + reciprocal"
is a gap, but it is the crossing of two known ideas, and without a proof of
non-oscillation a reviewer will call it incremental. **Do not start this before
A and B**; it is a second paper, and it needs the exact solver as its primitive.

**What would kill it.** Reversals must fall by an order of magnitude and
5th-percentile separation must beat the single-avoider control, at 16 vehicles.

---

## 4. Direction D — the margin from the measured error, not from taste

**Claim.** The planning margin `μ` should follow from the intruder-state
covariance in closed form, at a stated collision probability, rather than being
tuned. Already half-measured: at `σ = 1 m` — the drift the thesis reports in
flight — `μ = 0.5` collides in **6/200** encounters and `μ = 1.0` in **0**.

**Assessment.** Real, useful, and **not a paper on its own** — probabilistic
velocity obstacles exist (`gopalakrishnan2017prvo`). Best as a section in the
A+B paper, where it turns the margin from a magic number into a derived one and
directly answers the "perfect state information" limitation both the thesis and
the draft admit.

---

## 5. Direction E — the ablation nobody has published

**Claim.** In multi-intruder velocity-obstacle avoidance, **search breadth is
not what matters**; re-planning, the margin and reachability are. The evidence
exists: commit-once breaches 79 % of converging `N = 2` encounters and 23.5 % of
neutral-mission ones; the sphere beats twelve planes in 0 of 400 static cases
and is indistinguishable in 900 closed-loop ones; the standard fixed-collision-
point benchmark is flat in `N` (19.5° at `N = 1`, 21.0° at `N = 24`) and so does
not test what it appears to.

**Assessment.** Novelty by *methodology*, not by algorithm, and a real service
to the field — a reviewer's natural assumption is overturned with a
criterion fixed in advance and 1200+ encounters. Weakest as a standalone
submission, strongest as the experimental section of A+B. The
scenario-construction negative result is the part most worth defending on its
own.

---

## 6. The novelty search, and what is still unverified

Searched 2026-08-01. **Partial, and recorded as such.**

Found, and directly relevant:

- **`CSORCA` — Durand, "Constant speed optimal reciprocal collision avoidance",
  Transportation Research Part C, 2018.** Constant-speed ORCA for air traffic:
  it exists precisely because ORCA degenerates when agents cannot change speed.
  **Planar**, reciprocal, and linearised (half-planes). This is the closest
  prior art for the constant-speed constraint and **must be cited**; it is not
  in `references.bib` yet.
- **"Directional optimal reciprocal collision avoidance"**, Robotics and
  Autonomous Systems, 2020 — same family, planar.
- **A three-dimensional collision avoidance strategy for multiple UAVs using
  velocity obstacle**, Aerospace Science and Technology, 2025 — 3-D, multi-UAV,
  real-time on small drones, real flight experiments. But it is a **hybrid VO +
  spherical repulsive potential field** with destination-biased selection, i.e.
  heuristic, not an exact optimum. The nearest competitor for the *application*
  claim; not a blocker for the *exactness* claim.

Not found, and therefore the tentative gap: **an exact, globally optimal,
constant-speed minimum-turn escape from a union of velocity obstacles in 3-D.**
The neighbours are exact-but-planar (`ClearPath`), 3-D-but-discrete
(`jenie2016three`, twelve planes), 3-D-but-linearised (ORCA-3-D), and
3-D-but-heuristic (the 2025 paper above).

**Still to verify before any novelty sentence is written** — these are the
items that would embarrass the paper if a reviewer found them first:

1. The full text of the 2025 Aerospace Science and Technology paper (403 from
   ScienceDirect on this box).
2. `tan2020three` — already the single most important outstanding item in
   `results/multi/literature.md`, still unverified.
3. **SETTLED 2026-08-02 — direction A survives.** `guy2009clearpath` was read in
   full (UNC tech report 09-006; the SCA version is paywalled). It does **not**
   admit a fixed-speed constraint, on four counts recorded with quotations in
   `results/multi/literature.md`: the objective is Euclidean deviation from a
   desired velocity with `‖v‖` free; its exactness result (Lemma 1, the optimum
   lies on the boundary of the union) depends on that objective; extra velocity
   bounds are met by **removing the furthest agent** and re-solving until the
   answer complies, not by constraining; and it is planar, with the
   polynomial-time claim stated for "dimensionality of the constraints ...
   **two in our case**" and 3-D given one sentence with no formulation.
   `durand2018csorca` is now cited and verified likewise: planar, and its own
   future work is to add vertical manoeuvres *not combined* with horizontal
   ones, so 3-D constant-speed is open.
   The claim direction A may make is therefore narrower and better defined than
   the one written above: **not** the first exact solver over a union of
   velocity obstacles — ClearPath is that, in the plane, with speed free — but
   the exact **constant-speed** case, where fixing `|v| = s` is what removes the
   problem from the arrangement/QP family. Still open from this item: whether
   any ORCA-3-D variant keeps the cone rather than linearising it.
4. A targeted search for spherical-arrangement / spherical-conic methods in
   collision avoidance, which the searches so far did not reach.
5. **Constraint tightening by a tracking-error bound** — searched 2026-08-01,
   and it is prior art for direction B's *shape*, as suspected. Tube MPC
   tightens constraints by a fitted worst-case tracking tube, and inflating an
   obstacle by a fixed radius (0.3 m for the vehicle envelope is a published
   example) is routine practice. **The claim therefore cannot be "inflate by
   the tracking error".** What is left, and it is a sharper claim than the one
   it replaces: standard practice inflates by a **constant**, and the
   derivation here says the inflation must scale with **the size of the
   manoeuvre being commanded**, `μ = τ‖Δv‖`, which makes it a fixed point with
   the minimum-turn objective rather than a parameter. The constant-margin arm
   of `sim/experiment_lag_margin.py` is exactly the test of that claim against
   standard practice — and it is allowed to win.

---

## 7. The plan — **executed 2026-08-02, and it did not survive contact**

The plan below was: A for the algorithm, B for the empirical core, D and E as
sections. **A and B are both dead**, each by the experiment named above for it,
and the paper that is left is a different one. What follows replaces it.

### What the measurements killed

| direction | verdict | by which test |
|---|---|---|
| A — exact solver | **dead** | condition 2: 9.2–24.7× slower; condition 1 passes but buys 0.02–0.08°, not 1.10° |
| B — manoeuvre-scaled margin | **dead at `N = 1`** | discriminating cell flat; a tuned constant matches everywhere |
| B′ — margin/rate substitution | **dead at `N > 1`** | arms do not converge at 20 Hz, 80 → 1 |
| C — reciprocity | not started, and now needs a primitive that does not exist |
| D — margin from measured error | alive, as a section |
| E — the ablation | alive, and **now the spine** |

### The paper that the evidence supports

Not *"an exact, reachability-feasible solver"*. The honest title claim is about
**what determines safety in multi-intruder velocity-obstacle avoidance, and what
does not** — and the value is that both halves are measured against criteria
fixed in advance.

**What does not matter, each with a pre-registered negative:**

1. *Search breadth.* The whole sphere beats Jenie's twelve planes in 0 of 400
   static cases, and sphere / twelve planes / I-3DVO's single plane are
   indistinguishable over 900 closed-loop encounters.
2. *Search exactness.* The shipped 4096-point lattice is within **0.02–0.08°**
   of a provably exact solver, and never wrongly reports the feasible set empty
   (0 in 900). §1.
3. *The form of the margin.* A margin derived from the vehicle's own measured
   time constant is beaten by a tuned constant at `N = 1` and at every decision
   rate at `N > 1`. §2.
4. *The obvious benchmark.* The fixed-collision-point construction is flat in
   `N` — 19.5° at `N = 1`, 21.0° at `N = 24` — so it does not pose the problem
   it appears to.

**What does matter:**

5. *Re-planning and a margin, together.* Neither is sufficient. At the sparse
   density: re-planning alone 36/80, a margin alone 80/80, both 0/80. This also
   corrects an attribution the repo had already made in print.
6. *The thesis's own contribution 2, generalised.* The speed ladder repairs the
   feasibility a margin costs — emptied feasible sets 19/80 → 1/80, collisions
   7 → 1 — so contributions 2 and 3 of the thesis compose at `N` intruders,
   which §2.4 never claimed since it applied the speed increase only in the
   short-sensing branch.
7. *Reciprocity is not free.* 16 vehicles all avoiding: 9/40 collisions against
   1/40 for a single-avoider control.

That is a methodology-and-ablation paper, not an algorithms paper. It is
weaker as a headline and much harder to refute, and four of its seven points are
negative results with the reading fixed before the run. **It also does not need
a first-of-its-kind claim anywhere**, which matters here: §6 established that
Jenie already did multi-intruder 3-D constant-speed avoidance and that ClearPath
already did exact avoidance over a union of velocity obstacles in the plane.

### What would still strengthen it, in order

1. **Flight or SITL evidence for point 5.** Everything above is simulation. The
   AAS harness exists, the criterion discipline exists, and a scenario staging
   commit-once against re-planning is within reach. This is the single largest
   addition available.
2. **Direction D properly done** — the margin from the intruder-state covariance
   at a stated collision probability, rather than tuned. It is now the *only*
   principled account of the margin left standing, since B was supposed to be
   that and is not.
3. **`const 0.50` with the ladder**, to make point 6 a recommendation rather
   than a demonstration.

### What to abandon

Direction A as an algorithms contribution, and direction C, which was always a
second paper and needed A as its primitive. `multi/exact.py` stays as a
**verification tool** — it is what proved point 2, and it found a bug in itself
that a sampled reference could not have found.
