# Research directions II: publishing against the current VO / NLVO / NAO line

Written **2026-08-05**, before any of the experiments below were run. Same
discipline as the earlier `DIRECTIONS.md` (removed with `multi/` on 2026-08-05; recover at tag `pre-cleanup-2026-08-05`), `results/chapter2/CRITERION.md` and
`results/aas/SITL_CRITERION.md`: the claim and the test that would refute it are
fixed first, so a direction cannot be talked into working afterwards.

Occasion: the owner asked what the June-2025 Shiller work (NLVO → AO/NAO) and the
current NLVO literature imply for a publication here. The reading of those papers
is Session **2026-08-05d** in `SPIKE_LOG.md` and is not repeated; this file is
only the *directions*, their kill conditions, and the bibliography facts
established while writing it.

**Paths note (2026-08-05f):** references below to `multi/` and `results/multi/`
point at files removed in the cleanup. They are recoverable at tag
`pre-cleanup-2026-08-05`, and the findings they carry are summarised in
`CLAUDE.md` under "The multi-intruder extension was REMOVED".

Three standing rules apply and are not negotiable below: no first-of-its-kind
claim without a recorded search; the oracle arm of any prediction experiment is a
ceiling and never a method; and measured negatives are results, not failures.

---

## 0. Bibliography facts established 2026-08-05 (do not re-derive)

Verified this session, by fetching the records rather than by recalling them:

- **Stern & Shiller, *From NLVO to NAO*, arXiv:2506.06255** — **v1 only**, 6 Jun
  2025, 8 pp, 12 figures. **No journal reference, no DOI beyond the arXiv DOI,
  14 months on.** Comments field carries arXiv's own overlap note against 2504.13637.
- **Stern & Shiller, *Robot Navigation in Dynamic Environments using Acceleration
  Obstacles*, arXiv:2504.13637** — **v1 only**, 18 Apr 2025, 6 pp, 13 figures,
  likewise no journal reference. So both halves of the AO/NAO contribution are
  **preprints**; cite them as such (`@misc` with the arXiv id), and re-check for
  an archival version at submission time.
- **The minimum-time-horizon contribution *does* have an archival version, and
  `## Next` item 0+'s citation-hygiene worry was justified.** Verified via
  Crossref (`10.1007/978-3-7091-0277-0_26`):

  > Zvi Shiller, Oren Gal, Elon Rimon, **"Safe Navigation in Dynamic
  > Environments"**, *ROMANSY 18 — Robot Design, Dynamics and Control*, CISM
  > International Centre for Mechanical Sciences vol. 524, Springer Vienna,
  > 2010, pp. 225–232.

  Note the **third author differs** from the ICRA 2010 workshop paper (Rimon, not
  Fraichard), so these are companion items and not obviously the same text. Cite
  the ROMANSY chapter as the archival source of the minimum-time-horizon idea;
  keep the workshop paper only if a specific claim is taken from it, and read the
  ROMANSY text before asserting the two are the same contribution.
- **No 3-D extension of AO/NAO surfaced.** Searched: `acceleration obstacle` ×
  {UAV, 3D, quadrotor, thrust constraints, aerial} × {2025, 2026}; Shiller/Stern
  × {2026, three-dimensional, drones}; and the generic NLVO-2026 sweep. This is
  **"none found", not "none exists"** — a real novelty check needs a database
  search, not a web search, and must be run before any claim of the slot being
  open. Their own 2506.06255 conclusion names 3-D as future work.
- **Deliberately not used:** a citation count. One Semantic Scholar call returned
  an empty citation list for 2506.06255; on an arXiv-only preprint that is as
  consistent with an unindexed citation graph as with genuine zero. It is not
  needed for anything below and must not appear in a manuscript.

**Novelty-check list before any of §2–§5 is written up as new.** Surfaced in the
2026-08-05 searches, known only at abstract level, none yet read in full:

| item | why it bears |
|---|---|
| Kalaivanan et al., *Hybrid Velocity Obstacle–Nonlinear Control*, J. Field Robotics 2026 | switching between VO and a stabilising controller — adjacent to §2's re-decision question, planar nonholonomic |
| Nonlinear **Probabilistic** VO (NPVO) and the Fulgenzi/Laugier PVO line | the direct prior art for §3: uncertain obstacle prediction inside a VO |
| VO + CVaR under position uncertainty (MDPI *JMSE* 14(9):846, 2026) | risk-shaped VO with a Gaussian obstacle-position model |
| DR-ACBF, arXiv:2512.00462 — acceleration-space CBF with **latency tightening** | closest thing found to §4's closed-loop-reachability idea, in a different framework |
| RVC-NMPC, arXiv:2512.08574 — reciprocal velocity constraints, agile UAV | bears on the reciprocity negative, not on §2–§4 |

---

## 1. Framing rule: convergence first, not a scorecard

Their generalisation is of the **domain** (velocity → acceleration;
constant-velocity obstacle → arbitrary `c(t)`), planar by stipulation, point
mass, validated by illustration. This repo's is of the **cardinality** (one
intruder → `N`), in 3-D, on a rigid body, with Monte Carlo and 2021 flight logs.
These do not collide, and a comparison table reads as defensive.

Lead instead with the **independent convergence already found**: their obstacle
enlargement `e = (dt²/2)·|u_max|` is a margin that is *constant* given `dt` and
`u_max`, not manoeuvre-scaled — the same functional form `results/chapter2/LAG_MARGIN.md`
and `results/multi/MARGIN_RATE.md` arrived at from measurement, by a completely
different route. Two independent derivations of the same answer is a stronger
opening than any criticism.

State plainly what they are ahead on: nonlinear obstacle trajectories, and
answering the vehicle-limits problem by **moving the constraint set** instead of
inflating the radius — which is a better idea than the one this repo measured and
killed.

---

## 2. Direction E1 — the re-decision condition is the dominant free parameter

**The headline, and it needs no new experiment to state.** Four independent
discoveries on four different code paths: `ode4.m`'s `1e-5` re-plan gate, D13's
degrees-vs-m/s gate in Eq (4.4), AAS's 0.25 m/s tolerance against PX4's vz
estimate bias, and AAS's headless arming gate. Opening one threshold moves
3DVO-Dyn from 245 to 53 and I-3DVO from 11 to 2 collisions per 500 at
`d_sens = 4 m` — larger than the difference between the two algorithms, and
larger than D15's saturation difference in the same table. `MARGIN_RATE.md` then
gives the structural half: **re-planning and the margin are complements**, 36/80
and 80/80 alone against 0/80 together at the sparse density.

The AO/NAO papers generate "one move at every time step" and never discuss when a
decision is revisited; nor does any VO paper in `results/multi/literature.md`.
That makes this a contribution **to** their framework rather than a competitor.

**What would kill it, fixed now:**

- **K1.** If the effect is an artifact of one integrator's gate rather than a
  property of the decision rule, it dies. Refutation standard: the effect must
  hold on at least **two independent implementations** with different vehicle
  models. Currently satisfied — `sim/` (Chapter 2 cascade, Matlab lineage) and
  `multi/dynamic.py` + AAS/PX4 — and any write-up must present it that way and
  not as one table.
- **K2.** If a reviewer's obvious control — "just re-plan as fast as possible" —
  dominates everywhere, the claim reduces to *faster is better* and is not
  publishable. It already does **not**: opening `ode4.m`'s gate takes Table 2.2
  from 14/18 cells agreeing to 12/18, and the two columns want **opposite**
  settings. That asymmetry is the claim; if a re-run ever shows the fast setting
  weakly dominating in both columns, the direction collapses to a tuning note.
  **Two axes are in play there and the manuscript must not fuse them:** opening
  the gate makes the *reproduction* worse (14/18 cells → 12/18, fidelity to a
  printed table) while making I-3DVO *safer* (11 → 2 collisions). The asymmetry
  claim rests on the two columns wanting opposite settings; reproduction fidelity
  is not a safety result and may not be quoted as one.
- **K3.** The discriminating 2×2 is the **sparse** one (`N = 4`, `d_sens = 10 m`,
  `n = 80`, `margin_rate_sparse.json`). The moderate-density 2×2 quoted in
  `SPIKE_LOG.md` `## Status` (80/80, 80/80, 1/80) has its no-margin arm at a
  ceiling and cannot discriminate. Do not report the ceiling table as the result.

**Cost:** zero new compute. This is writing.

---

## 3. Direction E2 — the manoeuvring-intruder prediction ablation

**The one genuinely new experiment on the list, and it sits exactly on the axis
their line generalises.** Verified 2026-08-05: *every* intruder in this repo —
`sim/`, `scenario.py`, `stream.py`, `mission.py`, the 27 flights of 2021, every
AAS run — flies a straight line at constant velocity. Zero coverage of a
manoeuvring intruder. That is the one place this work is behind theirs on
substance rather than on domain, and it must not be softened.

The finding that makes it worth running rather than merely conceding: **NLVO's
generality lives in an oracle the paper never sources.** §II of the **ICRA 2010
workshop paper** — the text actually read, in Session 2026-08-05d; the ROMANSY
chapter is known from Crossref metadata only and has not been read — builds the
NLVO for an obstacle on a "general **known** trajectory `c(t)`" and attaches the
guarantee to the obstacle staying on it; the planner section then assumes only
positions and velocities, which yields a *linear* VO. NAO's answer — extrapolate
current acceleration — is one more Taylor term, not a predictor. **None of the
three papers read this session measures what the oracle is worth**, and that is
the extent of what has been checked: the probabilistic-VO line in §0 is unread,
and the gate at the end of this section decides whether the ablation is new or a
replication.

**Design (fix before running):**

- **Intruder models.** Add to `stream.py`: (i) step-acceleration, (ii)
  coordinated turn at constant rate. Parameters drawn from a fixed distribution
  committed with the criterion, and the constant-velocity intruder retained as a
  fifth cell so the existing tables remain the anchor.
- **Four predictor arms**, identical encounters, paired: constant-velocity (the
  law as it stands), constant-acceleration (NAO's model), **oracle `c(t)`**
  (NLVO's assumption), bounded-acceleration reachable set (the conservative
  alternative).
- **Crossed with re-decision rate** — this is the point, not a covariate. At
  minimum commit-once × 4 Hz × 20 Hz, because E1 says the rate is the larger
  lever and the two must be separated.
- **Primary metric:** collisions; secondary, commanded turn and 5th-percentile
  separation. `n` fixed in the criterion, not chosen after a look.

**Readings fixed in advance — the whole point of writing this before running:**

- **R1.** If the constant-velocity arm at **20 Hz** matches the oracle arm at
  **commit-once**, the result is *re-planning rate substitutes for prediction
  model*, and that is the paper's sentence. It is the outcome most likely to
  tempt a favourable rewrite later, so it is named here first.
- **R2.** If the constant-acceleration arm beats constant-velocity at **equal
  rate** by more than the paired noise band, NAO's extra Taylor term is worth
  something on a rigid body and the write-up says so — a positive result *for
  their method*, which this repo is obliged to report as readily as its own.
- **R3.** If the oracle beats everything by a wide margin at every rate, the
  honest conclusion is that **prediction, not geometry, is the binding
  constraint** in manoeuvring traffic — which argues against the whole VO family
  including this one, and gets reported.
- **R4 (kill).** If all four arms are indistinguishable at every rate, the
  manoeuvring intruder is not a discriminating population as constructed, the
  direction dies, and the construction — not the reading — is what gets
  rewritten, in a new pre-registration.

**Never carried into a claim:** the oracle arm. It is an upper bound nobody can
field.

**Novelty gate:** NPVO and the PVO line (§0 table) must be read in full first.
If either already runs this ablation, E2 becomes a replication in 3-D on a rigid
body — still worth a section, **not** worth a headline, and it gets demoted here
in writing before the experiment runs.

---

## 4. Direction E3 — a closed-loop reachable ACV, replacing their open-loop error term

**Contingent. Do not write this as available.** It depends on `## Next` item
**0---** (the forward projection) surviving its disjoint scoring run; if the
projection does not score, this has no measured basis and drops.

They state that all velocities in `ACV(t)` are assumed reached at `t` "when in
fact they are reached at `t + dt`", and patch it with the constant enlargement
`e`. Under a tracking controller the reachable set over `dt` is
`v + (v_cmd − v)(1 − exp(−dt/τ))` — a **contraction toward the command**, not a
box translate. One physically-grounded set replaces both their box and their
error term, and it enters as a restriction of the commandable velocity set, never
as a radius — which is precisely why it is **not** `LAG_MARGIN.md` again: the
measured negative there inflated `rpz`, widening `α_vo`, flipping the conic
hyperbolic and handing the encounter to Eq (2.30). A feasible-set restriction
cannot widen `α_vo`.

**Three things that must be said in the paper, not discovered by a reviewer:**

- **The guarantee changes.** Their `t_h` is minimum-time under maximum authority,
  which is what makes it an ICS-boundary approximation ("no inevitable collision
  for *any* admissible control"). A settling response gives "no collision *under
  this controller*" — controller-specific reachability, a weaker claim. The error
  direction is favourable (settling time always exceeds minimum time, so **their
  `t_h` is optimistic for any closed-loop vehicle**), but the swap must be named.
- **A single scalar `τ` will not carry it.** `ANISOTROPY.md`: the horizontal axis
  is **rate-limited, not first-order** — the velocity loop's output *is* the roll
  setpoint and pegs at the ±3 m/s clamp for a 0.5° turn, so there is no linear
  regime to linearise about; and D15 shows saturation dominating (±3 vs ±10 m/s:
  11/500 vs 140/500 at 4 m). The **precomputation** survives as a lookup over
  (`‖Δv‖`, direction); the scalar does not.
- **Two horizons, one of them uncomputed.** Their `t_h` is an *ownship*-side
  quantity. If `c(t)` is uncertain, the horizon over which `c(t)` is trustworthy
  is an *obstacle*-side quantity and is normally much shorter. Both ends are
  already measured here — `τ = 0.30 s` after 0.10 s dead time (`aas/predict.py`,
  off the `baseline` CSV) and `/tracks` at 1 Hz dead-reckoned, clamped at 2 s,
  against the thesis's 1 m PX4 drift — giving a usable window of roughly
  0.4–2 s, stated as `t_s < t_h < t_valid`. This is arithmetic on existing
  measurements, **not** a new measurement, and must be labelled that way.

**Kill conditions:** (a) 0--- fails to score → drops entirely; (b) it cannot be
tested standalone because it competes with re-planning faster, so the arm belongs
in `experiment_margin_rate`'s existing grid against the **sparse** 2×2 — if it
does not beat `const 0.50 m` there at matched rate, it is decoration by the same
standard that killed the manoeuvre-scaled margin; (c) DR-ACBF (§0) must be read
first — latency tightening in acceleration space may already be this idea in CBF
clothing.

---

## 5. Direction E4 — the attainable-acceleration set for a 3-D aerial AO/NAO

**Deliberately not a headline, and the reason is a measurement in this repo.**

Their `|u₁| ≤ 1, |u₂| ≤ 1` box is wrong for a quadrotor in a specifiable way:
with `a = (T/m)·n + g`, the attainable set is a **ball of radius `T_max/m`
centred at `g`, intersected with the tilt limit** — floor at free-fall, ceiling
at `T_max/m − g`, asymmetric in z. At the reproduction config (30 N, 1 kg) those
are real numbers, and the asymmetry is exactly the general argument for
restricting the escape upward (D2).

**The tension that must be stated rather than omitted:** `ANISOTROPY.md` measured
that D2's stated justification is **not operative at Chapter 2's speeds** — up
and down are identical to the timestep, because the ±3 m/s velocity clamp binds
long before thrust reaches the 0 N floor or the 30 N ceiling. So the set-geometry
argument is right in general and is *not* what binds here.

Consequently E4 is a **section, not a contribution**, unless a measurement first
shows the thrust set binding on some vehicle or regime this repo can fly. The
related caveat, also for the text: acceleration control does not remove the lag,
it moves it from the velocity loop to the attitude loop — a smaller residual, not
none. How much smaller is an **expectation, not a measurement**; measure it
before quoting a factor.

---

## 5b. Direction E5 — relax the constant-speed constraint (stops, slowdowns, speed-ups)

Added 2026-08-05 on the owner's proposal. **The constraint is measured to bind**,
which is what makes this different from a speculative generalisation: commanded
turns saturate at `pi/2` in **91.5 % of runs at `d_sens = 3 m`** and 59.5 % at
4 m (`PROJECTED.md`); Eq (2.32) has a **45° floor** while §4.3.2 records the RL
agent resolving the same conflict class at **23°**; and 23c fails with the turn
already at `pi/2` and no headroom. I-3DVO inherits minimum-turn-at-constant-speed
from Jenie [27], which inherits it from fixed-wing flight. A quadrotor can stop.
Contribution 2 already moves `|v|` — but only **upward**, and only as a fallback.

**Novelty, stated honestly and up front: "allow speed changes" is not new.**
RVO/ORCA admit any velocity in a disc, GVO is already 3-D, and `ClearPath` is
verified in `results/multi/literature.md` to leave `‖v‖` free. The defensible
unit is narrower: **what relaxing it buys in 3-D on a quadrotor whose escape
response is measured to be anisotropic and rate-limited** (`ANISOTROPY.md`:
vertical 0.210 s against horizontal 1.310 s for the same 15° turn; the horizontal
axis rate-limited with no linear regime to linearise about). That measurement is
the asset nobody else in this lineage has. Anything broader gets cut by a
reviewer, correctly.

**A quick check run 2026-08-05, and it is a check, not an experiment.**
`v_own = 0` tested for membership of the cone under the **signed** Eq (2.5),
ownship 2 m/s at 10 m on a designed collision course, coplanar, `T = 2.5 s`:

| `rpz` | `alpha_vo` | stopping is safe above bearing |
|---|---|---|
| 0.5 m | 2.87° | 2.87° |
| 1.0 m | 5.74° | 5.80° |
| 2.0 m | 11.54° | 12.04° |
| 3.0 m | 17.46° | 19.41° |

**Stopping fails exactly in the head-on case** — inside roughly the cone
half-angle — and is available everywhere else. That is the same threshold that
selects the hyperbolic branch, so **the one encounter the repo has flown on that
branch (`hyperbola`, 0.4° bearing) is precisely where stopping does not help.**
Counterintuitive, cheap to state, and it makes the relaxation a *structured*
widening rather than "add more velocities". Caveats that must travel with it: one
geometry family, instantaneous VO membership rather than a flown trajectory, and
**a real ownship cannot stop instantly** — deceleration is the same rate-limited
horizontal axis, so the settling machinery of `0---` applies to this arm too.

**Kill conditions, fixed now:**

- **K1.** If, on Chapter 2's population at `d_sens = 4` and `3 m`, a speed-free
  feasible set does **not** reduce collisions against the constant-speed law at
  matched re-decision rate, the direction dies. Matched rate is not optional —
  E1 says the rate is the larger lever.
- **K2.** If the benefit is entirely the *deceleration* half and vanishes once
  the ownship's measured deceleration limit is imposed, then the result is about
  the vehicle, not the law, and gets written that way.
- **K3.** If the relaxed law wins only by flying slower on average, report the
  time-to-goal cost alongside; a law that avoids by never arriving is not an
  improvement. Goal attainment is the metric Chapter 4's agent #2 failed on
  (0 %), and it is the obvious reviewer question here.
- **K4 (scope).** The comparison is against I-3DVO, not against ORCA. Claiming
  improvement over a planar reciprocal method this repo has measured itself
  failing at (9/40 collisions, 16 vehicles) would be indefensible.

**Relation to their line:** relaxing speed and bounding acceleration converges on
AO/NAO — it is the same instinct that took Stern & Shiller from velocity to
acceleration control, and their 3-D aerial slot is named as future work in
2506.06255's conclusion. Position this as validation, vehicle dynamics and the
E1 finding against a derivation, not as a race on the derivation.

---

## 6. Explicitly out

Closed, and not to be re-opened by this direction set:

- **Search breadth and search exactness.** Both fully ablated
  (`results/multi/EXACT.md`, plane family). 0.02–0.08° for 9–25× the cost, and a
  65536-point lattice never beats the exact solver. Useful *to* anyone extending
  AO/NAO to 3-D — their tessellated ACV grid goes cubic there — and that is the
  only form in which it may appear: a note for others, not a claim.
- **The manoeuvre-scaled margin.** Dead at `N = 1` and `N > 1` by pre-registered
  tests, and independently converged against by their own constant `e`.
- **The continuum sphere search as the paper's contribution.** `DIRECTIONS.md` §0
  and `EXACT.md` closed this from both sides.
- **Any first-of-its-kind claim**, especially on multi-intruder 3-D VO — Jenie
  2016 did it, and the capability was *lost* by I-3DVO's own contribution 1 and
  restored here.
- **Reciprocity.** Measured negative (9/40 collisions at 16 vehicles); it is a
  limitation to state, not a direction.

---

## 7. Packaging

**One paper, not two.** These fold into `paper/multi_intruder.tex`, whose rewrite
is already `## Next` item **0**. The Shiller reading changes that manuscript in
three ways and creates no second one:

1. **Related work** gains the AO/NAO preprints, the ROMANSY chapter, and the
   §1 framing (convergence first, then what they are ahead on).
2. **The headline becomes E1** — the re-decision condition, with the complement
   result as its structural half — replacing the search contribution the
   measurements removed.
3. **E2 supplies the one new experiment**, and it is the section that answers the
   question their line leaves open rather than the one it already answers.

Priority: **0--- (score the projection) → E1 (write) → E2 (pre-register, then
run) → E3 (only if 0--- scores) → E4 (section)**. E1 and the rewrite are the only
items that need no new compute, and they are the ones that unblock a submission.
