# Literature review for the multi-intruder extension

Compiled 2026-08-01 for `paper/multi_intruder.tex`. Companion file:
`paper/references.bib` (30 entries, all verified).

Statements below *about the draft* (that it does not truncate the velocity
obstacle, that it implements no speed increase, and the table of currently
uncited claims) were re-checked against the working tree at the end of this
session, after a concurrent session modified `paper/multi_intruder.tex`. That
change is a single additive hunk — a new expository §"The idea in plain terms"
at line 96 — and introduces no time horizon and no speed ladder, so all three
statements still hold. Re-check them if the tex moves again.

Verification standard used here: every entry's authors, title, venue, volume,
issue, pages and year were taken from the Crossref record for its DOI, or from
the publisher's landing page, or from the full text of the paper. **No field was
copied from the thesis's printed bibliography**, whose numeric fields are in
places incomplete (it prints Fiorini & Shiller as `pp. 760--` with no end page,
and Jenie 2016 as `vol. 39, pp. 1--12`, which is the early-access stub, not the
final pagination). Where a field could not be confirmed it is omitted from the
`.bib` entry. Things looked for and **not** verified are listed at the end.

---

## The headline finding, stated first

**The parent method already handles several intruders at once, in 3D,
non-cooperatively, at constant speed, by minimum turn.** Jenie et al. 2016
[`jenie2016three`] — reference [27] of the thesis, the paper the thesis corrects
two equations in — defines the multiple-encounter case explicitly. Verified
against the full text of the self-archived TU Delft copy, not a paraphrase:

- Their Eq. (4) is the union of velocity obstacles: `V_o ∈ ⋃_i VO_i ⟺ ∃i :
  V_o ∈ VO_i`. That is the same object as Eq. (`eq:feasible`) of our draft.
- Multiple obstacles are handled inside the avoidance plane by keeping "only
  ... `E_vo` points that are outside all other imminent `VO^φ`s" (their Fig. 6b
  shows two valid escape points surviving out of six intersections).
- The avoidance is by **pure turning** on the circle of `V_o` rotation, i.e.
  speed-preserving, and the escape chosen is "the one with the smallest `ε_vo`
  angle, which corresponds to the subtlest maneuver to avoid" — a minimum-turn
  objective.
- It is **uncoordinated / non-cooperative** by design; their Simulation-2 runs
  eight heterogeneous vehicles in a 3D super-conflict, each independently, and
  their Monte Carlo is 25 000 samples with zero collisions.
- Plane selection under multiple encounters: "the avoidance plane is chosen from
  those that can give a minimum level of danger based on the inclusion of `V_o`
  and the shape of `VO^φ`, before deriving the one that has the smallest
  `ε_avo`", with hyperbolic and triangular sections dropped.

So the draft's framing — "The I-3DVO law of Maalouly's thesis is strictly
pairwise... That construction does not extend to several intruders, because
there is in general no plane simultaneously optimal for all of them" — is
**true of the thesis's I-3DVO but not of the 3DVO literature it derives from**.
The thesis's own §1.3.4 says as much in one clause: "The resulting scheme was
also able to handle multiple intruders at the same time; however, the dynamics
of the ownship are not considered." The multi-intruder capability was present in
the parent method and was **lost** when the thesis replaced the twelve-candidate
plane search with the single closed-form "optimal" plane (`n_o ∥ d_vo`, Eqs.
2.24–2.25), which is defined for one intruder only. Our contribution is better
described as *restoring and generalising* that capability than as supplying it.

What survives scrutiny as genuinely different from `jenie2016three`:

1. **The search set.** Jenie's escapes live on a discrete family of avoidance
   planes (twelve, evenly spaced about the ownship X-axis in their example), so
   the escape directions lie on twelve great circles through `v_o` and the
   minimisation is over that discrete family. Ours is a minimisation over the
   whole sphere `S`, approached by a 4096-point golden-angle lattice plus
   bisection. How much this matters is **not established here and was not
   measured**: when the feasible set is large the two should agree closely, but
   twelve great circles are a measure-zero subset of the sphere, and §"Where the
   geometry runs out" reports the feasible fraction falling to 9% at `N=16` and
   1% at `N=32` — a regime in which a discrete family could plausibly report an
   empty feasible set where a global search finds an escape. That is a testable
   prediction, not a result, and it is the obvious experiment to run next.
2. **An explicit distance margin.** Jenie weighs planes by the *shape* of the
   conic section as a proxy for danger; we plan against `r_pz + μ` and judge
   against `r_pz`, so the margin appears directly in the achieved miss.
   [`haraldsen2020vehicle`] is the closest prior treatment of why a bare VO
   gives zero actual margin.
3. **The re-planning measurement.** Jenie re-plans continuously and never
   isolates it as a variable; we measure the cost of not doing so (79% of `N=2`
   encounters breach under commit-once, 100% by `N=6`). No source found states
   this quantitatively.
4. **The scenario-construction warning.** The measurement that a
   common-collision-point benchmark is flat in `N` (19.5° at `N=1` vs 21.0° at
   `N=24`) has no analogue found in the literature.

None of these is "the first non-reciprocal 3D multi-intruder velocity obstacle".
That sentence must not be written.

---

## 1. Velocity-obstacle foundations

**`fiorini1998velocity` — Fiorini & Shiller, IJRR 17(7):760–772, 1998.**
Introduces the velocity obstacle: the set of ownship velocities that lead to
collision with an obstacle moving at a known constant velocity is a cone in
velocity space, translated by the obstacle's velocity. Avoidance is the
selection of a velocity outside that cone; the set of avoidance velocities is
intersected with the dynamically admissible set to keep the manoeuvre feasible.
Planar, single or multiple static/moving obstacles, non-reciprocal.
*Relation:* this is the construction our Eq. (`eq:vo`) states in 3D; every later
entry in this file descends from it, and it is the correct citation for the
cone itself.

**`chakravarthy1998obstacle` — Chakravarthy & Ghose, IEEE T-SMC-A 28(5):562–574,
1998.** Develops the collision cone independently of and contemporaneously with
the velocity obstacle, for irregularly shaped objects on unknown trajectories in
the plane, and gives conditions under which collision is imminent.
*Relation:* the imminence test we use — the signed approaching condition in
Eq. (`eq:vo`), the second clause — is the collision-cone condition; this is the
right citation for it, and the thesis does not cite it at all.

**`chakravarthy2012generalization` — Chakravarthy & Ghose, Autonomous Robots
32(3):243–266, 2012.** Generalises the collision cone to 3D environments for
motion-safety analysis, with arbitrary object shapes.
*Relation:* an earlier 3D lift of the cone than Jenie's, but framed as a safety
/ detection criterion rather than as a manoeuvre-selection rule, so it does not
produce an escape velocity and does not treat the union over several obstacles
as a search space.

**`large2002towards` — Large, Sekhavat, Shiller & Laugier, IROS 2002,
1:607–612.** Introduces the nonlinear velocity obstacle (NLVO): when the
obstacle follows a general known trajectory rather than a straight line, the
velocity obstacle is a warped cone built as the union of temporal elements
`NLVO(t)`.
*Relation:* we assume constant-velocity intruders, so we use the linear cone;
NLVO is what would be required to drop that assumption, and it is the honest
citation for "intruders that manoeuvre" being out of scope.

**`wilkie2009generalized` — Wilkie, van den Berg & Manocha, IROS 2009,
5573–5578.** The generalized velocity obstacle: instead of assuming the robot
can instantaneously take any velocity, the obstacle is defined directly over the
robot's *control inputs* under its own motion model, so that car-like and other
non-holonomic vehicles are handled without a post-hoc feasibility clamp. Thesis
reference [25].
*Relation:* the same move our short-sensing extension needs — pushing the
vehicle's own dynamics inside the obstacle definition rather than filtering
afterwards — done in the plane and for a single-integrator-plus-steering model,
not for a quadrotor.

**`shiller2010nonlinear` — Shiller, Gal & Fraichard, ICRA 2010 workshop on
Guaranteeing Safe Navigation in Dynamic Environments.** Derives the *minimum
safe time horizon* at which the NLVO should be truncated so that its boundary
conservatively approximates the boundary of the set of inevitable collision
states, obstacle by obstacle. States plainly that "to account for collisions
that occur only within a specified time horizon `t_h`, the NLVO is truncated."
*Relation:* this is the principled treatment of truncation and it is the
citation to use if a time horizon is ever added — but see the note below: **the
draft does not currently truncate**, it gates by sensing distance `d_sens`,
which is a range gate, not a time horizon.

**On the origin of the truncated velocity obstacle.** Checked directly rather
than assumed, because it is the entry most likely to attract a confident wrong
answer. The explicit `VO^τ` notation now standard in the literature is stated in
`vandenberg2011reciprocal` §4.1 ("the velocity obstacle for A induced by B for
time window τ ... the cone is truncated by an arc of a disc of radius
`(r_A+r_B)/τ` centred at `(p_B−p_A)/τ`"), and that paper attributes the idea to
its own reference [5], which is `fiorini1998velocity`. The time-horizon
*selection* problem is treated in the NLVO line, `shiller2010nonlinear`. Correct
attribution is therefore: origin `fiorini1998velocity`, the `VO^τ` form
`vandenberg2011reciprocal`, the optimal horizon `shiller2010nonlinear` — cite
all three, or cite none and say we do not truncate.

## 2. Reciprocal and multi-agent variants

**`vandenberg2008reciprocal` — van den Berg, Lin & Manocha, ICRA 2008,
1928–1935.** The reciprocal velocity obstacle. If two agents each apply the
plain VO to the other, both dodge the same way and then dodge back, and the
motion oscillates; RVO fixes this by having each agent take half the deviation,
assuming the other takes the other half. Planar, many agents.
*Relation:* this is the source for the draft's §`sec:limits` claim that "it is
well known that naïve velocity obstacles oscillate under reciprocity", which is
currently uncited; it is also precisely the assumption our problem does *not*
make, because our intruders never react.

**`vandenberg2011reciprocal` — van den Berg, Guy, Lin & Manocha, ISRR /
Springer STAR, 3–19, 2011.** ORCA. Each neighbour's truncated velocity obstacle
`VO^τ` is convexified into a single half-plane of permitted velocities; the
intersection of those half-planes is a convex polytope, and the new velocity is
the point in it closest to the preferred velocity, found by a low-dimensional
linear program. Each agent takes half the responsibility and no communication is
required.
*Relation:* this is the strongest competitor and the entry that most constrains
the novelty claim — it solves exactly "many obstacles at once, minimising
deviation" — but it differs on three axes we depend on: it is **reciprocal**
(halved responsibility is unsound against a non-reactive intruder), it
**convexifies** (our feasible set is deliberately the exact non-convex
complement of the union of cones, and a half-plane relaxation of a wide
close-range cone would report infeasible where we find an escape), and it
minimises Euclidean distance to a preferred velocity rather than **angle at
constant speed**. Also, as published it demonstrates 2-D only — the paper's own
conclusion says "we have demonstrated results for only 2-D environments.
However, all definitions and the algorithm can be extended to 3-D."

**`snape2011hybrid` — Snape, van den Berg, Guy & Manocha, IEEE T-RO
27(4):696–706, 2011.** The hybrid reciprocal velocity obstacle: RVO's shared
responsibility leaves a reciprocal-dance failure mode when agents are nearly
head-on and pick opposite sides; HRVO enlarges the obstacle asymmetrically so
the side choice is consistent. Planar, demonstrated on real differential-drive
robots.
*Relation:* a second citation for the reciprocity-oscillation limitation; the
failure it fixes cannot arise for us, since intruders do not choose sides.

**`vandenberg2011acceleration` — van den Berg, Snape, Guy & Manocha, ICRA 2011,
3475–3482.** Acceleration-velocity obstacles: reciprocal avoidance where each
agent's velocity is constrained to change at a bounded rate, so the permitted
set accounts for the fact that a commanded velocity is not attained instantly.
*Relation:* the closest prior work to §`sec:limits`'s "short sensing requires
intersecting the feasible set with a *reachable* set" — it is the reciprocal,
planar version of the extension we defer.

**`guy2009clearpath` — Guy et al., SCA 2009, 177–187.** ClearPath: recasts
reciprocal `n`-body avoidance as an optimisation over the arrangement of the
`n−1` velocity obstacles and shows the optimum lies on the boundary of the
union, giving an efficient, highly parallel exact solution for thousands of
agents.
*Relation:* the direct prior statement of the geometric fact our §"Planning
margin" relies on — the minimiser lies **on the boundary** of some obstacle —
and the prior art for solving the union exactly rather than by convex
relaxation; planar and reciprocal, whereas ours is 3-D and one-sided.

**Settled 2026-08-02 against the full text** (UNC tech report 09-006, the
ClearPath preprint; the SCA version is paywalled and the ACM/EG/ResearchGate
copies all refused). This was `DIRECTIONS.md` §6.3's sharpest open question,
because **direction A dies if ClearPath already admits a fixed-speed constraint
in 3-D.** It does not, on four counts, each quoted from that text:

- **Speed is a free variable.** The objective is `Minimize ‖v_new_A − v_des_A‖₂`
  — Euclidean deviation from a desired velocity over the whole velocity space.
  There is no constraint on `‖v‖` anywhere in the formulation.
- **The exactness lemma depends on that.** Lemma 1: "If `v_des_A` is inside PCR,
  `v_new_A` must lie on the boundary segment of the FVO of one of the
  neighbors." The argument is that the minimiser of a Euclidean distance to an
  interior point, over the complement of a union of convex sets, is attained on
  the union's boundary. Fix `‖v‖ = s` and the objective becomes angular distance
  on a sphere and the desired velocity is not in the ambient feasible space at
  all; Lemma 1's argument does not transfer, which is exactly why the
  constant-speed problem needs the arc characterisation of direction A.
- **Extra velocity constraints are handled by discarding obstacles, not by
  inclusion.** "In case the optimal solution to the quadratic optimization
  problem doesn't satisfy these bounds, we relax the constraints by removing the
  furthest agent from A, and recompute the optimal solution by considering only
  `N − 1` agents." So kinodynamic bounds are enforced by dropping intruders
  until the answer happens to comply — acceptable for crowd animation, not for a
  safety case, and the opposite of what a fixed-speed escape requires.
- **It is planar, and the polynomial-time claim is stated for the plane.** "We
  also assume that the agents are moving on a 2D plane, though our approach can
  be extended to handle agents moving in 3D space" — one sentence, no
  formulation — and "It has a polynomial time solution when the dimensionality
  of the constraints is constant – **two in our case**." Its constraints are
  `4N` *linear* ones (two cone edges, a truncated-time bound in which the exact
  boundary curve `γ_AB` is deliberately replaced by "a conservative linear
  approximation `Γ_AB`", and a side-choice constraint), so even in the plane the
  truncation is linearised.

**Conclusion: direction A survives, and the claim it may make is narrower and
better defined than before.** Not "the first exact solver for a union of
velocity obstacles" — ClearPath is that, in the plane, with speed free. The
claim is the exact **constant-speed** case, where the fixed-speed constraint is
what removes the problem from the QP/arrangement family ClearPath belongs to.
Cite ClearPath as the prior exact treatment and say precisely which assumption
differs.

**`durand2018csorca` — Durand, *Transportation Research Part C* 96:366–379,
2018.** CSORCA: constant-speed optimal reciprocal collision avoidance for air
traffic. It exists because ORCA degenerates when agents cannot change speed —
Durand's §1 notes the failure "occurs when two similar speed aircraft which can
only change headings converge". Each pair defines two semi-planes; their
intersection is "a convex constraint surface `C_i`", intersected with "the arc
`A_i` of possible aircraft `i` turning range" to give the arc of conflict-free
headings, and the new heading is the one closest to the ideal heading.
*Relation:* **the closest prior art for the constant-speed constraint, and it
must be cited** — `DIRECTIONS.md` §6 flagged its absence and it is now in
`references.bib`. Verified against the full text (open copy, ENAC HAL
`hal-01903018`), and the characterisation `DIRECTIONS.md` gave it holds on both
counts, with two additions that matter:

- **Planar, by the author's own account of what is left to do.** The simulations
  are "in the horizontal plane", and the conclusion's next step is "to add
  vertical maneuvers to the model" — and even then, "the vertical option will
  **not** be combined with a horizontal maneuver". So the state of the art in
  constant-speed reciprocal avoidance is planar, with a segregated 2.5-D
  extension named as future work. A genuinely 3-D constant-speed treatment is
  open, which is the gap directions A and C sit in.
- **The convexification is admitted to lose the guarantee.** When the semi-plane
  intersection is empty, "every semi-plane is equally slightly moved until an
  intersection appears. The convex `C_i` does not guarantee a conflict free
  maneuver anymore, but it remains close to the conflict free domain." That is
  the linearised family conceding exactly the failure mode our non-convex
  formulation is built to avoid: the dense/close-range case where a half-plane
  relaxation reports infeasible or unsafe where an exact treatment still finds
  an escape. Quote it rather than assert it — it is a stronger argument for the
  exact set than anything we could measure.

**`gopalakrishnan2017prvo` — Gopalakrishnan et al., IROS 2017, 1089–1096.**
PRVO: propagates Gaussian uncertainty in neighbours' positions and velocities
through the reciprocal velocity obstacle and enforces a chance constraint, so
the avoidance holds with a specified probability.
*Relation:* the citation for §`sec:limits`'s "perfect state information" item —
this is what handling the thesis's reported 1 m position drift would require,
and we do none of it.

## 3. Three-dimensional velocity obstacles and UAVs

**`jenie2014velocity` — Jenie, van Kampen, de Visser & Chu, AIAA GNC 2014.**
Applies the velocity obstacle to *non-cooperative* UAV encounters — intruders
flying independent missions with no coordination and no right-of-way rules — in
planar scenarios. Thesis reference [26].
*Relation:* establishes the non-cooperative framing this whole line of work,
including ours, sits in; 2-D only, so it is the paper 3DVO lifts.

**`jenie2015selective` — Jenie et al., JGCD 38(6):1140–1146, 2015.** The
selective velocity obstacle: adds navigation modes and right-of-way rules so
that cooperating aircraft resolve a conflict consistently, selecting which part
of the VO each is allowed to use.
*Relation:* recorded because the citation key `jenie2016selective` would merge
two genuinely different Jenie papers — the *selective* VO (2013 conference /
2015 journal, cooperative, planar) and the *three-dimensional* VO (2016,
uncoordinated) — and only the latter is the thesis's [27].

**`jenie2016three` — Jenie et al., JGCD 39(10):2312–2323, 2016.** The 3DVO
method: lifts the VO to three dimensions by intersecting the collision cone with
an *avoidance plane* through the ownship, solving the resulting conic
intersection for escape points at constant speed, and choosing among twelve
discretised planes. Adds a *buffer velocity set* to absorb obstacle manoeuvres.
Multiple encounters are handled by the union of Eq. (4) and by admitting only
escape points outside every other imminent obstacle; validated on a 25 000-sample
Monte Carlo and an eight-vehicle 3-D super-conflict, with zero collisions.
*Relation:* the direct parent of the thesis's I-3DVO **and the strongest
weakener of our novelty claim** — it is already 3-D, already non-reciprocal,
already speed-preserving, already minimum-turn, and already multi-intruder over
a union of cones. See the headline section above for what remains distinct.

**`tan2020three` — Tan, Huang, Tan & Teo, JIRS 97(1):227–248, 2020.**
Bibliographic record verified via Crossref; **primary text not retrieved** —
Springer redirects to an authentication endpoint, ProQuest serves metadata only,
and Semantic Scholar holds no abstract for this DOI. What follows is therefore
the *thesis's* characterisation (§1.3.4) and not something read: it improves the
3DVO formulation of `jenie2016three` by extending it to static obstacles and by
refining how avoidance-plane candidates are selected, for multiple UAVs. Thesis
reference [28].
*Relation, as far as can be claimed:* on the thesis's account this is the other
published improvement to the same plane-selection step the thesis's
contribution 1 addresses, which would make it the nearest competitor to I-3DVO
itself. **This entry should be read before the paper is submitted** — it is the
second most novelty-relevant reference in this file, and if it also does
multi-intruder selection over a union of cones it reinforces the headline
finding above.

**`alonsomora2015collision` — Alonso-Mora, Naegeli, Siegwart & Beardsley,
Autonomous Robots 39(1):101–121, 2015.** Local motion planning for a set of
agents navigating in **3D**, heterogeneous in size, dynamics and
"aggressiveness" (how much of the avoidance each takes on), built on velocity
obstacles and solved by convex optimisation in velocity space, with hardware
results on quadrotors.
*Relation:* the closest thing in the literature to a 3-D multi-agent VO with an
optimisation-based selection, and it explicitly parametrises the reciprocity it
assumes — so it covers the cooperative half of the space we deliberately leave;
it optimises over a convexified region and does not preserve speed.

**`douthwaite2019velocity` — Douthwaite, Zhao & Mihaylova, Unmanned Systems
7(1):55–64, 2019.** Critical comparison of VO, RVO, HRVO and ORCA, each
evaluated against increasing agent populations and varying sensing assumptions
over a 1000-cycle Monte Carlo. ORCA is reported as the most scalable in
computation time and collision likelihood; HRVO as the best under obstacle
trajectory uncertainty. The abstract notes "a problem of symmetry not considered
in the literature". Dimensionality is not stated in the abstract and the full
text was not retrieved, so no claim is made here that the comparison is 3-D.
*Relation:* the survey to cite when asserting what the reciprocal family does
and does not do, rather than asserting it from memory.

**`choi2017velocity` — Choi, Rubenecia, Shon & Choi, Sustainability 9(7):1174,
2017.** A 3-D velocity-obstacle avoidance scheme for low-cost micro UAVs, whose
premise is that the obstacle's size, position and velocity are *not* directly
known and must be inferred from limited sensor readings before the velocity
obstacle can be generated.
*Relation:* addresses the sensing gap our draft lists as a limitation
("intruder positions and velocities are exact"); its multiple-obstacle handling
could not be confirmed (see unverified list).

**`lin2018fast` — Lin, Castano & Xu, ICUAS 2018, 559–568.** A fast geometric
avoidance algorithm for fixed-wing UAS that computes an escape *heading angle*
rather than an escape velocity, and shows avoidance succeeds provided the
manoeuvre begins before a critical time derived from the encounter geometry.
Thesis reference [29].
*Relation:* the same "turn, don't change speed" commitment we make, and the
closest published analogue of the minimum-turn-rate criterion the thesis says is
missing for quadrotors — but at ~1500 m sensing ranges, three orders of
magnitude above ours.

**`maalouly2021geometrically` — Maalouly, Sharf & Mantegh, ICUAS 2021,
1096–1105.** The thesis's own Chapter 2 publication: optimal avoidance-plane
selection, the speed-increase option for short sensing, and the dynamics
heuristic. Thesis reference [44].
*Relation:* the method being extended; it is the source of the 45° floor our
Table `tab:single` compares against.

## 4. Safety analysis of the velocity obstacle

**`haraldsen2020vehicle` — Haraldsen, Wiig & Pettersen, CDC 2020, 5340–5347.**
Analyses the safety guarantee of the velocity obstacle algorithm for a vehicle
of non-zero extent and non-trivial dynamics, i.e. the gap between what the VO
geometry promises and what the vehicle achieves. Thesis reference [53].
*Relation:* the closest prior treatment of the fact our §"Planning margin"
exists to fix — that a velocity on the cone boundary buys a predicted miss of
exactly `r_pz` and an actual margin of zero — and the citation to use for `μ`.

## 5. Other families (context only)

**`khatib1986real` — Khatib, IJRR 5(1):90–98, 1986.** The artificial potential
field: obstacles repel, the goal attracts, and the robot descends the resulting
field in real time.
*Relation:* the standard comparison point; `jenie2016three` benchmarks 3DVO
against a potential-field method and notes it is not designed for multiple
encounters, and the thesis's §1.3.2 cites the local-minima problem. We do not
use it.

**`marchidan2020collision` — Marchidan & Bakolas, JGCD 43(1):96–110, 2020.**
Collision-avoidance vector fields giving a UAV a smooth collision-free
manoeuvre among static and moving obstacles, with controllers derived to follow
them. Thesis reference [15].
*Relation:* a vector-field alternative to velocity-space selection; planar, per
the thesis's own reading of it.

**`kamel2017robust` — Kamel, Alonso-Mora, Siegwart & Nieto, IROS 2017,
236–243.** Nonlinear model-predictive control for multiple micro aerial
vehicles, in which avoidance constraints are imposed over a receding horizon and
robustness to state uncertainty is handled inside the optimisation.
*Relation:* the optimisation-based alternative that *does* naturally handle both
several obstacles and vehicle dynamics at once — which is the combination our
short-sensing extension is missing — at a computational cost far above the
0.1 ms the thesis reports for I-3DVO.

**`zhou2015reachable` — Zhou & Baras, CDC 2015, 5947–5952.** Computes the
reachable set of the intruder and solves a convex program subject to the
ownship's control constraints to obtain an avoidance manoeuvre. Thesis
reference [17].
*Relation:* the concrete form of the "intersect the feasible set with a
reachable set" work §`sec:limits` defers, and the source of the objection that
reachable-set computation is expensive.

**`he2020deep` — He, Aouf, Whidborne & Song, arXiv:2008.02521, 2020.**
TD3-from-demonstrations: an imitation-learning phase on expert demonstrations
followed by ordinary TD3, for a UAV local planner selecting 3-D velocity
setpoints from depth images. Thesis reference [36]; it is the source of the
thesis's decision to use no collision penalty in its reward.
*Relation:* context for the learned-policy comparison the draft makes (the RL
agent resolving comparable conflicts with ~23° turns); it is a preprint, so no
journal fields are claimed.

**`wang2020two` — Wang, Fan, Han & Pan, IEEE RA-L 5(2):3098–3105, 2020.**
Two-stage learning for decentralised multi-UAV avoidance under imperfect
sensing: stage one imitates ORCA, stage two improves on it by reinforcement
learning. Thesis reference [41].
*Relation:* the clearest demonstration that the learned multi-agent policies in
this space are bootstrapped from ORCA and therefore inherit its reciprocity
assumption — all agents must run the same policy — which is exactly the
assumption our non-reactive intruder model refuses.

**`yasin2020unmanned` — Yasin et al., IEEE Access 8:105139–105155, 2020.**
Survey of UAV collision-avoidance systems and approaches, dividing the problem
into sensing and manoeuvre planning and comparing method families. Thesis
reference [6].
*Relation:* the survey the thesis leans on for the claim that geometric methods
suit real-time dynamic-obstacle avoidance; useful for one framing sentence, not
for any technical claim.

**`panerati2021learning` — Panerati et al., IROS 2021, 7512–7519.**
`gym-pybullet-drones`: an open-source Gym environment with PyBullet physics for
RL on single- and multi-quadrotor control. Thesis reference [2].
*Relation:* the simulator behind the thesis's Chapter 4, included because the
multi-intruder policy is a plausible baseline for that environment; not used in
this draft.

---

## Where this work sits, plainly

Covered by prior art, and must not be claimed as new:

- 3-D velocity obstacles for UAVs — `jenie2016three`, `tan2020three`,
  `alonsomora2015collision`, `chakravarthy2012generalization`.
- Handling **several** obstacles as a union of cones — `jenie2016three` Eq. (4),
  `guy2009clearpath` (which additionally proves the optimum is on the union's
  boundary), `vandenberg2011reciprocal` (by convex relaxation).
- Non-cooperative / uncoordinated intruders — `jenie2014velocity`,
  `jenie2016three`.
- Speed-preserving minimum-turn escape selection — `jenie2016three`,
  `lin2018fast`.
- Multi-obstacle 3-D avoidance validated on flying hardware —
  `alonsomora2015collision`, `kamel2017robust`.

Not found in any verified source, and therefore the defensible contribution:

- Selection over the **whole** sphere of constant speed rather than over a
  discrete family of avoidance planes, i.e. the continuum limit of
  `jenie2016three`'s twelve-plane search, and the accompanying measurement of
  the **feasible fraction** of that sphere as a function of `N` and `d_sens`.
- The isolation and measurement of **re-planning as a structural requirement**
  rather than a refinement (commit-once: 0 breaches at `N=1`, 79% at `N=2`,
  100% at `N≥6`). Every VO method in this file re-plans every cycle; none
  measures what it costs not to.
- The negative methodological result that a **common-collision-point
  multi-intruder benchmark is flat in `N`** and therefore does not test what it
  appears to.
- An explicit **distance margin** `μ` in place of the thesis's overturning
  heuristic, motivated by the boundary-tangency fact that `guy2009clearpath` and
  `haraldsen2020vehicle` establish.

Two framing corrections the draft should absorb:

1. The abstract's "That construction does not extend to several intruders" is
   about the thesis's I-3DVO, not about 3DVO. Say so explicitly, and say that
   `jenie2016three` handled `N` intruders and that the thesis's optimal-plane
   contribution is what gave that up.
2. **The draft does not truncate the velocity obstacle.** Eq. (`eq:vo`) is an
   untruncated cone plus a signed approaching test, and `d_sens` is a range
   gate, not a time horizon `τ`. Either add truncation and cite
   `fiorini1998velocity` / `vandenberg2011reciprocal` / `shiller2010nonlinear`,
   or state that no time horizon is used and that a distant obstacle on a
   collision course constrains the sphere regardless of time-to-closest-approach.
   Do not cite truncation for something the code does not do.

Claims in `multi_intruder.tex` that currently carry no citation and now have one:

| Claim (location) | Entry |
|---|---|
| "naïve velocity obstacles oscillate under reciprocity" (§`sec:limits`) | `vandenberg2008reciprocal`, `snape2011hybrid` |
| the minimum-turn velocity is tangent to a cone, so the margin is zero (§Planning margin) | `guy2009clearpath`, `haraldsen2020vehicle` |
| the collision cone / approaching condition (Eq. `eq:vo`) | `fiorini1998velocity`, `chakravarthy1998obstacle` |
| "requires the feasible set to be intersected with the set of velocities the vehicle can reach" (§`sec:limits`) | `vandenberg2011acceleration`, `zhou2015reachable`, `kamel2017robust` |
| perfect intruder state assumed (§`sec:limits`) | `gopalakrishnan2017prvo`, `choi2017velocity` |
| the RL agent resolved comparable conflicts with ~23° (§`sec:single`) | `he2020deep`, `wang2020two` |

---

## Looked for and NOT verified — excluded from `references.bib`

- **Any non-reciprocal, 3-D, speed-preserving minimum-turn selection over a
  *global* search of the union of cones on the speed sphere.** Searched for
  directly; nothing found that does this, and the nearest neighbour is
  `jenie2016three`'s discrete twelve-plane version. Recorded as a *negative*
  search result, not as evidence of novelty — absence of a search hit is weak
  evidence, and this literature is large.
- **Ferrera et al., "Decentralized 3D Collision Avoidance for Multiple UAVs in
  Outdoor Environments", *Sensors* 18(12):4101, 2018** (doi 10.3390/s18124101).
  Record and full text verified, then **excluded on content**: it is not
  velocity-obstacle based (concentric cylindrical safety zones and a
  counter-clockwise roundabout rule), it is cooperative — "it is assumed that
  all UAVs follow the same rules" — and it reduces speed during avoidance. Not a
  fabrication risk; simply not relevant enough to cite.
- **Yang, Mejias & Bruggemann, "A 3D collision avoidance strategy for UAVs in a
  non-cooperative environment", JIRS, 2013.** Exists (Springer landing page and
  QUT ePrints record seen), but volume/pages were reported only by a search
  summary and not confirmed against Crossref, and the content is a
  single-intruder switching controller on relative bearing and elevation for
  fixed-wing aircraft. Excluded rather than entered with unconfirmed fields.
- **The primary text of `tan2020three`.** The Crossref record (authors, title,
  journal, volume, issue, pages, year, DOI) is verified, so the `.bib` entry
  stands. The *content* is not: Springer redirects to an auth endpoint, ProQuest
  serves metadata only, and Semantic Scholar has no abstract for the DOI. Its
  paragraph above is explicitly flagged as the thesis's paraphrase. This is the
  single most important outstanding item in this review.
- **Whether `douthwaite2019velocity`'s comparison is 3-D.** The abstract was
  retrieved and verified (VO/RVO/HRVO/ORCA, 1000-cycle Monte Carlo, scaling in
  agent population) but says nothing about dimensionality; an earlier draft of
  this file asserted 3-D on no evidence and the claim has been removed.
- **The multiple-obstacle handling of `choi2017velocity`.** The bibliographic
  record is confirmed via Crossref and the abstract via search, so the entry
  stands; but `mdpi.com` returned HTTP 403 on two attempts, so whether it
  handles several simultaneous obstacles, and how, is **not** confirmed. The
  sentence above says only what was verified.
- **`shiller2010nonlinear` — no DOI, pages or proceedings identifier.** It is a
  workshop paper; the PDF was retrieved and read from Fraichard's ICRA-2010
  workshop page and the HAL record confirms the venue, so those fields are
  simply omitted from the entry rather than guessed.
- **`large2002towards` — publication year not populated in Crossref.** The
  Crossref record has no `issued` date. The year 2002 is taken from the venue
  (IROS 2002, Lausanne), confirmed independently; volume and pages are from the
  Crossref record.
- **The thesis's `[46]` (MAVSDK Python API docs) and `[1]` (Amazon drone-hive
  patent)** were not carried over — the first is a moving web target with an
  access date and no stable identifier, the second is irrelevant to this paper.
- **Alonso-Mora et al., "Optimal reciprocal collision avoidance for multiple
  non-holonomic robots" (DARS 2010)** was considered for the non-holonomic
  branch of ORCA and dropped for scope, not for any verification failure; it was
  not looked up, so no claim is made about it.
