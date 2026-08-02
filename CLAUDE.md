# CLAUDE.md — I-3DVO

Working rules for this repo. Subject: **improving Anthony Maalouly's MSc thesis**,
*Geometric and Learning-based Collision Avoidance for Quadrotors* (McGill, Mechanical
Engineering, submitted 2021-12-15; PDF compiled 2022-03-30). Supervisors: Inna Sharf,
Iraj Mantegh. Chapter 2 was published as ICUAS 2021 [44].

## Session handoff

- **Read `SPIKE_LOG.md` first.** It is the handoff document — one file, not two.
- End every working session by updating `## Status` + `## Next` and appending a
  `## Session YYYY-MM-DD` block (Did / Why / Verified / Next).
- Write what was *verified* and how, separately from what was *done*. "Boots clean" and
  "I read the code" are not verification.

## The validation gate (the most important rule here)

**No reproduced baseline → no "improvement" claim.** The thesis reports specific numbers;
any change that claims to beat them must be measured against a baseline *you regenerated
on this machine*, under the config in `## Reproduction config` below — not against the
numbers quoted in the PDF. Comparing a new result to a printed table is how a regression
gets published as an improvement.

Corollary: the first substantive task in any code direction is re-running the original and
matching Table 2.2 / Table 3.4 / the RL ratios. Until that passes, everything is notes.

## Where the original work lives

The thesis artifacts are **all still on this box**, outside this repo. This is a
port-and-extend, not a rewrite from scratch.

| Chapter | What | Location |
|---|---|---|
| 2 — Matlab sim | `velocity_obstacle.m`, `quadrotor.m`, `main.m`, `initialization_MC.m`, `initialization_single.m`, `collision_checker.m`, `PIDFunc.m`, `ode4.m`, `plotVO.m`, `MC_dynamic_plotter.m`, `find_fails.m` | `../TonySimulinkCode/` |
| 3 — flight tests | `main_virtual_intruder2.py` (MAVSDK offboard + **hand-written inline I-3DVO**: `velocity_obstacle()`, `calculate_velocity_obstacle()`, `compute_elevation_and_azimuth()`, rotation helpers), startup shells for SITL/HITL | `../TonySimulinkCode/Linux_Testing/src/`, `.../*.sh` |
| 3 — raw flight data | `Flight Test August 5 / 12 / 17`, dirs named `InitPos[...] <timestamp>`, some suffixed `fail` | `../TonySimulinkCode/Linux_Testing/Flight Test Results/` |
| 4 — RL | modified `VelocityAviary.py`, `examples/velocityTony.py`, `velocityTonyRLLib.py`, trained weights `DQN.zip` / `PPO*.zip`, tensorboard logs, `Data for thesis/` (incl. `test_case_133`) | `../gym-pybullet-drones2/` |

Traps in that inventory, both verified by reading the files:

- `Linux_Testing/src/velocity_obstacle.py` is a **SMOP 0.41 machine translation** of the
  Matlab (`from libsmop import *`, Matlab 1-indexing via `arange(1,3)`). It is *not* the
  code that flew. The flown implementation is the hand-written one inlined in
  `main_virtual_intruder2.py`. Do not treat the SMOP file as the reference.
- `../MAVSDK-Python/` is a plain upstream clone with no thesis code in it.

## Ground-truth facts from the thesis

Recorded so no future session re-derives or misremembers them. Section/equation numbers
refer to the PDF.

### The three I-3DVO contributions (§2.2, §5.1)

1. **Optimal safe plane selection** — pick the plane whose conic section is closest to a
   circle (`n_o ∥ d_vo`), instead of checking all twelve candidates. `φ_safe1 = arctan(cot θ_oi sin ψ_oi)`
   (Eq 2.24), `φ_safe2 = π + that` (Eq 2.25). **Both** solutions must be tested against
   Condition (2.7); the section is hyperbolic *iff both* violate it. Getting this wrong
   mislabels the conic.
2. **Speed increase** — under short sensing, gain `k` on `‖v_o‖` (init 1, step +1) until
   the discriminant `Δ > 0` (Eq 2.30), because pure turning has no solution. **But the
   trigger is not short sensing on its own** — see "Contribution 2 never fires where
   Table 2.2's short-sensing result is made" below, measured.
3. **Dynamics heuristic** — `ε = (π/2 + arctan(y_esc/x_esc)) / 2` (Eq 2.32): overturn to
   absorb the transient. Escape point restricted to upward, positive-`x^φ` directions
   (quadrotors can't thrust down near hover).

### Two corrections to Jenie [27] (§2.1.3)

The thesis fixes two errors in the source paper. **Any reimplementation that drops these
silently disagrees with the thesis and with the flight data:**

- Eq (2.13): a **negative sign** was missing in front of the fraction.
- Eq (2.14): second term corrected from `cos φ sin ψ_oi` → `cos φ sin θ_oi`.

### Headline results

Table 2.2 — collisions out of `n_mc = 500` per cell:

| `d_sens` (m) | 3DVO-Kin-Own | 3DVO-Dyn-Own | I-3DVO-Dyn-Own |
|---|---|---|---|
| 10, 8, 6 | 0 | 0 | 0 |
| 4 | 0 | 250 | 0 |
| 3 | 0 | 343 | 0 |
| 2 | 10 | 500 | 9 |

**Regenerated on this machine** (2026-07-27, re-run identically 2026-07-31,
`n_mc = 500`, seed 20260727): `results/table_2_2.json`; full analysis in
`results/chapter2/README.md`. **14 of 18 cells agree** on a two-proportion test with
Bonferroni across the eighteen — the thesis's counts are `n = 500` draws too, and the
earlier "12 of 18 within a Wilson interval" put the uncertainty on the measured side
only. (Uncorrected at α = 0.05 it is 12/18; the two cells that flip are 3DVO-Dyn@6 m,
p = 0.045, and 3DVO-Kin@2 m, p = 0.0066.) 250 at `d_sens = 4` m comes out at **245**.
**No configuration in the Table 2.1 family reproduces all eighteen** — see
`results/chapter2/CRITERION.md` for the rule, fixed before the sweep. Quote the
regenerated numbers as measured and these as the thesis's — never blur the two.

Flight tests (Table 3.4): **27 flights, 23 unique, 25 pass / 2 fail** (16a, 23c).
Avoidance computation ≈ **0.1 ms** on an i7-9700K.

**Audited against the raw logs 2026-07-31** (`results/flight_figures/`), for the
16 test cases the Aug-17 traces cover (8–23; 1–7 are Aug 12 and have only
`.ulg`). Table 3.4's `Exp d_min` reproduces on **18 of 19 rows to ≤ 0.05 m**,
the two sub-`r_pz` cases are exactly 16a and 23c, §3.3.3's −0.4 / 0.14 m VO
centroid offsets reproduce as −0.397 / +0.144, and the Gazebo IRIS runs are
confirmed to be the `Sim d_min` column. Three errata found, none changing a
result: §3.3.3 transposes `φ` between 16a and 16b (logs: 0.902 / 0.367); row 14
prints `x_i` z as +9 where the flight flew −9 (the *simulation* flew +9, so the
row prints the sim's geometry for both columns); and `[12 6 7]` at 11:37:26 is
an engaged, `pass`-annotated flight with **no row in Table 3.4**.

RL (Ch 4), DQN via SB3, 4 fully-connected hidden layers × 256, 5M steps, 5 h wall clock:

| Agent | Intruder | Resolved collisions | Goal attainment |
|---|---|---|---|
| #1 | constrained to `z = 6 m` | 83.8% (80 collisions / 494 cases), mean min clearance 1.44 m | 72.9% (87.0% excluding collision cases) |
| #2 | `z_i ~ U(1,15)` | 89.6% (40 / 384) , mean min clearance 3.47 m | **0%** — 344 timeouts, mean final distance to goal 1.79 m |

### Reproduction config

Ch 2 Matlab: RK4 `ode4`, timestep **0.005 s**, total **15 s**, thrust saturation **30 N**,
mass **1 kg**, principal inertias **(2, 2, 4) kg·m²** (Spiri), `n_vert = 100`, `r_pz = 1 m`,
`k` step 1. Ownship starts `[-10,0,0]` m at `[1,0,0]` m/s; intruder `x_i ∈ [10,13]`,
`y_i, z_i ∈ [-8,8]`, velocity set to reach the origin in 10 s. Controller gains: Table 2.1
— **but see D15**: `main.m` actually used ±3 m/s velocity-loop saturation for I-3DVO and
±10 for 3DVO, not the ±10 Table 2.1 prints for both, and the difference is large.

Ch 3 flight: PX4 **1.12.0-stable** on mRo PixRacer R15, Raspberry Pi 2 Model B companion
(Ubuntu 18.04, Python 3.6, NumPy 1.19.5, **MAVSDK-Python 0.19.0**), EKF2, PX4 default
velocity controller and gains. `d_sens ∈ {15,10,9,8,7,6,5,4,3}` m. Tests 1–18: `t_reach`
10 s, `t_scenario` 12 s, velocity tolerance 0.04 m/s. Tests 19–23: 5 s / 7 s / 0.25 m/s.

Ch 4 RL: DQN hyperparameters are SB3 defaults **except exploration fraction = 0.4**
(default 0.1). LR 1e-4, buffer 1e6, learning starts 50k, batch 32, τ = 1, γ = 0.99.
Ownship `[-10,0,6]` → goal `[9,0,6]`, speed fixed 0.5 m/s; intruder `x_i ~ U(8,15)`,
`y_i ~ U(-9,9)`, reaches `[0,0,6]` in 20 s. Reward Eq (4.5), goal bonus 10, **no collision
penalty** (following [36]: `b_col` raises training variance).

### Known defects the thesis itself admits

These are the highest-value improvement targets because the author already diagnosed them.
Beyond the eight items in §5.2:

- **Eq (4.4) throttles the action space.** The 0.01 m/s convergence gate means a commanded
  3° turn is effectively **1.15°**. The RL agent is far less agile than its action table suggests.
- **No periodic checkpointing.** Both agents were taken at 5M steps; the *best* agent was at
  2.5M (agent #1) / 3.5M (agent #2) and is unrecoverable. Agent #1 also shows
  catastrophic forgetting from 2.5M→4M.
- **Agent #2 always veers left** regardless of geometry → training geometries were too easy.
  Its 0% goal attainment is the single worst number in the thesis.
- **Upward-only escape selection caused failure 16a**, and §3.3.4 says allowing downward
  turns might have resolved 23c. This restriction is load-bearing and untested against
  its alternative.
- **The heuristic's floor is 45°** (Eq 2.32 averages with π/2), while the RL agent resolved
  the same class of conflict with 23°. §4.3.2 flags I-3DVO as possibly over-conservative.
  Near π/2 (case 23c) the heuristic has no headroom left and does nothing.
- **16a's diagnosed cause:** wind drift moved the encounter off the designed collision
  point, breaking VO symmetry (centroid offset −0.4 m off `y^φ = 0` vs 0.14 m in the
  passing 16b) so no adequate turn angle remained.
- **23c fails in simulation too** → genuinely unavoidable geometry. [27] derives a minimum
  turn-rate criterion for fixed-wing; no quadrotor equivalent exists. Explicitly left as
  future work.
- **Perfect intruder state is assumed throughout.** PX4 position estimate drifted up to
  1 m in flight, against a 3 m sensing distance in 23c.

## Reading the thesis

Two routes, and you need both:

- **Text / fast search** — extract once per session:
  ```bash
  pdftotext -layout anthony_maalouly_thesis.pdf /tmp/thesis.txt   # 104 pages → ~3600 lines
  ```
  Line landmarks: Ch 1 ≈ 300, Ch 2 ≈ 700, Ch 3 ≈ 1620, Ch 4 ≈ 2320, Ch 5 ≈ 3240,
  Bibliography ≈ 3360.
- **Figures** — `pdftotext` discards every figure, and here the figures carry diagnostic
  content the text only summarizes. Use `Read` with the `pages` parameter (max 20 pages per
  call) to see them. Figures worth actually looking at: **3.11** (the −0.4 m vs 0.14 m VO
  centroid offset that explains why 16a failed and 16b passed), **3.14** (23c's turn angle
  already at π/2), **4.4d / 4.8d** (trajectories — where agent #2's always-veer-left
  behavior is visible), **4.2 / 4.6** (training curves, incl. agent #1's catastrophic
  forgetting from 2.5M→4M).

## Known inconsistencies in the thesis itself

- **Agent #1's test-case count contradicts itself.** §4.3.2 states 494 test cases (80
  collisions → 83.8%); §4.4.2 refers back to it as "(384 vs 490)". 494 is used throughout
  this file since it's the number the arithmetic works against. Worth resolving from the
  raw data in `../gym-pybullet-drones2/Data for thesis/` before any revision reprints it.
- **There is an undocumented flight day.** `Flight Test Results/` on disk holds
  **August 5**, 12 and 17, but §3.3.1 reports only Aug 12 (exp 1–7) and Aug 17 (exp 8–23).
  Whether Aug 5 is shakedown flying or dropped data is unknown and unexamined.
- **§2.1.2's plane normal contradicts Eq (2.12).** The text prints
  `n_o = [0, sin φ, cos φ]`; Eq (2.12)'s `C_pφ` has third row `[0, −sin φ, cos φ]`, and the
  plane is `z^φ = 0`, so the normal *is* that third row. The code follows Eq (2.12)
  (`i3dvo.plane_normal`), which is the self-consistent choice — `Rx(φ)` is used to enter
  plane coordinates everywhere. Verified 2026-07-28 against the PDF text.
- **§2.1.1 states the elevation/azimuth direction backwards.** It calls `θ_oi`, `ψ_oi` the
  angles "from the intruder to the ownship", but the same paragraph defines `d_oi` as
  pointing ownship→intruder and Eq (2.4) is built on that. The code computes
  ownship→intruder. The prose is the outlier, not the code.

Neither of these changes any number; both are places where a reimplementation that
"follows the text" would diverge from the thesis's own equations. Recorded so no future
session re-derives them.

## Divergences: flown code vs. thesis text

The port in `i3dvo/` reproduces **what flew**, because that is what the 25/27
flight-test results validate. Where the flown code disagrees with the thesis,
the flown behaviour wins and the disagreement is tagged `Dn` in the source. Do
not "tidy" any of these without deciding, explicitly, that you want different
numbers.

| ID | Divergence |
|---|---|
| D1 | The law runs entirely in the **NED inertial frame**. The flown code computed body-frame states and then never used them (`vr_i = vr_b`, transpose commented out); §2.1.2 describes `d_vo` in the body frame. Highest-risk item. |
| D2 | A smallest-turn selector was computed and then unconditionally overwritten by `turn_angle = turn_lower` (always climb). §3.3.1 documents the upward-only choice; §3.3.4 blames it for the 23c failure. The selector was dead code and is not reproduced. |
| D3 | `optimal_plane` takes **one** root of Eq (2.24)/(2.25) folded into `[0, pi)`. The thesis says both roots must be tested against Condition (2.7). |
| D4 | The hyperbola test is a **band** around `pi/2` (`abs(pi/2 - delta) <= alpha_vo`), not the negation of Eq (2.7)'s half-space. |
| D5 | A **PLANE** branch handles the apex-on-plane / V-shape case that §2.1.2 drops from consideration. |
| D6 | The intruder-velocity **buffer** step is absent from the thesis and Table 3.2, and the Matlab header lists it as an unimplemented TODO. See the reproduction note below — its constant is the single biggest unknown in the port. It is also **dimensionally inhomogeneous**: `D_vo = c.D_vo + (v_int − v_buffered)` adds a velocity to a length, so the law is *not* scale-free — scaling all lengths by `L` and all speeds by `S` leaves the answer a function of `L/S`. Measured 2026-08-01: one geometry gives 66.57° / 66.93° / 67.21° of turn at `L/S` = 1 / 2 / ≥4. Small, but it means "the same encounter, bigger and faster" is not the same encounter. |
| D7 | Imminence compares `abs(cos)` against `abs(cos(alpha_vo))`, so it also fires when the relative velocity points *away* from the intruder. Eq (2.5) is signed. |
| D8 | `elevation_azimuth` uses plain `arctan`, losing the quadrant when `delta_x < 0` and dividing by zero at `delta_x == 0`. |
| D8b | The first turn-angle pass uses `arctan2`; the speed-up retries use plain `arctan`. Inconsistent within one function. |
| D9 | `D_vo`'s z-component is `-sin(theta)` where Eq (2.4) prints `+sin(theta)`, paired with a negated `delta_z`. The two cancel — verify the composition, never one half. |
| D10 | The speed-up gain loop had **no iteration cap**. The port adds `Params.max_gain` (default 50). |
| D11 | `VelocityAviary._computeDone` has a fifth termination criterion (`>40 m` from goal, "outside the domain") absent from §4.2.5's list of four. |
| D12 | `optimal_plane` divides by `sin(theta)`, so a **perfectly level encounter is singular** — numpy silently returns `±pi/2`, collapsing the "optimal" plane to a fixed vertical plane regardless of azimuth. Level encounters are the common urban case. Not mentioned in the thesis. |
| D14 | **Fixed, not reproduced.** The speed-up loop can leave a turn angle `NaN`: if the discriminant is negative for only *one* bounding line, that line's `sqrt` yields `NaN`, and the loop's own guard cannot catch it because every comparison against `NaN` is False. The original returned an **all-`NaN` velocity with `engaged=True`** — and the flight layer would have commanded it. Reachable in the hyperbolic (short-sensing) branch, ~1 in 4000 random short-range encounters. The port degrades safely: `engaged=False`, hold the previous target, `Solution.degenerate=True`. |
| D13 | §4.2.3 states Eq (4.4) as a **0.01 m/s** gate on `‖v_targ − v_curr‖` before the agent may act again. The code that trained both agents gated on the **angle** between current and target velocity, converted to **degrees**, at the same numeric 0.01 — a ~175× tighter and dimensionally different condition. The m/s form is present but commented out. This is the gate behind the "effective turn is 1.15° not 3°" note, so it bears directly on the agent's agility. |
| D15 | `main.m` gives the I-3DVO Monte-Carlo runs velocity-loop saturation limits of **±3 m/s** and the 3DVO runs **±10 m/s**, while Table 2.1 prints ±10 for both. The two dynamic columns of Table 2.2 therefore differ by more than the avoidance algorithm. **Measured at `n = 500` (2026-07-31), and it is an order of magnitude larger than the difference between the algorithms:** ±3 is *better*, not worse — at `d_sens = 4` m I-3DVO collides **11/500 with ±3 against 140/500 with ±10**, and at 3 m **70 against 370** — because clamping the outer loop damps the attitude command. Any revision quoting Table 2.1 as the configuration for Table 2.2 is quoting the wrong number. |

## The Chapter 2 law is a different implementation from the flown one

`sim/velocity_obstacle.py` is the Matlab (Chapter 2) member of the family;
`i3dvo/avoidance.py` is the flown one. They share the cone, the buffer, the
conic sampling, the ellipse turn search and the discriminant — imported, not
copied — and diverge in nine places tagged `Mn` in that module's docstring.
The flight path stays unconditioned so its 47-run bit-exact reproduction cannot
rot; do **not** merge the two behind flags.

Two of the nine are places where the **archived Matlab cannot be what produced
the published numbers**, established quantitatively, not by preference:

- **M7 — no elliptical-plane filter.** §2.1.2 says the 3DVO baseline retains
  only elliptical candidates (hyperbolic ones were added in §2.4.1 purely as a
  short-sensing fallback). The archived `twelve_planes` maximises over all
  twelve. Unfiltered, a plane that nearly contains the cone axis cuts a V of
  half-angle `alpha_vo` and escapes with an ~8° turn, so it always wins — giving
  turn angles ~0.9 rad from the optimal plane's where §2.4.2 requires ~0.1, and
  collisions at `d_sens = 10` m where Table 2.2 requires zero.
- **M4 — the heuristic is skipped on the hyperbolic first pass.** Eq (2.32) and
  Algorithm 1 apply it in both branches. The archived first pass emits 5–45°
  turns, below Eq (2.32)'s own 45° floor (the floor §4.3.2 cites when calling
  I-3DVO over-conservative), and collides 8/30 at `d_sens = 4` m against 0/500.

This is the same pattern already established for the flight code's buffer
constant: the archived script is *near* what produced the published results,
not identical to it. Follow the thesis text where they disagree, and say so.

## The re-plan gate is the largest single lever in Chapter 2

`ode4.m` consults the avoidance law only when `‖v − v_target‖ < 1e-5`. Measured
here: the dynamic ownship's velocity error decays with a ~1 s time constant and
**never re-crosses 1e-5 inside the 15 s run**, so each dynamic Monte-Carlo run
commands exactly *one* escape velocity and never corrects as the geometry
evolves. The kinematic ownship, snapped onto its target every step, re-plans
continuously — which is a second, undocumented difference between the Kin and
Dyn columns, on top of the dynamics.

This is the Chapter 2 ancestor of Eq (4.4)'s gate in the RL chapter (D13), and
it has the same character: a convergence threshold doing far more than it looks.
`sim.simulate(..., replan_gate=np.inf)` re-plans every step; the effect is large
and it does **not** simply improve the table. **Measured at `n = 500`
(2026-07-31, `results/chapter2/`): the two columns want opposite settings.** The
3DVO-Dyn baseline reproduces under the 1e-5 gate (245 against 250 printed at
`d_sens = 4` m) and collapses to 53/500 if the gate is opened; the I-3DVO column
is the reverse, 11/500 → 2/500 at 4 m and 70 → 1 at 3 m. So opening the gate
takes the whole table from 14/18 cells agreeing to 12/18, while a per-column
gate would give 16/18 — a fit, but attested *in kind* by D15. The 1e-5 gate of
`ode4.m` is the default because it is what the source says and it reproduces the
baseline column well.

## Contribution 2 never fires where Table 2.2's short-sensing result is made

Measured 2026-08-01, `sim/experiment_speed_gain.py`, 500 encounters per cell on
the seeds `results/table_2_2.json` used; full write-up in
`results/chapter2/SPEED_GAIN.md`.

**Eq (2.30)'s speed increase fires in 0 of 2000 I-3DVO runs at `d_sens ≥ 3` m**,
which includes both cells the thesis's short-sensing claim rests on (`d_sens =
4` and `3` m, 0 collisions against the baseline's 250 and 343). It fires in
204/500 at `d_sens = 2` m — the one I-3DVO cell shown here to be unreachable.
So in this reproduction the improvement is carried by contributions 1 and 3;
contribution 2 is a correct fallback that the encounter population barely
reaches. The counts reproduce `table_2_2.json`'s own `gain_runs` field exactly
(17 / 204 / 96), because a dynamic run commands exactly one escape velocity.

**The gain is not a function of `d_sens`.** `k` grows while `|v_own|` is less
than the distance from the origin of velocity space to the bounding line, so it
trades `rpz/d_oi` (i.e. `α_vo`) against the speed ratio `|v_int|/|v_own|`:
ratio 2.8 is needed at `rpz/d_oi = 0.25`, 1.5 at 0.50, and **at equal speeds
nothing fires until `rpz/d_oi ≳ 0.65`**. Section 2.4's encounters top out at
1.73× the ownship's speed, which is why the whole table is quiet above 2 m.

Two corollaries worth not re-deriving:

- **Contribution 1 suppresses the conditions for contribution 2.** `k` can only
  grow on a non-elliptical section, and the optimal plane is chosen to cut the
  most circular one available: at `d_sens = 3` m the twelve-plane baseline needs
  the gain 17 times and the optimal plane 0 times.
- **What actually changes with short sensing is the conic**: hyperbolic sections
  go from 5 % of encounters at 10 m to 100 % at 2 m.

`aas/predict.py` flies a candidate AAS encounter offline (real `AvoidanceBridge`,
1 Hz tracks, PX4 as a first-order lag calibrated off the `baseline` run's CSV:
`τ = 0.30 s` after `0.10 s` of dead time — about 3× faster than Chapter 2's
cascade). It reproduces both 2026-08-01 flights to the right branch, 2° of turn
and 0.5 m of miss. Its verdict: **no `d_sens` fires the gain at Chapter 3's
parameters** (`rpz = 1` m, both aircraft at 2 m/s). A staging that does, and is
predicted to score: ownship 1 m/s, intruder 2 m/s, `rpz = 3` m, `d_sens = 10` m,
0.8 m split → hyperbola, `k = 2`, 61° turn, 0.80 m counterfactual, 5.04 m flown.
**Predictions are staging, never results** — only a flight can be scored.

Also from the predictor, and it corrects a staging note elsewhere in this file:
the **"0–8° hyperbola / ≥11° ellipse" bearing rule is specific to `α_vo ≈ 5.7°`**
(`rpz = 1` m at 10 m). At `rpz = 3` m a 22.4° bearing still cuts a hyperbola —
the branch scales with the cone, not with degrees.

## Reproducing the flight logs: the buffer constant

The August 2021 logs record `[turn_upper, turn_lower, phi]` and the 400-point VO
curve per run. The port reproduces **18 of 34 runs bit-exactly (1e-9)** — all
three scalars and all 400 curve samples. The 16 that do not reproduce are
precisely the runs the campaign annotated "no trigger", "did not engage", "no
data" or "weird".

**But the buffer rate that reproduces them is not the one in any surviving
script.** Every archived version of `main_virtual_intruder{,2}.py` and `main.py`
sets `self.w = 2`, `self.delta_t = 0.1`. Reproduction requires:

- `w = 1` for **13** of the Aug 17 flights,
- `w = 2` for **5** of them,
- `w = 2` for **all 29** reproducible Gazebo SITL runs.

This was established by least-squares inverting the ellipse formula for the
intruder velocity that produced a logged curve (residual 3e-15) and recovering
`w*delta_t = 0.1`. So the source in `../TonySimulinkCode/` is **not** the exact
code that produced the flight results — it was edited after the campaign (git
confirms: commit `4b6f145`, 2021-08-18, changed a `1.3*` turn gain and the
velocity tolerance 0.04 -> 0.25, one day after the Aug 17 flights). Treat the
archived scripts as *near*, not identical, to what flew.

The split tracks the calendar, which is the likeliest reading: the flights were
17 Aug, the script was edited 18 Aug (`4b6f145`), and the Gazebo runs are dated
31 Aug - 3 Sep and match the edited source. So `w` was very probably changed from
1 to 2 immediately after the campaign, and **the thesis's flight results were
produced with a buffer constant that no longer exists in any file.**

Consequence for any revision: `Params.buffer_rate` is a real free parameter that
changes the answer and is undocumented in the thesis.
`tests/golden_manifest.json` records which rate each run needs.

**Untested by recorded data:** all 47 reproducible runs cut an **ellipse**. The
HYPERBOLA and PLANE branches — the entire short-sensing contribution, which is
the thesis's headline result — have **no golden coverage at all**. They are
covered instead by constructed short-range geometry in
`tests/test_short_sensing.py`, which asserts they terminate and stay finite;
that is what found D14. Numerical agreement with the thesis for those branches
still depends on the `sim/` port (Table 2.2).

## The simulator: aerial-autonomy-stack

There is no simulator in the thesis artifacts, so Jacopo Panerati's
**aerial-autonomy-stack** (PX4/ArduPilot SITL + Gazebo + ROS 2; ICUAS 2026,
co-authored by **Iraj Mantegh**) is pinned as a submodule at
`third_party/aerial-autonomy-stack`. `aas/` is the ROS-free decision layer,
`ros2/` the node. Full rationale in `ros2/README.md`.

**AAS is never patched.** The hook is the `controller_name` string: a name AAS
does not have in `controller_map_` sends `px4_offboard.cpp:181-190` down its
failsafe branch, so it publishes nothing, while `dds_topics.yaml:112,130` leave
`/fmu/in/offboard_control_mode` and `/fmu/in/trajectory_setpoint` open to any
DDS participant. Do not "simplify" this by forking AAS or porting the law to
C++ — that would recreate the multiple-drifting-copies problem `i3dvo/` exists
to solve.

**Flown 2026-07-31** (`results/aas/README.md`): three encounters, two resolving
a protected-zone breach (0.57 / 0.66 m unavoided) to 4.16 / 4.25 m on the
ellipse branch, speed preserved at `k=1`, escape upward. Not a reproduction of
any thesis number. Three defects found by flying it, all of which produce a
*silent non-event* rather than an error, and all recorded in `SPIKE_LOG.md`:
a laterally-offset straight pass never engages the law at all; pure velocity
control drifts ~0.09 m/s in altitude against a 0.3-1.0 m elevation band; and
the re-plan gate's 0.25 m/s tolerance is the same size as PX4's vz estimate
bias, so on one run the law never executed. That last is the **third**
convergence gate in this thesis to dominate the result, after `ode4.m`'s 1e-5
and Eq (4.4)/D13 — see "The re-plan gate is the largest single lever" above.

### The SITL runs are scripted, and scored against a criterion fixed first

`ros2/sitl_encounter.py` flies one scenario end to end with nothing done by
hand; `results/aas/SITL_CRITERION.md` was committed **before the harness
existed**, and `aas/criterion.py` applies it mechanically to
`ros2/measure_encounter.py`'s measurement plus `aas/decisions.py`'s parse of the
node's own log. Same precedent as `results/chapter2/CRITERION.md`. Four
outcomes: VOID (the fixture staged nothing testable), FAIL, PASS, and RECORDED
(a scenario whose prediction has no good side). Runs live in
`results/aas/sitl/`; VOIDs are kept in `sitl/superseded/`, never deleted.

**Flown 2026-08-01** (`results/aas/sitl/README.md`), three scenarios:

| scenario | outcome | bearing | conic | turn | k | flown | unavoided |
|---|---|---|---|---|---|---|---|
| `baseline` | PASS | 37.4° | ellipse | 53.2° | 1 | 4.531 m | 0.774 m |
| `hyperbola` | PASS — *1 flight, repeat VOIDed* | 0.4° | **hyperbola** | 54.0° | 1 | 3.334 m | 0.401 m |
| `gate_3axis` | VOID (V2) | 37.9° | ellipse | 47.7° | 1 | 4.732 m | 1.367 m |

Two results in that table matter beyond the runs themselves:

- **The hyperbolic branch has now been flown.** It had *no* coverage anywhere —
  all 47 golden logs cut an ellipse, the 2021 campaign never flew the geometry,
  and `tests/test_short_sensing.py` only asserts termination and finiteness. On
  a 0.4° head-on the law selects it, turns 54.0° and resolves a 0.401 m breach
  to 3.334 m. **Its escape is a lateral turn, not a climb**: `v_target` down-
  component **−0.007 m/s** against the ellipse branch's −1.58 — and that part
  replicates, a repeat run commanded −0.026. And **`k = 1`** — the encounter
  reaches the branch through its *approach bearing*, not through short sensing,
  so Eq (2.30)'s speed increase still has no flown coverage.
  **The hyperbolic selection itself has been seen once.** The repeat VOIDed:
  the intruder settled 1.6 m *above* (elevation +9.16°), so it was not a
  collision course and it cut an ellipse. Say "once" when writing this up.
- **The faithful three-axis re-plan gate does not block the law; it destroys
  the geometry.** `## Next` item 2, answered. The predicted vz estimate bias did
  not reappear (gate error 0.015 m/s, the law engaged), but pure velocity
  control on z drifted the ownship **+0.555 m in 5 s** against `baseline`'s
  +0.025, opening the elevation from −3.56° to −8.31° and the counterfactual
  past `rpz`. The altitude hold is worth keeping — for a different reason than
  the earlier session gave.

Four things about running AAS unattended, all measured 2026-08-01 and all of
which produce a *silent non-event* rather than an error:

- **AAS cannot arm headless.** `ground.yml.erb:71` skips QGroundControl when
  `HEADLESS=true`; PX4 then reports `Preflight Fail: No connection to the GCS`
  indefinitely, `pre_flight_checks_pass` never goes true, every takeoff goal is
  rejected by `px4_interface.cpp:takeoff_handle_goal`, and the mission node gives
  up after two rejections. This is the **fourth** gate-shaped silent non-event
  on this thesis's paths.
- **The encounter's vertical geometry is inside PX4's altitude-hold
  repeatability.** The usable band is ~0.35–1.0 m of vertical separation (above
  D12's 2° guard at 10 m, below `rpz`), and the two vehicles settle within about
  a metre of their commanded altitudes *independently* — one run put the
  intruder 0.99 m high and inverted the 0.5 m split, so the ownship's
  upward-only escape climbed *toward* it. `i3dvo_intruder_run` now takes its
  altitude from the ownship's tracked altitude, not from a commanded one.
- **One aim from 60 m out is not enough on 1 Hz tracks**: the first automated
  encounter staged a 1.067 m counterfactual miss — a near miss, not a breach —
  and voided. The intruder is re-aimed once from half the range.
- **The overlay baked into the AAS images is stale.** `install_overlay.sh`
  writes the host tree only. `ros2/overlay_hash.py` is run inside each aircraft
  container and compared against the host; a mismatch voids the run.

Two further things the thesis results do **not** cover on this path:

- **D8 and D12 are live here.** AAS's normal case is level cruise (D12's
  singular `sin(theta)`) with tracks on arbitrary bearings (D8's lost quadrant).
  The 2021 campaign flew neither. `aas.scenario.regime_reason` detects and
  reports both and holds the previous target rather than turning. Do not fix
  D8/D12 in `i3dvo/` to make an AAS scenario work — that breaks the 47-run
  bit-exact reproduction. Design the encounter instead: intruder ahead, a few
  degrees of elevation offset, in the band between ~2 deg and the cone
  half-angle.
- **A collision course is not a near miss, and only the first is a conflict.**
  On a straight antiparallel pass the two simply miss and the law never fires;
  on a genuine collision course the conic is selected by the **approach
  bearing** (head-on → hyperbola, ≳11° → ellipse), and a converging encounter
  crosses from ellipse to hyperbola at ~6.7 m as `arcsin(rpz/d_oi)` widens the
  cone. `ros2/missions/` therefore stages a collision course, aimed from live
  telemetry by `i3dvo_intruder_run`.
- **`/tracks` is 1 Hz**, against the 20 Hz telemetry Chapter 3 ran on. Ownship
  state comes from `fmu/out/vehicle_local_position_v1` at 100 Hz; intruder
  tracks are dead-reckoned and clamped at 2 s. This is a real degradation of the
  sensing assumption.

## The multi-intruder extension (`multi/` + `paper/`)

Not a port. No thesis counterpart, validated only against `i3dvo` at `N = 1`.
Three facts a future session must not re-derive or accidentally reverse:

- **Jenie [27] already did multi-intruder avoidance** — 3D, non-cooperative,
  speed-preserving, minimum-turn, over a union of cones, on 25,000 Monte Carlo
  samples. The capability was **lost** in I-3DVO, as a side effect of its own
  first contribution (the closed-form optimal plane is defined for one
  intruder). `multi/` **restores** it. Verified 2026-08-01 against the full text
  of Jenie 2016, not a paraphrase. **Never write a first-of-its-kind claim here.**
- **The loss is between ONE plane and twelve, not between twelve and the
  sphere.** Measured 2026-08-01, `experiment_plane_family`, 400 samples per N:
  twelve planes cost **0/400** empty-where-the-sphere-succeeds at `N <= 8` and
  hundredths of a degree of extra turn — so the whole-sphere search buys very
  little. **I-3DVO's own single closed-form plane** (`planes.select_i3dvo`)
  costs **21/400 at `N = 4`, 50/400 at `N = 8`**, and a median **4 / 9 / 20°**
  extra turn at `N = 4 / 8 / 16`. Contribution 1 traded generality for one
  evaluation instead of twelve — defensible on the Pi 2 that flew it, and never
  described as a trade. The load-bearing contributions of `multi/` are
  elsewhere: re-planning, the margin, the speed ladder, the scenario results.
- **Read the plane table with its resolution in mind.** `policy.select` is a
  4096-point lattice (~1.8° spacing) refined along one great circle, so it can
  be beaten by a fraction of a degree by a finer single-circle search. Any
  difference at or below that is **not measurable**.
- **The upward-only escape (D2) costs less than the paper first asserted, and
  the speed ladder recovers it.** Measured 2026-08-01, `experiment_upward_only`:
  the restriction loses 0.26 % of otherwise-feasible encounters at `N = 1` and
  9.5 % at `N = 16`, median extra turn 0.0°. Combined with the ladder it is
  feasible 400/400 up to `N = 8`. The thesis's contributions 2 and 3 compose;
  §2.4 applies contribution 2 only in the short-sensing branch.
- **The re-planning claim is conditional on the traffic model.** Commit-once
  breaches **79 %** of converging two-intruder encounters and **23.5 %** of
  neutral-mission ones (six families, 1200 encounters, 2026-08-01). Both are
  measured; neither replaces the other. What survives both: commit-once is safe
  at `N = 1` and unsafe at every `N > 1` measured.

**The margin and the re-planning rate are COMPLEMENTS, not substitutes, and the
repo previously had this attribution wrong.** Measured 2026-08-02,
`multi/dynamic_stream.py` + `experiment_margin_rate`, `n = 80`, rigid-body
ownship in converging traffic (`results/multi/MARGIN_RATE.md`). At the sparse
density, where nothing saturates: **re-planning alone 36/80 collisions, a
`margin = 0.5` alone 80/80, both together 0/80.** Re-planning alone helps and is
not enough; a margin alone does not help at all. `experiment_dynamic_ownship`'s
0 collisions in 480 were being read as "re-planning absorbs the vehicle's lag" —
it runs at the default `margin = 0.5`, so the margin was doing the work. Do not
restore that reading.

**A manoeuvre-scaled margin `μ = τ‖Δv‖` is measured to be decoration, twice.**
At `N = 1` on Chapter 2's population (`results/chapter2/LAG_MARGIN.md`) the
discriminating cell is flat at zero in every arm, `const 0.75 m` matches or
beats the best lag arm everywhere, and at `d_sens = 4 m` seven of the eight
margin arms are worse than no margin (the eighth ties) — because inflating `rpz` widens `α_vo`, pushes the conic
hyperbolic and hands the encounter to Eq (2.30) (0 gain firings at 3 m baseline
against 113 at `τ = 0.50`). At `N > 1`, `const 0.50 m` matches or beats
`scaled τ = 0.43` at every decision rate. `sim/lag_margin.py` and the `lag_tau`
plumbing are kept, default 0 and bit-identical when unasked; they are a measured
negative, not a pending improvement.

**The sampled search is essentially optimal, so search is a closed question.**
Measured 2026-08-02, `multi/exact.py` + `experiment_exact`
(`results/multi/EXACT.md`). An exact-in-azimuth solver — cone boundary is a real
quartic in `tan(φ/2)`, 0 disagreements with dense sampling in 400,000 samples —
beats the shipped 4096-point lattice by **0.02–0.08° of median turn** at
`N = 1…32`, and is **9.2–24.7× slower**. A 65536-point lattice never beats the
exact solver. The lattice also never wrongly reports the feasible set empty (0
in 900 encounters). Together with the plane-family results, search **breadth**
and search **exactness** are both measured not to matter. Do not re-open this as
an algorithms contribution.

**The planning margin must exceed the position error.** Measured 2026-08-01,
`experiment_sensing_noise`: at the 1 m drift the thesis reports in flight, the
default `margin = 0.5` collides in 6/200 encounters; `margin = 1.0` collides in
0. Do not lower the default without re-running it.

**The extension costs 5–40x the thesis's 0.1 ms** (`experiment_cost`:
0.55 ms/decision at `N = 1`, 3.95 at `N = 32`, this desktop). A 4096-point sweep
against a closed form. That is the price of the generality and the paper says so.

**Re-planning substitutes for search breadth.** Measured 2026-08-01,
`experiment_plane_family_dynamic`: flown on converging traffic at `N = 4, 8, 16`,
the sphere, twelve planes and I-3DVO's single plane are **indistinguishable** —
0 collisions in 100 runs each, 5th-percentile miss exactly 1.50 m in all nine
rows. A search set that fails in 50/400 *static* geometries never fails inside a
re-planning encounter. Do not re-open the search-set question without saying
which of static and dynamic is meant. (First run used `sample_encounter` and all
three tied — uninformative, since §5 shows that construction is flat in `N`.
Use `stream`.)

**Short range alone does not break the policy; short range with DENSE traffic
does.** Measured 2026-08-01, the density control in `experiment_ladder_closed_loop`:
at `d_sens = 3.5 m` with the construction fixed, collisions are 0/80 at `N = 4`,
0/80 at 16, 2/80 at 48 and 22/80 at 96. Do not read the ladder's close-traffic
rows as a short-sensing result — that reading contradicts the rigid-body table.

**The rigid-body ownship does not defeat the policy, if it re-plans.** Measured
2026-08-01, `multi/dynamic.py` + `experiment_dynamic_ownship`: 0 collisions in
480 encounters at `d_sens` 10/6/4/3 m with the Chapter 2 rigid body and the
Table 2.1 cascade, decisions at 20 Hz. Commit-once collides where the kinematic
ownship does not. **Not comparable with Table 2.2** — different law, four
intruders, different margin.

**Do not fly a fleet on this policy.** Measured 2026-08-01,
`multi/reciprocal.py`: with every vehicle avoiding, 16 vehicles give 9/40
collisions against 1/40 for a single-avoider control, 5th-percentile separation
0.66 m against 1.42 m, and 456 command reversals against 7. The known VO
reciprocity failure; none of RVO/HRVO's machinery is present.

Three constructions exist and they are not interchangeable —
`scenario.py` aims every intruder at a fixed collision point (the benchmark that
is *not* one, flat in `N`), `stream.py` aims each at the ownship's live velocity
(converging traffic), and `mission.py` aims none of them at anything (neutral
waypoint legs). `results/multi/SCENARIO_CRITERION.md` fixes what counts as a
demonstration, and was written before the sweep.

The speed ladder generalises the thesis's contribution 2 to `N` intruders.
`speed_gains=(1.0,)` is the default and is **bit-identical** to the pre-ladder
behaviour — the published tables depend on that.

## Code style

- **Never use try/except.** Explicit result/error checks, per the user's global rule.
  In Python: check return values and `None`; let genuinely exceptional cases raise.
- Simplicity first: minimum code, no speculative abstractions, nothing beyond the step.
- Surgical changes: touch only what the step needs; match surrounding style.
- Do not modify anything in `../TonySimulinkCode/` or `../gym-pybullet-drones2/` — those
  are the historical record and the reproduction baseline. Copy into this repo instead.

## Scientific-integrity rules

- Quote the thesis's own numbers as *the thesis's*; quote regenerated numbers as *measured,
  with the date and machine*. Never blur the two.
- The thesis is unusually candid about its failures. Preserve that. A revision that quietly
  drops agent #2's 0% goal attainment or the 16a/23c failures is worse than the original.
- `n_mc = 500` per cell is small for rates in the low percent. State uncertainty; don't
  read a 9-vs-10 difference as a result.
