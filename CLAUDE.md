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
   the discriminant `Δ > 0` (Eq 2.30), because pure turning has no solution.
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

Flight tests (Table 3.4): **27 flights, 23 unique, 25 pass / 2 fail** (16a, 23c).
Avoidance computation ≈ **0.1 ms** on an i7-9700K.

RL (Ch 4), DQN via SB3, 4 fully-connected hidden layers × 256, 5M steps, 5 h wall clock:

| Agent | Intruder | Resolved collisions | Goal attainment |
|---|---|---|---|
| #1 | constrained to `z = 6 m` | 83.8% (80 collisions / 494 cases), mean min clearance 1.44 m | 72.9% (87.0% excluding collision cases) |
| #2 | `z_i ~ U(1,15)` | 89.6% (40 / 384) , mean min clearance 3.47 m | **0%** — 344 timeouts, mean final distance to goal 1.79 m |

### Reproduction config

Ch 2 Matlab: RK4 `ode4`, timestep **0.005 s**, total **15 s**, thrust saturation **30 N**,
mass **1 kg**, principal inertias **(2, 2, 4) kg·m²** (Spiri), `n_vert = 100`, `r_pz = 1 m`,
`k` step 1. Ownship starts `[-10,0,0]` m at `[1,0,0]` m/s; intruder `x_i ∈ [10,13]`,
`y_i, z_i ∈ [-8,8]`, velocity set to reach the origin in 10 s. Controller gains: Table 2.1.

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

## Regenerating the thesis text

The PDF is not searchable from a tool call. Extract it first:

```bash
pdftotext -layout anthony_maalouly_thesis.pdf /tmp/thesis.txt   # 104 pages → ~3600 lines
```

Line landmarks in that extract: Ch 1 ≈ 300, Ch 2 ≈ 700, Ch 3 ≈ 1620, Ch 4 ≈ 2320,
Ch 5 ≈ 3240, Bibliography ≈ 3360.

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
