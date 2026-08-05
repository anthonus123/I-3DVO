# Historical trials — Chapter 2 dynamics-margin work that did not survive

Everything tried on the "make I-3DVO account for the ownship's dynamics" line
that is **dead, superseded, or was an implementation defect**. The surviving
method is `PROJECTED.md`; nothing in this file belongs in that document.

Kept rather than deleted for three reasons: each of these was pre-registered or
carefully measured and the negative is a result; several were killed by a
mechanism that would otherwise be rediscovered; and two of them are the reason
the surviving method has the shape it does.

The detailed write-ups referenced below are unchanged and remain the record.

---

## 1. Inflate `rpz` by the lag margin `mu = tau*||dv||` — DEAD

`LAG_MARGIN.md`, `MARGIN_RATE.md`. Direction B of `paper/DIRECTIONS.md`.

For a first-order lag the whole first-order effect on the flown path is one
bounded backward offset, so plan against `rpz + tau*||dv||`.

**Killed by its own pre-registered reading.** At `N = 1` the discriminating cell
is flat at zero in every arm; `const 0.75 m` matches or beats the best lag arm
everywhere; and at `d_sens = 4 m` seven of eight margin arms are *worse* than no
margin. **Mechanism, and it was not on the section's list of ways to die:**
inflating `rpz` widens `alpha_vo`, pushes the conic hyperbolic and hands the
encounter to Eq (2.30) — 0 gain firings at 3 m in the baseline against 113 at
`tau = 0.50`.

**Why it matters to the survivor:** the projection never touches `rpz`. It moves
the *positions* the cone is built from, so it cannot fire this mechanism.

## 2. Gate on `t_settle > t_budget` — INFEASIBLE

`T_SETTLE_HEURISTIC.md` §1.

Reject an escape the vehicle cannot reach in time, and pick another.

At `d_sens = 3 m` the *best available* turn is still late in **52 %** of
encounters, so the gate fires on half the population with nothing to switch to.

**Superseded rather than merely rejected.** That gate compared two
*velocity-domain* scalars using `budget_proxy.py`, which over-predicts I-3DVO
failure **3-5x** (72 % late against a 14 % collision rate). The surviving method
asks a *position-domain* question instead — does the cone still object at the
advanced configuration — which is a different predicate. The 52 % figure does
not speak to it.

## 3. Choose the turn magnitude the settling table calls fastest — DEAD

`DIRECTION.md`, scored against `DIRECTION_CRITERION.md` (committed before the
harness). `n = 500`.

Scan `[raw, 90 deg]` and take the magnitude the table says settles quickest in
this encounter's plane.

| `d_sens` | `eq232` | `conditioned` | `uniform` (matched turn) |
|---|---|---|---|
| 3 m *(discriminating)* | 70/500 | 54/500 | 58/500 (`z = -0.40`) |
| 4 m *(must-not-regress)* | 11/500 | **66/500** | 0/500 |
| 10 m *(must-not-regress)* | 0/500 | **12/500** | 0/500 |

Criterion reading 2 fired: **the direction is decoration.** At matched median
turn it is indistinguishable from a control that knows nothing about direction,
and far worse at both must-not-regress cells.

**Mechanism, and it is the variance not the mean.** At 10 m the conditioned
arm's turn IQR is **45.00 deg against the control's 1.17** at the same median.
The settling surface is cheapest at *small turns in near-vertical planes*, so
where the safe plane is near-vertical the scan takes a magnitude close to the
geometric minimum — the fastest escape to fly, and the one with no miss-distance
margin left.

**This is the opposite of the surviving method**, which uses `t_settle` as a
constraint that can only push the turn *up*.

The `uniform` control was a `w` blend and was removed with the rest of them on
2026-08-05, so this comparison is no longer regenerable; see the harness note in
`DIRECTION.md`.

## 4. Retune Eq (2.32)'s blend weight `w` — ABANDONED UNRUN, by decision

`T_SETTLE_HEURISTIC.md` §4, `DIRECTION.md`. The pre-registration
`RETUNE_CRITERION.md` was committed 2026-08-05 (commit `575b200`) and **deleted
the same day, unrun**; git history retains it.

`turn' = (1-w)|turn| + w*(pi/2)`, so `w = 0.5` is Eq (2.32) exactly. Raising
`w` works. Measured, and these rows stand:

| arm | 10 m | 6 m | 4 m | 3 m |
|---|---|---|---|---|
| Eq (2.32) | 0/200 | 0/200 | 1/200 | 27/200 |
| `w = 0.75` | 0/200 — 75.23 deg | 0/200 — 77.05 | 0/200 — 79.98 | 2/200 — 82.50 |
| `always90` | 0/200 — 90.00 | 0/200 — 90.00 | 0/200 — 90.00 | 0/200 — 90.00 |

and at `n = 500`, `DIRECTION.md`'s per-cell-calibrated `uniform` arm took
`d_sens = 4 m` from 11/500 to **0/500**.

**Dropped because it is a blind constant, not because it fails.** It spends the
same extra turn at 10 m, where the vehicle has four seconds and needs none, as
at 3 m. It is dominated on both axes at once: `always90` collides no more
often anywhere, and the projection reaches the same zero at less turn. As a
control it therefore constrains nothing that `always90` does not.

**Everything `w` is now out of the live code** (2026-08-05): the arm in
`sim/experiment_projected.py`, the `uniform` arm and its bisection calibrator in
`sim/experiment_direction.py`, the `w = 0.5` identity test in
`tests/test_direction.py`, and the scratch sweeps `overturn.py` / `overturn2.py`
in this directory. Recorded measurements are kept -- `direction.json` and the
tables in this file -- because deleting evidence is not the same as retiring a
technique.

Two findings from that work outlive it:

- **The 15 deg turn ceiling binds at 10 m, not at the short cells** — the cone
  already forces a large turn at 3 m, so a fixed blend costs most where it is
  least needed. That is the observation the projection exploits.
- **`eps` is an achieved-miss margin, not a dynamics margin.**
  `T_SETTLE_HEURISTIC.md` section 4's pre-registered kill fired in Eq (2.32)'s
  favour: removing it collapses 3 m to 38/60. This is why the projection
  **supplements** Eq (2.32) rather than replacing it.

## 5. Two implementation defects in the projection harness — FIXED

Not properties of the method. Both produced a *silent wrong answer* rather than
an error, and both are kept as regression tests in
`sim/experiment_projected.py`.

**Projecting past closest approach.** Separation *grows* again beyond `t_cpa`,
so an advanced configuration taken from beyond it looks clear when the encounter
was in fact decided while the ownship was still turning. Caught by smoke test.
Fixed by clamping the projection at `t_cpa`.

**Seeding the fixed point at the inverted raw turn.** `raw = 2*turn -
sign(turn)*pi/2` is exact to 1e-15, but on the ellipse path a near-zero raw is
`_select_ellipse_turn`'s **sentinel** for "this side is unavailable"
(`DEAD_BAND = 0.1` rad), not a geometric escape. Two failures at once: the arm
commands the sentinel (~4 deg) as a turn, and `t_settle(sentinel) ~ 0` makes the
projection conclude there is time to spare on precisely the encounters that have
none.

Measured at 3 m: the 7.5 % of runs left unsaturated held **11 of that arm's 11
collisions** — 73 % against 13.5 % for the cell. `DIRECTION.md` had already
documented this trap.

The raw-seeded arm is retained in the harness as `projected` because its numbers
are what located the sentinel:

| `d_sens` | raw-seeded | median turn |
|---|---|---|
| 10 m | 3/200 | 38.18 deg |
| 6 m | 8/200 | 70.98 deg |
| 4 m | 9/200 | 90.00 deg |
| 3 m | 11/200 | 90.00 deg |

At 10 m it under-turns to 38 deg and collides where Eq (2.32) does not — `eps`
buying achieved-miss margin, and a rule reclaiming it on dynamics grounds giving
that margin away.

---

## The pattern across all five

Every dead end above either **spent the achieved-miss margin** (§2, §3, §5) or
**inflated the protected zone and recruited Eq (2.30)** (§1). The surviving
method avoids both by construction: it can only add turn, and it never touches
`rpz`.

And one caveat that survives everything: the projection was corrected twice
against the population it was measured on, so `PROJECTED.md`'s rows are not
evidence for it. That is what the pre-registration in `SPIKE_LOG.md` item
**0---** is for.
