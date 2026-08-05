# Can the precomputed `t_settle` table replace Eq (2.32)'s turn choice?

**Evaluated 2026-08-04 on this box. The clearance-gate reading is infeasible at
the only discriminating cell; the table's direction resolution has a real sign
structure that no single constant can express; and the one intervention measured
to help is confounded with geometry and is not the proposal.** Exploratory
throughout: nothing in the law changed, no reproduced table
moved, and no arm here is scored against a criterion fixed in advance. Scripts
in `results/chapter2/` — `clocks.py` (§2), `headroom.py` / `headroom2.py` (§1),
`overturn.py` / `overturn2.py` (§3, §4) — seed 20260727, Chapter 2's Table 2.1
cascade at velocity saturation 3 m/s (D15). They were written as scratch and
salvaged into the repo on 2026-08-04; only `overturn.py` has a `__main__` guard,
so the others run their sweep on import.

The proposal: feed `results/chapter2/ANISOTROPY.md`'s direction-resolved
settling table into the Eq (2.32) heuristic, so the commanded escape is one the
vehicle can actually reach before the intruder does — "ensuring the target can
be cleared".

## 1. The clearance-gate reading is infeasible where it would fire

The plain reading is a gate: if `t_settle > t_budget` the escape is unreachable
in time, so pick a different turn. Eq (2.32) sets the **turn magnitude** and
nothing else — the clock angle *is* the safe plane `phi`, which contribution 1
fixes. So the question is how much settling time re-picking the magnitude buys,
holding `phi` at whatever the law chose. Candidates 45–90° in 7.5° steps,
`n = 60`, 3 s horizon (`t_budget` is 0.90–4.05 s, so lateness is decided well
inside it):

| `d_sens` | Eq (2.32) turn | `t_settle` | best turn | `t_settle` | `t_budget` | late, Eq (2.32) | late, best |
|---|---|---|---|---|---|---|---|
| 10 m | 60.5° | 1.71 s | 77.5° | 1.09 s | 4.05 s | 0 % | 0 % |
| 4 m | 69.5° | 1.30 s | 75.0° | 0.95 s | 1.35 s | 48 % | 32 % |
| 3 m | 74.1° | 1.36 s | 78.8° | 0.98 s | 0.90 s | 72 % | 52 % |

The 4 m and 3 m rows run on a 3 s horizon, and a response that never settles is
recorded at the ceiling. That does not touch the lateness percentages — a capped
sample is late against every budget in the table — but with 48–72 % late, some
samples in those medians *are* ceiling values, so **the 4 m and 3 m `t_settle`
medians are floors, not measurements**. The 10 m row is on a 10 s horizon and is
unaffected.

There **is** headroom in the magnitude — 1.36 s → 0.98 s at 3 m, a 28 % cut —
but it does not close the gap. At the only discriminating cell the *best
available* turn is still late in **52 %** of encounters. A gate that fires on
"cannot make it in time" fires on half the population and has nothing to switch
to, because the quantity that would fix it is the one the cone pins down.

Second, independent objection: `budget_proxy.py` over-predicts I-3DVO failure
**3–5×** (`ANISOTROPY.md`). 72 % late at 3 m sits against a regenerated 70/500
= 14 % collision rate. Lateness is a diagnostic, not a predictor, so a rule
triggered on it has no discriminating power at the cell it fires in.

## 2. The useful correction runs the opposite way from the one anticipated

`ANISOTROPY.md`'s "what this licenses" paragraph argued for *cutting* the turn
where the response is cheap, since a 15° vertical escape settles in 0.210 s
against 1.310 s horizontal. **The law cannot go there.** Measured over 120
encounters per cell:

| `d_sens` | turn p10/med/p90 | verticality p10/med/p90 | turn < 45° | verticality > 60° |
|---|---|---|---|---|
| 10 m | 58.6 / 60.5 / 62.3 | 14.0 / 50.5 / 79.6 | 0 % | 32 % |
| 6 m | 60.8 / 64.1 / 67.7 | 14.0 / 50.5 / 79.6 | 1 % | 32 % |
| 4 m | 56.5 / 69.8 / 73.2 | 14.0 / 50.5 / 79.6 | 2 % | 32 % |
| 3 m | 57.9 / 74.4 / 80.5 | 14.0 / 50.5 / 79.6 | 0 % | 32 % |
| 2 m | 63.3 / 75.0 / 84.5 | 14.0 / 50.5 / 79.6 | 0 % | 32 % |

(verticality = clock folded into [0°, 90°]; 0 is a horizontal escape, 90 is
straight up or down.)

Turns below 45° are commanded in **0–2 %** of encounters — the anisotropy's
sweet spot is in the region the cone forbids, not merely the region the floor
forbids. And the verticality distribution is **identical at every sensing
range**: `phi` is a property of the encounter geometry, not of `d_sens`. The
escapes are diagonal (median 50.5°), which `ANISOTROPY.md` finding 2 already
identified as the *worst* cells in the table.

In every row above, the settling-optimal magnitude is **larger** than
Eq (2.32)'s, not smaller.

## 3. The table's direction resolution is not what pays

The one cell the settling table endorses survives re-verification: a 90° turn
straight up settles in **0.595 s** and does not dip-and-re-exit, where the same
turn taken downward (2.120 s) and horizontally (2.360 s) both do. It is not a
lone spike either — there is a ridge at clock +90 across 70–90° of turn:

| clock | 60° | 70° | 75° | 80° | 85° | 90° |
|---|---|---|---|---|---|---|
| +90 (up) | 1.595 | 0.985 | 0.755 | 0.660 | 0.650 | **0.595** |
| +75 | 1.775 | 1.380 | 1.290 | 1.305 | 1.535 | 1.695 |
| +60 | 2.055 | 1.735 | 1.640 | 1.585 | 1.725 | 1.965 |
| −90 (down) | 1.565 | 0.740 | 0.620 | 0.590 | 2.070 | 2.120 |
| 0 (horizontal) | 1.690 | 1.635 | 1.785 | 1.820 | 2.165 | 2.360 |

**But it is confined to within ~10° of vertical, and the law never sits there.**
Bucketing the law's own 3 m escapes by the plane it chose, and asking what
overturning from 60° to 90° costs in that plane:

| plane | n | `t(60°)` | `t(90°)` | overturn |
|---|---|---|---|---|
| horizontal (< 30°) | 17 | 1.65 s | 2.00 s | **+0.34 s** |
| diagonal (30–60°) | 26 | 1.66 s | 1.77 s | −0.11 s |
| vertical (> 60°) | 17 | 1.76 s | 1.99 s | −0.05 s |

Even the "vertical" bucket shows no benefit, because clock 60–80° behaves like
the diagonal and only clock ≈ ±90 catches the ridge.

So the mechanism behind §1's headroom is **not** the anisotropy the table was
built to expose. It is that inside the 45–90° window the settling surface has an
**interior minimum around 75–80°** for diagonal and vertical planes, and
Eq (2.32) lands below it.

**But the correction's sign flips with the plane, and that is the finding.** In
horizontal planes the minimum sits at the *bottom* of the window — clock 0 runs
1.460 s at 45°, 1.690 at 60°, 2.360 at 90° — so overturning costs **+0.34 s**
there, against −0.11 / −0.05 s for the other two buckets. Horizontal planes are
**17/60 = 28 %** of the 3 m population. So a single retuned constant is *not*
the settling optimum: the rule the table actually supports is clock-conditioned,
overturn further in diagonal and vertical planes and less in horizontal ones.

Whether that conditioning buys anything in the position domain is untested, and
is what §5 exists for. §4 is deliberately *not* that experiment.

## 4. In the position domain the retune works, and it does not validate the idea

Generalising Eq (2.32) to a blend weight, `turn' = (1−w)|turn| + w·(π/2)`, so
`w = 0.5` is Eq (2.32) exactly and `w = 0` removes it. Dynamic ownship, optimal
plane, 1e-5 re-plan gate, `n = 60`, monkeypatched in a scratch process only:

| `d_sens` | `w` | collisions | gain `k > 1` | min sep p5 | min sep median |
|---|---|---|---|---|---|
| 4 m | 0.00 | 9/60 | 0/60 | 1.047 m | 1.126 m |
| 4 m | **0.50 (Eq 2.32)** | **2/60** | 0/60 | 1.188 m | 1.624 m |
| 4 m | 0.75 | **0/60** | 0/60 | 1.581 m | 1.906 m |
| 3 m | 0.00 | 38/60 | 0/60 | 1.003 m | 1.064 m |
| 3 m | **0.50 (Eq 2.32)** | **12/60** | 0/60 | 1.075 m | 1.207 m |
| 3 m | 0.75 | **2/60** | 0/60 | 1.188 m | 1.337 m |

Separations are over **survivors only**: `simulate` returns the step separation
first goes below `rpz`, so every collided run reports ~0.99 m by construction
and a column mixing the two would be censored, not measured.

Two controls, both of which had to pass before the rows mean anything:

- **The `w = 0.5` arm reproduces the baseline in-harness** — 12/60 = 20 %
  against `table_2_2.json`'s 70/500 = 14 % at 3 m, 2/60 against 11/500 at 4 m.
  The RNG is reset per arm, so all six rows are paired over identical encounters.
- **No arm recruited contribution 2.** `_turns_from_bounding_lines_ch2` loops
  `while ... or abs(turn) > pi/2`, and Eq (2.32) compresses every turn to
  ≤ π/2 — so that clause is inert at `w = 0.5` and live at `w = 0`, where it
  would have incremented `k` and fired Eq (2.30). Had it fired, the `w = 0` arm
  would have been "Eq (2.32) removed *and* the ownship sped up" and would
  establish nothing. Measured: **0/60 firings and max `k` = 1 in all six arms**,
  consistent with `SPEED_GAIN.md`'s 0/2000 at `d_sens >= 3 m`. This is the
  mechanism that killed the lag margin (an intervention silently recruiting
  contribution 2) checked for explicitly rather than assumed absent.

Two things follow, and they point opposite ways.

**Eq (2.32) is undertuned by its own logic.** 12/60 → 2/60 at 3 m and 2/60 →
0/60 at 4 m, from one constant. That is a larger effect than anything in the
direction-aware story, and it is worth pursuing on its own terms.

**But it is not evidence for the `t_settle` proposal, and must not be read as
such.** A larger turn improves settling time *and* geometric miss distance
simultaneously — the two are perfectly confounded on this axis, and nothing here
separates them. Worse, `w → 1` is a degenerate always-90° limit, so **any** rule
that raises turns wins on this metric; monotonicity in `w` is not a result.

**And §3 gives a direct reason to think the gain is geometric, not dynamic.**
Raising `w` overturns in *every* plane, including the 28 % that are horizontal,
where §3 measured that overturning makes settling **worse** by 0.34 s.
Collisions fell 12/60 → 2/60 anyway. If the benefit ran through settling time it
should have been absent or reversed in that quarter of the population; a
plane-resolved breakdown of §4 would test this directly and has not been run.

Finally, the improvement is bought by **abandoning minimum-turn**, which is the
objective the parent method [27] and contribution 1 both exist to serve. By
construction `w = 0.75` commands `0.25·raw + 67.5°`, so against §1's measured
raw turns it commands roughly 82° where Eq (2.32) commands 74°.

**`ANISOTROPY.md`'s pre-registered kill reading has fired, in its favour.** It
fixed in advance that if cutting the turn collapses 3 m, `eps` is an
achieved-miss margin misattributed to dynamics. `w = 0` collapses 3 m to 38/60
and 4 m to 9/60. So Eq (2.32) is doing achieved-miss work, and the dynamics
justification in §2.2 is not what earns it.

## 5. What would actually test the idea

The confound is that turn magnitude moves settling and geometry together. Only
one experiment separates them: **hold the turn magnitude fixed and vary only the
plane `phi`** — pick, among planes whose escape clears the cone at the same
turn, the one the settling table says is fastest. If achieved miss improves at
constant turn, the dynamics claim is real. If it does not, the whole direction
is decoration, like `mu = tau*||dv||` before it.

That is a change to **plane selection**, i.e. to contribution 1, not to
Eq (2.32). It is a substantially larger intervention than the one proposed, and
it displaces the closed-form optimal plane that is the thesis's first
contribution. Whether that trade is worth making is a separate decision.

Scoring constraints if it is taken up, from `ANISOTROPY.md` and unchanged:
`d_sens = 3 m` is the only discriminating cell, 4 m and 10 m are
must-not-regress, and the baseline must be regenerated inside whatever harness
scores it. Add one from here: **any arm that raises the median turn must be
reported against turn as well as against collisions**, or it is scoring itself
on a metric a degenerate rule maximises.

## Bounds on all of the above

- **§1's candidate scan is unconstrained.** It does not check that a candidate
  turn clears the cone, so the 45–52.5° candidates could lie inside the VO. It
  did not bite — every reported best-turn median (75.0°, 78.8°) sits well above
  the geometric minimum — but the scan is a settling-time search, not a
  feasibility-respecting one.
- **Table validity.** The settling table is measured from `[1,0,0]` m/s at 3 m/s
  saturation, so it does not cover `k > 1`. Safe at `d_sens >= 3 m` (0/2000 gain
  firings, `SPEED_GAIN.md`), invalid at 2 m (204/500).
- **`n = 60` per arm**, and `n_mc = 500` is already called small in `CLAUDE.md`
  for rates in the low percent. The 2/60-vs-12/60 and 0/60-vs-2/60 contrasts are
  suggestive, not established.
- **Velocity domain vs position domain.** §1 and §3 are velocity-domain; §4 is
  position-domain. `ANISOTROPY.md`'s 3–5× over-prediction is the reason they are
  reported separately rather than combined.
- **Does not transfer to `aas/`.** `tau(direction)` is per-vehicle, and AAS
  measured the *vertical* axis as the sloppy one (+0.555 m in 5 s). A Chapter 2
  table must not leak onto that path.
