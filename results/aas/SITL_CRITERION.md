# What will count as a passing SITL encounter

**Written 2026-08-01, before the harness existed and before any of the three
scenarios below was flown.** Recorded first on purpose, for the same reason as
`results/chapter2/CRITERION.md` and `results/multi/SCENARIO_CRITERION.md`: a
simulator run always produces *a* trajectory, and a criterion written after
looking at it is a description, not a test. The 2026-07-31 encounters were
three hand-driven runs judged after the fact. These are not.

## Scope limit, unchanged and restated because it is easy to lose

**Nothing produced under this criterion is a reproduction of Table 3.4.** The
scope limit in `SPIKE_LOG.md` applies in full: `/tracks` is 1 Hz against
Chapter 3's 20 Hz with dead reckoning between updates, D8 and D12 are live on
this path and are detected-rather-than-fixed, and every encounter here is
*designed* to keep `regime_reason` satisfied. A passing scenario says the
Chapter 3 law, as ported, engages and resolves a conflict inside a PX4/Gazebo
loop it was not tuned for. It does not say anything about the 27 flights.

## What is being tested

Three things, and they are different in kind:

1. **The harness** — that a scenario can be flown from committed files, end to
   end, with no hand-driving, and that what flew was *this* source tree.
2. **The law, on the branch the golden logs already validate** (ellipse). This
   is a control: it should behave as the 2026-07-31 runs 1 and 3 did.
3. **Two open questions** the log names as `## Next` items 2 and 3 — the
   re-plan gate's axis set, and the hyperbola branch, which has no golden-log
   coverage at all and is the thesis's actual short-sensing contribution.

## Fixed configuration

All scenarios: PX4 SITL + Gazebo through the pinned AAS submodule, two x500
quads, world `impalpable_greyness`, `HEADLESS=true`, `RTF = 1.0`,
`rpz = 1 m`, `d_sens = 10 m`, `buffer_rate = 1`, cruise `[2, 0, 0]` m/s NED,
`velocity_tolerance = 0.25` m/s, ownship 0.5 m above the intruder, intruder
speed 2 m/s. Anything a scenario changes is named in its row and nothing else
moves.

## VOID, FAIL, PASS — the three outcomes, and the distinction is load-bearing

A run is **VOID** when the conditions for testing anything were not met. A void
run is reported, never quietly re-flown until it isn't void:

- **V1 — the code identity is unverified.** The source-manifest hash of
  `i3dvo/`, `aas/` and `i3dvo_avoidance/` *inside the aircraft containers* does
  not equal the host's. The 2026-07-31 session flew a stale overlay on its first
  attempt and the symptom was an ownship that hovered. A run whose code is not
  identified is not evidence about any code.
- **V2 — there was no conflict to avoid.** The counterfactual minimum
  separation (ownship holds its detection-time velocity; the intruder never
  reacts) is **≥ `rpz` = 1 m**. This is the 2026-07-31 run 2 case at 1.86 m:
  nothing collided, and that was luck, not avoidance.
- **V3 — the encounter never happened.** The intruder's intercept solve was
  refused, or the two never closed inside `d_sens`, or a mission action failed.
- **V4 — the ownship was not flying our reference.** Its measured ground speed
  over the 5 s before detection differs from the commanded cruise speed by more
  than 0.25 m/s. If PX4 was not tracking our stream, nothing downstream is
  about the law.

Otherwise the run is scored. **FAIL** is any unsatisfied check below; **PASS**
requires all of them.

## Universal checks — every scenario, scored mechanically

| ID | Check | Why |
|---|---|---|
| U1 | No `nan` in any commanded velocity in the whole node log | D14: the original would have commanded an all-`NaN` velocity with `engaged=True`. The port must degrade instead. |
| U2 | If the law engaged: `abs(\|v_target\| - k * 2.0) <= 0.05` m/s | Contribution 1 is speed-preserving; `k > 1` only under contribution 2 (Eq 2.30). Either is allowed; a speed that matches neither is a defect. |
| U3 | If the law engaged: the escape has a negative NED down-component | D2 — the flown code always climbs, and §3.3.1 documents the choice. |
| U4 | If the law engaged: flown minimum separation **> `rpz`** | The protected zone is the thesis's own definition of failure (§3.3.1). |
| U5 | If the law engaged: flown minimum separation exceeds the counterfactual by **≥ 1.0 m** | Separates avoidance from noise. Runs 1 and 3 cleared this by 3.5 m. |
| U6 | Every held cycle carries a reason, and the set of reasons is a subset of the ones `aas.scenario` can emit | A silent hold is the failure mode this whole path keeps producing. |

**Reported, never scored:** the turn angle, the conic at each engagement, the
regime rejections and their elevations, the vz estimate bias at detection, and
the number of cycles held on the gate. These are measurements. Gating on a turn
angle would bake the ellipse branch's numbers into a test that must also be able
to run on the hyperbola branch, where this repo has no precedent at all.

## The three scenarios

### `baseline` — the control

Geometry of the 2026-07-31 run 3, flown from the committed missions: intruder
station 76 m north, 18 m east of its own home, ~27° off the ownship's track,
`cruise_holds_altitude = true`.

**Passes if** V1–V4 are clear, U1–U6 hold, **and** the conic at first
engagement is `ellipse`.

**Quantitative agreement with run 3 is NOT required and must not be added
later.** Gazebo + PX4 is not deterministic here, and the quantity that decided
run 2 — a vz estimate bias of 0.257 against a 0.25 m/s tolerance — is a
run-to-run variable. The claim this scenario supports is *qualitative
repeatability*: the law engages on the ellipse branch and resolves a
protected-zone breach. If the flown miss lands at 3 m rather than 4.25 m, that
is the same result.

### `gate_3axis` — `## Next` item 2, and it is a falsifiable prediction

Identical geometry; the only change is `cruise_holds_altitude:=false`, which
puts z back in the re-plan gate and flies the cruise on pure velocity control —
the faithful three-axis form of Chapter 3's tolerance.

The prediction, written before the run, is the mechanism `aas/scenario.py`
already asserts:

> With z in the gate, whether the law executes is decided by PX4's vz estimate
> bias. If the bias at the moment the intruder enters `d_sens` exceeds the
> 0.25 m/s tolerance, the gate never opens and the law never runs, with
> "settling onto previous target" as the only symptom. If it is below,
> the law engages.

**The prediction is falsified** if the run shows a bias above tolerance *and*
the law engages, or a bias below tolerance *and* the law never engages with no
other holding reason present at detection. Either outcome is the result; this
scenario has no "good" side. A run that engages is scored on U1–U6 like any
other; a run that never engages is **not** a FAIL — it is the predicted
outcome, and it is reported with the bias, the held-cycle count and the
counterfactual, exactly as run 2 was.

The second measurement, which run 2 could not make: pure velocity control on z
drifts (~0.09 m/s measured 2026-07-31, 7 m over an 80 s cruise) against an
elevation band of roughly 0.3–1.0 m. **The altitude drift from offboard
hand-over to detection is recorded**, because it decides whether the faithful
form can hold the encounter geometry at all. If the drift takes the elevation
outside the band, the run is V3, and *that* is the cost of the faithful gate.

### `hyperbola` — `## Next` item 3, the branch with no coverage

Intruder station placed on the ownship's track (small east offset) so the
approach bearing is **< 8°**, which `i3dvo_intruder_run` announces before it
fires. All 47 reproducible 2021 runs cut an ellipse; the hyperbolic branch is
the short-sensing contribution and has never been flown, in 2021 or here.

**Passes if** V1–V4 are clear, U1–U6 hold, **and** the conic at first
engagement is `hyperbola`.

Three things are recorded rather than scored, because there is no precedent to
score them against:

- the turn angle, against Eq (2.32)'s 45° floor;
- the gain `k`, which is where contribution 2 (Eq 2.30) can fire;
- whether any solve came back **degenerate** (D14). A degenerate solve is not a
  FAIL — the port is specified to hold the previous target when one occurs —
  but it is a finding about a branch that ~1 in 4000 random short-range
  encounters was measured to reach, and it goes in the write-up.

**If the bearing announced at fire time is ≥ 8°, the run is V3**, not a
hyperbola result. The branch is selected by the approach bearing, and a station
that drifted is exactly how run 2 landed on the hyperbola by accident.

## What a passing set of three does and does not license

It licenses: "the ported Chapter 3 law, in PX4 SITL through AAS, engages on
both conic branches and resolves a designed protected-zone breach, from
committed files, with the flown source verified."

It does not license any statement about rates, about Table 3.4, or about the
2021 campaign. Three designed encounters is not a sampled population, and one
run per scenario is not a repeat.
