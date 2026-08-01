# Runs kept because they did not count

`results/aas/SITL_CRITERION.md` says a VOID run is "reported, never quietly
re-flown until it isn't void". This directory is what that means in practice.
Nothing here is scored — `tests/test_sitl.py` skips it, because these runs were
not flown under the staging their scenario now specifies — and nothing here is
deleted.

## `baseline_first_attempt` — 2026-08-01, VOID on V2

The first encounter this harness flew unattended. The sequence worked: the
overlay hash matched in both aircraft, both missions ran in order, the intruder
solved its own intercept, and the law engaged on the **ellipse** branch at
51.3°, `k = 1`, `|v_target| = 2.0006` m/s, climbing — flying the ownship to a
4.25 m miss.

It VOIDs anyway, and correctly. The counterfactual — the ownship holding its
detection-time velocity — misses by **1.067 m** against `rpz = 1.00 m`. There
was no protected-zone breach to resolve, so the run demonstrates nothing about
avoidance, by 6.7 cm. This is the same outcome as the hand-driven run 2 of
2026-07-31 (1.86 m) arrived at by a different route.

**What changed afterwards, and why it is staging rather than tuning.** The
intruder was aimed once, from ~60 m out, off a `/tracks` sample up to a second
stale — about 2 m of ownship position error at 2 m/s, and the aim error scales
with the time still to run. `ros2/sitl_encounter.py` now re-aims once after
6 s, from roughly half the range, for **every** scenario, and that was decided
before the re-fly rather than after seeing whether it helped. The criterion was
not touched.

## `gate_3axis_first_attempt` — 2026-08-01, VOID on V2

The three-axis-gate scenario, flown with the re-aimed staging. It also VOIDs on
V2 — counterfactual **1.284 m** — but for an entirely different reason, and one
worth more than the run.

**The intruder settled 0.99 m above its commanded 20.0 m, which inverted the
0.5 m vertical split**: the intruder ended up *above* the ownship (elevation at
detection **+2.28°**, against −2.63° in the run that passed). That breaks the
encounter twice over. The escape is upward-only (D2), so the ownship climbs
toward the intruder rather than away; and the vertical miss alone then exceeds
`rpz`, so there is nothing to avoid.

The usable band is about **0.35–1.0 m** of vertical separation — D12's guard
needs the elevation above ~2°, which at 10 m is 0.35 m, and a conflict needs the
miss under 1 m — against roughly **a metre** of per-vehicle altitude error. The
geometry the whole encounter rests on was inside PX4's altitude-hold
repeatability. `i3dvo_intruder_run` now sets its reposition altitude from the
**ownship's tracked altitude** less a `vertical_split` parameter, which removes
both vehicles' errors at once.

Two things this run did establish, and they survive the void:

- **The faithful three-axis gate did not block the law.** With z back in the
  re-plan gate, the gate error at detection was **0.005 m/s** and the law
  engaged normally (ellipse, 53.2°, `k = 1`, climbing). The 0.15 / 0.257 m/s vz
  estimate biases of 2026-07-31 did not reappear.
- **Altitude drift under pure velocity control was 0.029 m** over the 5 s
  run-in, not the ~0.09 m/s the earlier session measured. Whatever produced
  that drift was not present here.

Neither is a scored result — the run VOIDed — and both need the re-flown
`gate_3axis` to stand on.

## `baseline_second_attempt` — 2026-08-01, PASS

A passing run, archived only because the staging changed underneath it. It was
flown before `i3dvo_intruder_run` took its altitude from the ownship's track,
so the source that flew is no longer the source in the repo — which is exactly
the condition check V1 exists to catch. Its numbers (ellipse, 51.3°, `k = 1`,
flown 4.265 m against 0.451 m unavoided, every check green) are consistent with
the re-flown `baseline`, and the re-flown one is the result.

## `hyperbola_first_attempt` — 2026-08-01, VOID on V2

The head-on scenario staged from a 76 m station. The bearing came out at
**0.3°**, exactly as designed, but the run VOIDs on a counterfactual of
**1.170 m** — a near miss, not a breach — and the law correctly held on "not
imminent" the whole way in. Two causes, both of them *time* rather than
geometry, and both from the same fact: **a head-on encounter closes at twice
the rate of an oblique one.**

- **The re-aim was refused, every attempt.** With equal speeds the meeting point
  sits halfway between the two aircraft and so retreats toward the intruder at
  the full closing rate; six seconds after the first aim it was 13.5 m away
  against `i3dvo_intruder_run`'s 15 m minimum approach. Three consecutive
  attempts failed at exactly this point. The run then flew the coarse first
  aim, off a `/tracks` sample up to a second stale — which is the error the
  re-aim exists to remove.
- **The intruder had not reached its commanded altitude.** `fire` sets it from
  the ownship's tracked altitude, but PX4 still has to fly there, and ten
  seconds was not enough: elevation at detection was **+7.44°**, i.e. the
  intruder 1.3 m *above* the ownship rather than 0.5 m below.

Both were fixed by giving the encounter more run-in — the head-on station moved
from 76 m to 100 m — and by letting a refused re-aim fall back to the first aim
rather than abort the run. Neither touches a guard and neither touches the
criterion. The re-flown `hyperbola` re-aimed successfully at 0.4° and PASSes.

## `hyperbola_second_attempt` — 2026-08-01, VOID on V2

A deliberate repeat of the passing `hyperbola` run, flown to test whether its
most delicate result — an escape whose vertical component was **−0.007 m/s**,
clearing check U3 by seven millimetres per second — was reproducible or a
coincidence of one flight.

**The level escape replicated; the branch selection did not get a second
observation.** The commanded velocity was `[1.308, −1.524, −0.026]` m/s: the
horizontal turn went the *other way* (west rather than east) and the vertical
component was again essentially zero. So "on this branch D2's escape is a level
turn, not a climb" now rests on two flights rather than one.

But the run VOIDs, and for the altitude reason again: the intruder settled
**1.6 m above** the ownship (elevation at detection **+9.16°** against the
passing run's −2.70°), the pair missed by 1.699 m, and there was no conflict.
Taking its altitude from the ownship's tracked altitude removed the *inversion*
seen at 76 m but not the settling time — at 100 m the intruder still has only
about twenty seconds, and PX4 does not always get there. **This is a live
weakness of the fixture, not of the law**, and it is the reason the hyperbola
PASS rests on a single flight.

Its first engagement cut an **ellipse**, at an approach bearing of 0.1°. That
does not contradict "the approach bearing selects the conic": the rule is
stated for a *collision course*, and with 1.6 m of vertical offset this was not
one.

## The reading

The runs in `..` were flown by the harness as it now stands. The history is
here: two VOIDs, both on V2, both fixture problems rather than results about
the law, and each followed by a staging change that was decided and written
down before the re-fly. **The criterion was never touched.** Nothing here is a
clean repeat of the 2026-07-31 hand-driven runs, and `results/aas/README.md`
says so.
