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

So the passing `baseline` alongside this directory is the *second* staging, and
it is not a clean repeat of the 2026-07-31 hand-driven run 3: the harness
changed between the two attempts. That is the honest reading and it is the one
`results/aas/README.md` gives.
