# What will count as explaining the Table 2.2 gap

**Written 2026-07-31, before the sweep was run.** Recorded first on purpose: a
sweep over controller settings against a handful of discrepant cells is a
fitting exercise, and *something* always lands closer. Fixing the acceptance
rule in advance is what keeps the answer a measurement.

## The gap, restated with the printed values treated as draws too

The regenerated table (`results/table_2_2.json`, 2026-07-27, `n_mc = 500`,
seed 20260727) was previously compared to Table 2.2 using a Wilson interval on
the measured side only. That is the wrong comparison: the thesis's numbers are
themselves 500-sample draws. Two-proportion tests, both sides at `n = 500`:

| cell | measured | printed | p | |
|---|---|---|---|---|
| 12 cells | — | — | — | **identical counts** |
| 3DVO-Dyn @ 4 m | 245 | 250 | 0.75 | agree |
| 3DVO-Dyn @ 6 m | 4 | 0 | 0.045 | not significant at Bonferroni 0.05/18 = 0.0028 |
| 3DVO-Kin @ 2 m | 26 | 10 | 0.0066 | not significant at Bonferroni |
| **I-3DVO @ 4 m** | 11 | 0 | 8.5e-4 | **real** |
| **I-3DVO @ 3 m** | 70 | 0 | 4.1e-18 | **real** |
| **I-3DVO @ 2 m** | 500 | 9 | 8.7e-212 | **real** |
| **3DVO-Dyn @ 3 m** | 493 | 343 | 1.4e-37 | **real** |

So **14 of 18 cells are consistent with the printed table**, and there are
**four** real discrepancies, not six. Three of the four are I-3DVO at short
sensing.

## The rule

An explanation is accepted only if **one** configuration, held fixed across the
whole table, brings all four discrepant cells into agreement *and* leaves the
fourteen that already agree still agreeing. Per-cell tuning is not an
explanation; it is a curve fit with four points and two knobs.

A configuration is "attested" if it appears in `main.m`, `initialization_MC.m`,
`ode4.m` or Table 2.1. An unattested configuration that works is still worth
reporting — that is exactly how D15 was found — but it must be labelled as a
setting nothing on disk supports.

## The outcomes that will be reported, whichever occurs

1. **A single attested configuration reproduces the table.** Then the port had
   it wrong and the correction is the result.
2. **A single unattested configuration reproduces it.** Then the archived
   scripts are again *near* rather than identical to what produced the numbers —
   the same finding as D6's buffer constant and M4/M7 — and the constant is
   named.
3. **No configuration in this family reproduces it.** Then the best achievable
   is reported with the physical reason, and the printed cells are stated as
   not reachable with the Table 2.1 cascade. **This is a claim about the
   thesis, so it needs the separate reachability evidence below, not just a
   failed sweep.**

## The reachability test, which is not a sweep

Whether I-3DVO's printed 9/500 at `d_sens = 2 m` is achievable *at all* is
decided by the ownship's transient, not by any tuning. At 2 m sensing the
ownship has roughly 1 s from detection to closest approach and needs about 1 m
of displacement, against a measured ~1 s velocity time constant. So the
kinematic ownship — zero transient, same law — is the ceiling. If the kinematic
ownship clears the cell and no dynamic setting comes near it, the cell is
unreachable with this controller family and outcome 3 is established by
physics rather than by exhaustion of a search.
