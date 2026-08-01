# What counts as a demonstration scenario

Written **before** the scenario sweep was run, on the pattern of
`results/chapter2/CRITERION.md`. The point is that "the ownship was on a
collision course and the algorithm dodged" is a falsifiable statement, and it
should be decided by a rule fixed in advance rather than by which picture looks
best.

Date fixed: 2026-08-01. Nothing below was edited after the first sweep ran.

## The construction being tested

Intruders fly **neutral missions**: each has a start waypoint, an end waypoint
and a constant cruise velocity, all fixed before the ownship is flown. No
intruder's trajectory is a function of the ownship's state at any time. This is
a third construction, alongside the two already in the module, and it is the one
that matches "other aircraft going about their own business":

| construction | intruder aimed at | in the paper |
|---|---|---|
| `scenario.sample_encounter` | a fixed collision point | §5, the benchmark that is not one |
| `stream.sample_stream` | the ownship's *live* velocity at spawn | §2, §6, converging traffic |
| `mission.*` (new) | its own waypoint, never the ownship | the new scenario suite |

## The rule

A named scenario qualifies as a demonstration only if **all** of the following
hold. They are checked mechanically, and a scenario that fails any of them is
reported as failing rather than re-tuned until it passes.

1. **Genuinely multi-intruder collision course.** With the avoidance law
   disabled — the ownship holding its initial velocity for the whole run — the
   separation to **at least two distinct intruders** falls below `r_pz = 1` m.
   One breach plus three fly-bys is a single-intruder encounter with scenery.
2. **The law clears it.** With the law enabled and re-planning every cycle, the
   separation to **every** intruder stays above `r_pz` for the whole run.
3. **Neutrality is structural, not incidental.** Every intruder's velocity is
   constant and was computed without reference to the ownship's state. Asserted
   in the test suite, not just in prose.
4. **More than one decision.** The law engages at **two or more distinct times**,
   or at least one cycle has **two or more obstacles binding at once**. A
   scenario resolved by a single turn is a pairwise encounter and the thesis's
   own law already handles it.

## What is reported per scenario

Per **intruder**, not per run: the minimum separation with the law disabled and
with it enabled, and the time of each. A table of `unavoided 0.42 m -> flown
1.51 m`, one row per intruder, is the deliverable — it is what makes the claim
checkable rather than illustrative.

Aggregates per scenario family, over seeds: collisions with the law on, with it
off, and under commit-once; the number of engagements; the largest turn.

## Selection among seeds

Seeds are scanned in ascending order from 0. Every seed that satisfies rules 1–4
is recorded. The exemplar drawn in the figures is the **lowest qualifying seed**,
with no tie-break needed and no aesthetic input. If a family produces no
qualifying seed within the scanned range, that is reported as a null result and
the family is kept in the paper with that stated.

## The measurement that could embarrass this work, stated in advance

The paper's §4 claims continuous re-planning is *structural*: committing to one
escape velocity fails in 79 % of two-intruder encounters. That was measured
against converging traffic, where each intruder is aimed at the velocity the
previous evasion produced. Neutral mission traffic does **not** re-aim, so the
mechanism is weaker and commit-once may do much better.

**If it does, the finding is that the claim needs a qualifier — it is not to be
buried, softened, or left unmeasured.** Commit-once is therefore run on every
mission scenario family, and its result is reported next to the converging-traffic
number whichever way it comes out.
