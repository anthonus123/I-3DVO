# Chapter 3 figures regenerated, and Table 3.4 audited

Generated 2026-07-31 on this machine (Python 3.10.12, numpy 2.2.6,
matplotlib 3.10.9) from the August 2021 campaign's own logs in
`../TonySimulinkCode/Linux_Testing/`. Regenerate with:

    python3 -m flight.audit_table_3_4 --json results/flight_figures/table_3_4_audit.json
    python3 -m flight.plot_flight_tests

**What this is, and is not.** Nothing was re-flown and no thesis result was
reproduced. This recomputes Table 3.4's reported numbers *from the raw traces
the thesis itself recorded*, and replots the Chapter 3 figures from the same
data. It is an audit of the thesis's reporting against its own logs — which,
as far as `SPIKE_LOG.md` records, had not been done before.

## Coverage: test cases 8–23, which is 16 of the 23 unique tests

The Aug-17 log directories are named `InitPos[x_i]`, and `x_i` is Table 3.4's
own column (the intruder start *relative to the collision point*), so the
mapping from row to directory is direct. Tests 1–7 were flown 2021-08-12 and
that day's folders hold **only PX4 `.ulg` files** — the text logger was written
mid-campaign (commit `a35ffb9`) — so **Figures 3.6 and 3.7 cannot be
regenerated**: they are tests 5a/5b.

## Result 1 — Table 3.4's `Exp d_min` column checks out

**18 of 19 rows agree to ≤ 0.05 m**, most to ≤ 0.01 m. The one that does not is
**23c: 0.419 m measured against 0.47 m printed**. Both are below `r_pz`, so the
Fail outcome is unaffected.

**Both remaining gaps in this whole audit have the same explanation, and it is
not noise.** The printed value coincides with the sample *adjacent* to the
minimum, to 3 mm:

| | printed | samples around the minimum |
|---|---|---|
| 23c, flight | 0.47 | 0.694, **0.473**, `0.419`, 0.580 |
| 23b, Gazebo | 1.02 | 1.185, 1.030, `0.973`, **1.022** |

which is what an off-by-one in whatever extracted `d_min` would look like. It is
only *visible* on the 23 series: one sample either side of the minimum moves
`d_oi` by ≤ 0.021 m on tests 8–22, against 0.051 m for 23a, 0.084 m for 23b and
**0.160 m for 23c**, because those are the shortest sensing distances and the
fastest closing geometries. The same offset elsewhere would round away. Two rows
is not enough to call it systematic — 23a and flight-23b match exactly — so this
is offered as the mechanism that fits, not as a demonstrated one.

The falsifiable check passes: §3.3.1 defines failure as `d_oi < r_pz` and names
exactly two cases, and exactly two of the nineteen measured minima fall below
1 m — **16a and 23c**, the two the thesis names. Had a third appeared, the
directory selection or the window would have been wrong.

The scenario window (Table 3.3: 12 s for tests 1–18, 7 s for 19–23) turns out
not to matter: the minimum over the window equals the minimum over the full
trace in every one of the nineteen runs.

## Result 2 — the Gazebo runs *are* the `Sim d_min` column

Open in `CLAUDE.md` until now, because those runs are dated 31 Aug – 3 Sep,
*after* the campaign, and need `buffer_rate = 2` where the flights need 1.
Measured: **18 of 19 rows** have a Gazebo run at the matching initial position
whose `d_min` agrees with the printed `Sim d_min` to ≤ 0.01 m (23b is the
exception: 0.973 against 1.02, and see the off-by-one note above). Two rows
(tests 9 and 10) have two candidate runs at the same position; in both the
printed value matches the later run, but two rows is no basis for a rule, so
the audit prints both candidates and flags the pick as circular rather than
presenting it as derived.

## Result 3 — §3.3.3's explanation of failure 16a is confirmed exactly

The thesis attributes 16a's failure to wind drift breaking the velocity
obstacle's symmetry, quoting a centroid offset about `y^φ = 0` of −0.4 m for
16a against 0.14 m for 16b. Recomputed from the logged VO curves:

| case | VO centroid `y^φ` | thesis | turn angle | `\|turn\|/(π/2)` |
|---|---|---|---|---|
| 16a | **−0.397 m** | −0.4 | −1.404 rad | 0.894 |
| 16b | **+0.144 m** | 0.14 | −1.055 rad | 0.672 |

§3.3.4's claim about 23c — "the turn angle is already quite close to the
maximum allowable turn angle which is π/2" — is likewise confirmed, and now
quantified: 23c's turn is **95.5 %** of π/2, against 75.3 % for 23b, which is
exactly the margin the section says 23b had and 23c did not.

| case | turn angle | `\|turn\|/(π/2)` | VO centroid `y^φ` |
|---|---|---|---|
| 23a | −0.992 rad | 0.631 | +0.394 m |
| 23b | −1.182 rad | 0.753 | −0.025 m |
| 23c | −1.499 rad | **0.955** | −0.683 m |

## Three discrepancies found, none of which changes a result

1. **§3.3.3 swaps `φ` between 16a and 16b.** The text reads "the angle between
   optimal plane and the x-y plane … is 0.367 rad for experiment 16a and
   0.902 rad for experiment 16b". The logs give **0.902 for 16a and 0.367 for
   16b**. The labelling is not in doubt: the 16a directory is the one the
   campaign annotated `- fail`, its `d_min` of 0.963 matches the 0.97 printed
   against 16a, and its VO centroid of −0.397 matches the −0.4 the same
   paragraph attributes to 16a. Three independent identifiers agree, so it is
   the `φ` pair that is transposed.
2. **Table 3.4 row 14 prints the wrong sign on `x_i`'s z component.** The table
   gives `x_i = [8, −2, 9]`, `v_i = [−0.8, 0.2, −0.9]`. The flown trace starts
   the intruder at `[7.95, −2.0, **−9.0**]`, and the directory is named
   `[ 8 -2 -9]`. The *Gazebo* run for the same row is named `[ 8 -2  9]` and
   matches the printed `Sim d_min`. So for test 14 the experiment and the
   simulation flew opposite vertical offsets, and the table prints the
   simulation's geometry for both columns. Both `d_min` values still match, so
   nothing downstream moves.
3. **A successful flight appears in no row of Table 3.4.**
   `[12  6  7]-2021-08-17 11:37:26.867091 pass` engaged, was annotated `pass`
   by the campaign, and reproduces bit-exactly under the port — but `[12, 6, 7]`
   is not a row. Two further positions (`[12 -9 4]`, `[6 -9 4]`) appear only as
   "no trigger" / "no data" directories. This bears on the "27 flight tests of
   which 23 are unique" tally and is the same class as the undocumented
   August 5 day already recorded in `CLAUDE.md`.

## The figures

| file | thesis counterpart |
|---|---|
| `fig_3_8_velocity.png` | 3.8 — velocity response, 16a/16b + Gazebo |
| `fig_3_9_separation.png` | 3.9 — separation, 16a/16b + Gazebo |
| `fig_3_10_trajectory.png` | 3.10 — top-down view, 16a/16b |
| `fig_3_11_vo.png` | 3.11 — velocity obstacle, 16a/16b |
| `fig_3_12_velocity.png` | 3.12 — velocity response, 23a/b/c |
| `fig_3_13_separation.png` | 3.13 — separation, 23a/b/c |
| `fig_3_14_vo.png` | 3.14 — velocity obstacle, 23a/b/c |
| `table_3_4_audit.png` | *(none)* — measured vs printed `Exp d_min` |
| `unfigured_cases_separation.png` | *(none)* — the twelve cases with no published figure |

Two caveats on the figures themselves:

- **3.10 is not the same picture.** The thesis plots latitude/longitude on a
  satellite basemap; the traces carry local NED only, so the regenerated
  version is north–east in metres. Same trajectory, different projection, no
  basemap.
- **The VO panels plot the logged `VO` file, not a recomputation.**
  `tests/test_golden_flight.py` already establishes that the port reproduces
  those 400 samples to 1e-9, so redrawing them from the port would prove
  nothing new and would quietly turn a data plot into a model plot.

The last twelve cases have no published counterpart — Chapter 3 shows figures
only for 5a/5b, 16a/16b and 23a/b/c — so `unfigured_cases_separation.png` is
new presentation of old data, not a comparison.
