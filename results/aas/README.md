# AAS SITL encounters

Two sets, and they are different in kind. The first, below, is **three
hand-driven runs of 2026-07-31**, judged after the fact. The second is the
**scripted set of 2026-08-01** in `sitl/`, flown by `ros2/sitl_encounter.py`
against `SITL_CRITERION.md`, which was committed before any of them existed —
see `sitl/README.md`. The scope limit applies to both in full.

---

# Hand-driven encounters, 2026-07-31

Three runs of the Chapter 3 avoidance law inside the aerial-autonomy-stack on
this box: PX4 **v1.17.0** SITL + Gazebo, two x500 quads, NVIDIA GTX 1070,
`rpz = 1 m`, `d_sens = 10 m`, `buffer_rate = 1`, cruise 2 m/s, tracks at 1 Hz.

**None of this is a reproduction of Table 3.4**, and it must never be written up
as one. See the scope limit in `SPIKE_LOG.md`: `/tracks` is 1 Hz against
Chapter 3's 20 Hz, D8 and D12 are live and detected-rather-than-fixed, and these
are designed encounters, not a sampled population.

| run | staging | conic | turn | min sep, flown | min sep, unavoided |
|---|---|---|---|---|---|
| 1 | hand-repositioned intruder | ellipse | -0.865 rad (49.6 deg) | **4.16 m** | **0.57 m** |
| 2 | committed missions, station 10 m east | none -- gate closed | -- | 1.86 m | 1.86 m |
| 3 | committed missions, station 18 m east | ellipse | -0.960 rad (55.0 deg) | **4.25 m** | **0.66 m** |

Runs 1 and 3 are the result: a conflict that would have closed to 0.57 m and
0.66 m -- both inside the 1 m protected zone -- resolved to 4.16 m and 4.25 m.
Both cut an **ellipse**, the branch the 47 reproducible 2021 logs validate
bit-exactly; both turn above Eq (2.32)'s 45 deg floor; both preserve speed at
`k = 1` (`|v_target| = 2.003` and `2.002` m/s); and both escape upward, as D2
requires. Run 3 was flown from the committed mission files in the documented
order, with nothing done by hand but the trigger.

The "unavoided" column is the counterfactual: the ownship holds the velocity it
had when the intruder first came inside `d_sens`. The intruder never reacts --
it stands in for Chapter 3's virtual point mass -- so that is the whole
counterfactual. It is not exact to the digit shown: the ownship carries a small
vertical estimate bias at detection, which over the ~2.4 s to closest approach
is worth a few tens of centimetres. The conclusion does not turn on it; both
figures are well inside 1 m and both flown figures well outside.

**Run 2 is kept because it failed**, and how it failed is the most transferable
thing here. The re-plan gate compares `|v_target - v_measured|` against
Chapter 3's 0.25 m/s tolerance. PX4's vz estimate carried a **+0.257 m/s bias**
while the altitude was in fact flat to 2 cm, so the gate never opened and the
law never ran once through the whole encounter -- the only symptom being the
heartbeat logging "settling onto previous target" all the way in. Run 1's bias
was 0.15 and its gate opened. The flown and unavoided miss distances agree to
1 mm, which is the proof that the ownship never deviated. Run 2 also happens not
to be a protected-zone breach (1.86 m, because its intercept was aimed off a
stale 1 Hz track), so nothing collided -- but that is luck, not avoidance.

The gate now ignores z while the cruise leg holds altitude with a position
setpoint, because on that axis no velocity was commanded to converge onto.
`aas/scenario.py` carries the reasoning and `tests/test_aas.py` pins it.

## Files

- `runN_drone1.csv`, `runN_drone2.csv` -- PX4 local position at 100 Hz from
  `i3dvo_avoidance/record_state.py`, one per vehicle, trimmed to the encounter.
  Each carries its own `ref_lat/ref_lon/ref_alt`; the frames are per-vehicle and
  ~2 m apart, so they must be differenced through `aas.geodesy`.
- `runN_node.log` -- the avoidance node's own decisions, with the 50 Hz
  "out of range" lines stripped.
- `runN_*.json` -- output of `ros2/measure_encounter.py`.

Regenerate any row with:

    python3 ros2/measure_encounter.py results/aas/run3_drone1.csv \
        results/aas/run3_drone2.csv
