"""Table 3.4 as printed, and the map from its rows to the 2021 log directories.

Kept as data rather than prose so the audit in `ros2/../flight/audit_table_3_4.py`
compares against something transcribed once and checkable, and so a future
session never re-types it from the PDF.

`x_i` is the intruder's initial position **relative to the collision point**
[10, 0, 0] (Section 3.2, Table 3.3), which is exactly what the campaign used to
name its log directories -- `InitPos[13 -2  7]` is test 21. That coincidence is
what makes the audit possible at all.

Only tests 8-23 are covered here. Tests 1-7 were flown on 2021-08-12 and that
day's folders hold **only PX4 `.ulg` files**: the custom text logger was written
mid-campaign (commit `a35ffb9`, 2021-08-12), so there is no trace to audit and
Figures 3.6/3.7 -- which are test 5a/5b -- cannot be regenerated.
"""

import os

# (case, |v_o|, d_sens, x_i, v_i, sim_dmin, exp_dmin, outcome)
PRINTED = [
    ("8",   1, 10, (10, 4, -8),   (-1.0, -0.4, 0.8),  3.87, 3.79, "Pass"),
    ("9",   1, 10, (10, 6, -3),   (-1.0, -0.6, 0.3),  4.11, 2.96, "Pass"),
    ("10",  1, 10, (13, 3, 2),    (-1.3, -0.3, -0.2), 3.87, 5.11, "Pass"),
    ("11",  1, 8,  (14, 2, 1),    (-1.4, -0.2, -0.1), 2.71, 3.03, "Pass"),
    ("12",  1, 8,  (7, -3, -4),   (-0.7, 0.3, 0.4),   3.63, 4.02, "Pass"),
    ("13",  1, 5,  (10, 3, -5),   (-1.0, -0.3, 0.5),  2.15, 1.15, "Pass"),
    # Row 14's z is transcribed EXACTLY AS PRINTED and is deliberately not
    # "fixed": the flight flew -9 (trace and directory name both say so) while
    # the Gazebo run flew +9 and matches the printed `Sim d_min`, so the row
    # prints the simulation's geometry for both columns. The audit's
    # `printed_x_i -> recovered_x_i` column is what surfaces that; making the
    # two agree here would hide it. See results/flight_figures/README.md.
    ("14",  1, 5,  (8, -2, 9),    (-0.8, 0.2, -0.9),  1.80, 1.97, "Pass"),
    ("15",  1, 5,  (9, -2, 0),    (-0.9, 0.2, 0.0),   2.20, 2.19, "Pass"),
    ("16a", 1, 5,  (11, -5, 9),   (-1.1, 0.5, -0.9),  1.60, 0.97, "Fail"),
    ("16b", 1, 5,  (11, -5, 9),   (-1.1, 0.5, -0.9),  1.69, 1.84, "Pass"),
    ("17",  1, 4,  (14, 4, -6),   (-1.4, -0.4, 0.6),  1.70, 1.43, "Pass"),
    ("18",  1, 4,  (7, 0, -3),    (-0.7, 0.0, 0.3),   1.65, 1.36, "Pass"),
    ("19",  2, 15, (15, 3, -3),   (-3.0, -0.6, 0.6),  4.41, 4.55, "Pass"),
    ("20",  2, 15, (18, 15, -13), (-3.6, -3.2, 2.6),  3.73, 3.06, "Pass"),
    ("21",  2, 15, (13, -2, 7),   (-2.6, 0.4, -1.4),  4.34, 4.24, "Pass"),
    ("22",  2, 15, (15, 14, 7),   (-3.0, -2.8, -1.4), 4.05, 3.91, "Pass"),
    ("23a", 2, 9,  (11, 16, -20), (-2.2, -3.2, 4.0),  1.83, 2.55, "Pass"),
    ("23b", 2, 5,  (11, 16, -20), (-2.2, -3.2, 4.0),  1.02, 1.12, "Pass"),
    ("23c", 2, 3,  (11, 16, -20), (-2.2, -3.2, 4.0),  0.70, 0.47, "Fail"),
]

# Which recorded directory is which row. Timestamps disambiguate the repeats;
# the rules, in the order they were applied:
#
#   * 23a/b/c need no inference -- their directory names carry `dsens 9/5/3`,
#     matching Table 3.4's own column.
#   * 16a is the run the campaign annotated `- fail`, and Table 3.4 calls 16a
#     the failure. 16b is the other engaged run at that position. The third
#     `[11 -5 9]` directory is annotated "did not engage".
#   * Everywhere else, the directory the port reproduces exactly. The others at
#     the same position are annotated "no trigger" / "did not engage" /
#     "late trigger" / "triggered after" / "weird" by the campaign itself.
#
# Tests 11 and 18 are the two rows whose only directory does NOT reproduce under
# the port. Their traces are still real flight data, so `d_oi` is auditable;
# their diagnostics and VO curve are not, so they get no velocity-obstacle panel.
DIRECTORY = {
    "8":   "[10  4 -8]-2021-08-17 11:35:48.469444",
    "9":   "[10  6 -3]-2021-08-17 11:38:29.341366",
    "10":  "[13  3  2]-2021-08-17 11:41:27.389741",
    "11":  "[14  2  1]-2021-08-17 11:37:01.916413",
    "12":  "[ 7 -3 -4]-2021-08-17 11:37:19.767684",
    "13":  "[10  3 -5]-2021-08-17 11:36:30.310303",
    "14":  "[ 8 -2 -9]-2021-08-17 11:40:08.502451",
    "15":  "[ 9 -2  0]-2021-08-17 11:41:51.109753",
    "16a": "[11 -5  9]-2021-08-17 11:36:48.938718 - fail",
    "16b": "[11 -5  9]-2021-08-17 11:40:08.766570",
    "17":  "[14  4 -6]-2021-08-17 11:39:28.088185",
    "18":  "[ 7  0 -3]-2021-08-17 11:41:49.384491",
    "19":  "[15  3 -3]-2021-08-17 11:40:13.640383",
    "20":  "[ 18  15 -13]-2021-08-17 11:44:00.979218",
    "21":  "[13 -2  7]-2021-08-17 11:47:31.794969",
    "22":  "[15 14  7]-2021-08-17 11:36:35.782447",
    "23a": "[ 11  16 -20]-2021-08-17 11:39:03.294751 dsens 9",
    "23b": "[ 11  16 -20]-2021-08-17 11:42:01.762120 dsens 5",
    "23c": "[ 11  16 -20]-2021-08-17 11:36:03.478493 dsens 3",
}

# Recorded on 2021-08-17, engaged, and matching NO row of Table 3.4. Reported
# rather than dropped: the thesis tallies "27 flight tests of which 23 are
# unique", and this is the same class of gap as the undocumented August 5 day
# already recorded in CLAUDE.md.
UNTABULATED = {
    "[12  6  7]-2021-08-17 11:37:26.867091 pass": "engaged, annotated `pass`, reproduces exactly",
    "[12 -9  4]": "three directories, all annotated no/many triggers",
    "[ 6 -9  4]-2021-08-17 11:42:29.347398 no trigger": "annotated no trigger",
}

# Table 3.3: the scenario window, which is what `d_min` is defined over.
T_SCENARIO = {True: 12.0, False: 7.0}     # keyed on "test case is 1-18"


def scenario_seconds(case):
    """`t_scenario` for a case label: 12 s for tests 1-18, 7 s for 19-23."""
    return T_SCENARIO[int("".join(c for c in case if c.isdigit())) <= 18]


# The Gazebo runs in `Linux_Testing/Simulation results/IRIS`. Measured
# 2026-07-31: **these are Table 3.4's `Sim d_min` column** -- 18 of the 19 rows
# have a run at the matching initial position whose minimum separation agrees
# with the printed value to <= 0.01 m (23b is the exception, 0.973 against a
# printed 1.02). That had been an open question in CLAUDE.md, because the runs
# are dated 31 Aug - 3 Sep, *after* the flight campaign, and all need
# `buffer_rate = 2` where the flights need 1.
#
# Two rows have two candidate runs at the same initial position (tests 9 and
# 10). In both the printed value matches the LATER run, but two rows is no basis
# for a rule, so the audit prints both candidates and says the pick is circular
# rather than presenting it as derived. 23a/b/c carry `dsens` tags, as the
# flights do.
SIM_ROOT = os.path.join(
    os.path.dirname(os.path.abspath(__file__)), os.pardir, os.pardir,
    "TonySimulinkCode", "Linux_Testing", "Simulation results", "IRIS")

# Tests 9 and 10 each have a second Gazebo run at the same initial position,
# listed here rather than dropped: for those two rows the entry in
# `SIM_DIRECTORY` was chosen because it matches the printed value, which is
# circular, and the audit prints both candidates so the choice is visible.
SIM_AMBIGUOUS = {
    "9":  "[10  6 -3]-2021-09-03 13:05:35.475787",     # d_min 4.239 vs 4.108
    "10": "[13  3  2]-2021-09-03 13:16:02.095337",     # d_min 3.808 vs 3.869
}

SIM_DIRECTORY = {
    "8":   "[10  4 -8]-2021-09-03 13:03:09.289203",
    "9":   "[10  6 -3]-2021-09-03 13:09:25.040891",
    "10":  "[13  3  2]-2021-09-03 13:19:15.264754",
    "11":  "[14  2  1]-2021-09-03 13:21:26.847340",
    "12":  "[ 7 -3 -4]-2021-09-03 13:23:49.996045",
    "13":  "[10  3 -5]-2021-09-03 13:26:43.619460",
    "14":  "[ 8 -2  9]-2021-09-03 13:29:17.554381",
    "15":  "[ 9 -2  0]-2021-09-03 13:32:22.254754",
    "16a": "[11 -5  9]-2021-09-03 15:26:45.630369",
    "16b": "[11 -5  9]-2021-09-03 15:28:49.227775",
    "17":  "[14  4 -6]-2021-09-03 16:24:53.614509",
    "18":  "[ 7  0 -3]-2021-09-03 16:27:45.030175",
    "19":  "[15  3 -3]-2021-09-03 16:30:00.198907",
    "20":  "[ 18  15 -13]-2021-09-03 16:31:16.661326",
    "21":  "[13 -2  7]-2021-09-03 16:40:32.872715",
    "22":  "[15 14  7]-2021-09-03 16:55:59.559433",
    "23a": "[ 11  16 -20]-2021-09-03 17:01:56.653910 dsens9",
    "23b": "[ 11  16 -20]-2021-09-03 17:03:30.451012 dsens5",
    "23c": "[ 11  16 -20]-2021-09-03 17:04:25.781951 dsens 3",
}
