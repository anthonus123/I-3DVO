"""Score one SITL encounter against `results/aas/SITL_CRITERION.md`.

The criterion was written and committed before this file existed and before any
of the three scenarios was flown. This is the mechanical application of it, so
that a run is judged by a rule fixed in advance rather than by whoever reads
the trajectory afterwards -- the same arrangement as `sim/table_2_2.py` against
`results/chapter2/CRITERION.md`.

Inputs are all plain data: the measurement dictionary from
`ros2/measure_encounter.py`, the parsed node log from `aas.decisions`, and the
few facts only the harness can know (did the overlay hash match, what bearing
did the intruder announce). Nothing here imports ROS, docker or numpy-heavy
machinery, so `tests/test_sitl.py` scores the committed artifacts offline.

Four outcomes, and the third and fourth are not the same thing:

- **VOID**   -- the conditions for testing anything were not met (V1-V4).
- **FAIL**   -- a check the scenario requires did not hold.
- **PASS**   -- everything the scenario requires held.
- **RECORDED** -- the scenario does not require an engagement and none
  occurred. `gate_3axis` is the case: its prediction has no good side, so a run
  that never engages is a result, not a failure.
"""

from dataclasses import dataclass, field

import numpy as np

VOID, FAIL, PASS, RECORDED = "VOID", "FAIL", "PASS", "RECORDED"

# Chapter 3's re-plan tolerance, tests 19-23 (`CLAUDE.md`, reproduction config).
VELOCITY_TOLERANCE = 0.25
# U2's allowance on the speed-preservation check, m/s.
SPEED_TOLERANCE = 0.05
# U5: how much better than the counterfactual the flown miss must be, m.
MIN_IMPROVEMENT_M = 1.0
# V4: how closely PX4 must have tracked the commanded cruise, m/s.
CRUISE_TOLERANCE = 0.25


@dataclass(frozen=True)
class Scenario:
    """One row of the criterion, plus how the harness stages it.

    Staging and scoring live in one object deliberately: they were separated in
    an earlier draft and the mission file and the expected conic immediately
    disagreed. Neither field imports anything, so `aas/` stays ROS-free.
    """

    name: str
    purpose: str
    intruder_mission: str
    expected_conic: str = None          # None: the branch is not prescribed
    engagement_required: bool = True
    bearing_range_deg: tuple = (0.0, 90.0)
    cruise_speed: float = 2.0
    rpz: float = 1.0
    node_params: dict = field(default_factory=dict)


SCENARIOS = {
    "baseline": Scenario(
        name="baseline",
        purpose="the control: the branch the 47 golden logs validate, from committed files",
        intruder_mission="i3dvo_intruder.yaml",
        expected_conic="ellipse",
        bearing_range_deg=(11.0, 90.0),
    ),
    "gate_3axis": Scenario(
        name="gate_3axis",
        purpose="Next item 2: the faithful three-axis re-plan gate, a falsifiable prediction",
        intruder_mission="i3dvo_intruder.yaml",
        expected_conic=None,
        engagement_required=False,
        bearing_range_deg=(11.0, 90.0),
        node_params={"cruise_holds_altitude": False},
    ),
    "hyperbola": Scenario(
        name="hyperbola",
        purpose="Next item 3: the short-sensing branch, which has no golden-log coverage",
        intruder_mission="i3dvo_intruder_headon.yaml",
        expected_conic="hyperbola",
        bearing_range_deg=(0.0, 8.0),
    ),
}


@dataclass(frozen=True)
class Check:
    id: str
    ok: bool
    detail: str


@dataclass(frozen=True)
class Verdict:
    outcome: str
    checks: tuple
    reported: dict

    def failures(self):
        return [c for c in self.checks if not c.ok]

    def as_dict(self):
        return {
            "outcome": self.outcome,
            "checks": [{"id": c.id, "ok": c.ok, "detail": c.detail} for c in self.checks],
            "reported": self.reported,
        }


def _voids(scenario, measurement, overlay_verified, bearing_deg):
    """V1-V4. Returns the checks; any that is not ok makes the run VOID."""
    checks = [Check("V1", bool(overlay_verified),
                    "source manifest inside the containers "
                    f"{'matches' if overlay_verified else 'DOES NOT match'} the host")]

    if measurement is None:
        checks.append(Check("V3", False, "no encounter measured: the two never "
                                         "closed inside d_sens, or a log is unreadable"))
        return checks

    lo, hi = scenario.bearing_range_deg
    if bearing_deg is None:
        checks.append(Check("V3", False, "the intruder never announced an approach "
                                         "bearing: the intercept solve was refused"))
    else:
        inside = lo <= bearing_deg <= hi
        checks.append(Check("V3", inside,
                            f"approach bearing {bearing_deg:.1f} deg, "
                            f"required {lo:.0f}-{hi:.0f} deg for {scenario.name}"))

    unavoided = measurement["min_separation_unavoided_m"]
    checks.append(Check("V2", unavoided < scenario.rpz,
                        f"counterfactual minimum separation {unavoided:.3f} m "
                        f"against rpz {scenario.rpz:.2f} m"))

    cruise = measurement["ownship_speed_before_detect_m_s"]
    checks.append(Check("V4", abs(cruise - scenario.cruise_speed) <= CRUISE_TOLERANCE,
                        f"ownship flew {cruise:.3f} m/s over the 5 s before detection "
                        f"against a commanded {scenario.cruise_speed:.2f} m/s"))

    return checks


def _universals(scenario, measurement, log):
    """U1-U6. U2-U5 are vacuous, and are reported as such, if nothing engaged."""
    checks = [Check("U1", not log.commanded_nan(),
                    "no non-finite component in any commanded velocity (D14)")]

    first = log.first_engagement()
    if first is None:
        checks.append(Check("U2", True, "no engagement: speed preservation not applicable"))
        checks.append(Check("U3", True, "no engagement: escape direction not applicable"))
        checks.append(Check("U4", True, "no engagement: flown separation not scored"))
        checks.append(Check("U5", True, "no engagement: improvement not scored"))
    else:
        expected = first.gain * scenario.cruise_speed
        checks.append(Check("U2", abs(first.speed() - expected) <= SPEED_TOLERANCE,
                            f"|v_target| {first.speed():.4f} m/s against k={first.gain:g} "
                            f"x cruise {scenario.cruise_speed:.2f} = {expected:.2f} m/s"))
        checks.append(Check("U3", first.climbs(),
                            f"escape down-component {first.v_target[2]:+.3f} m/s "
                            f"({'climb' if first.climbs() else 'DESCENT'}), D2"))

        flown = measurement["min_separation_flown_m"]
        unavoided = measurement["min_separation_unavoided_m"]
        checks.append(Check("U4", flown > scenario.rpz,
                            f"flown minimum separation {flown:.3f} m "
                            f"against rpz {scenario.rpz:.2f} m"))
        checks.append(Check("U5", flown - unavoided >= MIN_IMPROVEMENT_M,
                            f"improvement {flown - unavoided:+.3f} m over the "
                            f"counterfactual, required >= {MIN_IMPROVEMENT_M:.1f} m"))

    unattributed = log.unattributed_holds()
    checks.append(Check("U6", not unattributed,
                        "every held cycle carries a reason aas.scenario can emit"
                        if not unattributed else f"unattributable holds: {unattributed}"))

    return checks


def _gate_prediction(measurement, log):
    """The `gate_3axis` prediction of the criterion, and whether it is falsified.

    Written before the run: with z in the gate, whether the law executes at all
    is decided by PX4's vz estimate bias against the 0.25 m/s tolerance.
    """
    error = measurement["gate_error_3axis_at_detect_m_s"]
    predicted = error < VELOCITY_TOLERANCE
    observed = log.engaged()

    return {
        "gate_error_3axis_at_detect_m_s": error,
        "gate_error_2axis_at_detect_m_s": measurement["gate_error_2axis_at_detect_m_s"],
        "velocity_tolerance_m_s": VELOCITY_TOLERANCE,
        "predicted_engagement": predicted,
        "observed_engagement": observed,
        "prediction_falsified": predicted != observed,
        # A mismatch is only evidence about the gate if nothing else was
        # holding the law at detection; the reader needs the reasons to judge.
        "hold_families": log.hold_families(),
    }


def _reported(scenario, measurement, log, bearing_deg):
    """Everything the run measured, scored or not."""
    first = log.first_engagement()
    reported = {
        "scenario": scenario.name,
        "purpose": scenario.purpose,
        "approach_bearing_deg": bearing_deg,
        "engaged": log.engaged(),
        "conic": None if first is None else first.conic,
        # Reported, never scored -- see the criterion. The turn angle is here
        # against Eq (2.32)'s 45 deg floor and the gain against contribution 2,
        # and `conics` is the only place a mid-encounter branch crossing would
        # show, since the checks look at the first engagement.
        "conics": [engagement.conic for engagement in log.engagements],
        "turn_angle_deg": (None if first is None
                           else round(float(np.degrees(abs(first.turn_angle_rad))), 2)),
        "gain": None if first is None else first.gain,
        "degenerate_solves": sum(1 for h in log.holds if h.family == "degenerate"),
        "d12_rejections": len(log.d12_elevations_deg()),
    }

    if measurement is None:
        return reported

    reported.update({
        "min_separation_flown_m": measurement["min_separation_flown_m"],
        "min_separation_unavoided_m": measurement["min_separation_unavoided_m"],
        "altitude_drift_before_detect_m": measurement["altitude_drift_before_detect_m"],
        "elevation_at_detect_deg": measurement["elevation_at_detect_deg"],
        "vz_estimate_bias_m_s": measurement["vz_estimate_bias_m_s"],
    })
    if scenario.name == "gate_3axis":
        reported["gate_prediction"] = _gate_prediction(measurement, log)

    return reported


def score(scenario, measurement, log, overlay_verified, bearing_deg):
    """Apply the criterion. `scenario` is a `Scenario`; `log` a `DecisionLog`."""
    voids = _voids(scenario, measurement, overlay_verified, bearing_deg)
    reported = _reported(scenario, measurement, log, bearing_deg)

    # A VOID still reports everything it measured. It did not, once, and the
    # cost was immediate: the first `gate_3axis` run voided on V2 and the
    # verdict recorded only the scenario name -- discarding the gate error,
    # the altitude drift and the elevation, which are the three numbers that
    # say *which* mechanism voided it. A run that tested nothing still
    # measured something.
    if any(not c.ok for c in voids):
        return Verdict(VOID, tuple(voids), reported)

    checks = list(voids) + _universals(scenario, measurement, log)

    if scenario.expected_conic is not None:
        conic = None if log.first_engagement() is None else log.first_engagement().conic
        checks.append(Check("S1", conic == scenario.expected_conic,
                            f"conic at first engagement {conic!r}, "
                            f"required {scenario.expected_conic!r}"))

    if scenario.engagement_required and not log.engaged():
        checks.append(Check("S0", False, "the law never engaged, and this scenario "
                                         "requires an engagement"))
        return Verdict(FAIL, tuple(checks), reported)

    if any(not c.ok for c in checks):
        return Verdict(FAIL, tuple(checks), reported)

    return Verdict(PASS if log.engaged() else RECORDED, tuple(checks), reported)
