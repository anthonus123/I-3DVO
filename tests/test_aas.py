"""The aerial-autonomy-stack bridge: geodesy, track resolution, engagement policy.

Everything under test here is ROS-free, so this suite runs on a box with no ROS 2,
no Gazebo and no PX4 -- the same arrangement as `tests/test_rl_scenario.py`.
"""

import numpy as np
import pytest

from aas import (MAX_PROPAGATION_S, AvoidanceBridge, Track, geodetic_to_ned,
                 nearest_intruder, precondition_reason, regime_reason, to_ned)
from i3dvo import Params

# Montreal, roughly: a mid-latitude reference where the geoid offset is large
# enough that a datum mistake would show.
REF = (45.5019, -73.5674, 30.0)


def track(id_, lat, lon, alt, v=(0.0, 0.0, 0.0)):
    return Track(id=id_, lat_deg=lat, lon_deg=lon, alt_m=alt,
                 v_ned=np.array(v, dtype=float))


# -- geodesy --------------------------------------------------------------

def test_reference_point_maps_to_origin():
    assert np.allclose(geodetic_to_ned(*REF, *REF), np.zeros(3), atol=1e-9)


# Positions are differenced in ECEF, whose magnitudes are ~6.4e6 m, so float64
# leaves about a millimetre of rounding. GeographicLib::LocalCartesian, which
# AAS itself uses, works the same way. Tolerances below are set accordingly --
# tightening them would be asserting precision that does not exist.
GEODESY_TOL_M = 1e-3


def test_north_east_down_axes_have_the_right_signs():
    north = geodetic_to_ned(REF[0] + 0.001, REF[1], REF[2], *REF)
    assert north[0] > 0 and abs(north[1]) < GEODESY_TOL_M

    east = geodetic_to_ned(REF[0], REF[1] + 0.001, REF[2], *REF)
    assert east[1] > 0 and abs(east[0]) < GEODESY_TOL_M

    # Higher altitude is *less* down.
    up = geodetic_to_ned(REF[0], REF[1], REF[2] + 10.0, *REF)
    assert up[2] == pytest.approx(-10.0, abs=GEODESY_TOL_M)


def test_one_arcsecond_of_latitude_is_about_thirty_metres():
    """A scale check against the standard 30.9 m/arcsec at mid latitude."""
    ned = geodetic_to_ned(REF[0] + 1.0 / 3600.0, REF[1], REF[2], *REF)
    assert ned[0] == pytest.approx(30.9, abs=0.2)


def test_a_common_altitude_datum_offset_cancels():
    """Why AMSL-vs-ellipsoidal does not matter within one autopilot type.

    `escape_velocity` only ever uses `x_int - x_own`, so shifting every altitude
    and the reference by the same geoid offset leaves the relative geometry
    untouched. This is the claim `aas/tracks.py` makes; here it is measured.
    """
    geoid = -30.0  # roughly Montreal's geoid height

    own = geodetic_to_ned(45.5030, -73.5674, 50.0, *REF)
    intruder = geodetic_to_ned(45.5040, -73.5660, 55.0, *REF)

    shifted_ref = (REF[0], REF[1], REF[2] + geoid)
    own_s = geodetic_to_ned(45.5030, -73.5674, 50.0 + geoid, *shifted_ref)
    intruder_s = geodetic_to_ned(45.5040, -73.5660, 55.0 + geoid, *shifted_ref)

    assert np.allclose(intruder - own, intruder_s - own_s, atol=GEODESY_TOL_M)


# -- track resolution -----------------------------------------------------

def test_track_velocity_is_passed_through_unconverted():
    """DroneObs velocities are already NED; only the position needs converting."""
    state = to_ned(track(2, REF[0], REF[1], REF[2], v=(1.0, -2.0, 0.5)), REF)
    assert np.allclose(state.velocity, [1.0, -2.0, 0.5])


def test_stale_tracks_are_dead_reckoned_forward():
    state = to_ned(track(2, REF[0], REF[1], REF[2], v=(4.0, 0.0, 0.0)), REF, age_s=0.5)
    assert state.position[0] == pytest.approx(2.0, abs=1e-6)


def test_propagation_is_clamped_so_a_dead_track_cannot_run_away():
    far = to_ned(track(2, REF[0], REF[1], REF[2], v=(4.0, 0.0, 0.0)), REF, age_s=60.0)
    assert far.position[0] == pytest.approx(4.0 * MAX_PROPAGATION_S, abs=1e-6)


def test_nearest_intruder_skips_the_ownship_track():
    """The ownship appears in /tracks too, and is the closest thing to itself."""
    states = [to_ned(track(1, REF[0], REF[1], REF[2]), REF),
              to_ned(track(2, REF[0] + 0.0001, REF[1], REF[2]), REF),
              to_ned(track(3, REF[0] + 0.0010, REF[1], REF[2]), REF)]

    chosen = nearest_intruder(np.zeros(3), states, own_id=1)
    assert chosen.id == 2


def test_no_intruder_when_the_ownship_is_the_only_track():
    states = [to_ned(track(1, REF[0], REF[1], REF[2]), REF)]
    assert nearest_intruder(np.zeros(3), states, own_id=1) is None


# -- the validated-regime guard -------------------------------------------

def test_the_designed_encounter_is_inside_the_regime():
    """Intruder ahead with an elevation offset: what the 2021 campaign flew."""
    assert regime_reason(np.zeros(3), np.array([10.0, 2.0, -3.0])) is None


def test_a_level_encounter_is_rejected_as_singular():
    """D12: `optimal_plane` divides by sin(theta), so this plane is arbitrary."""
    reason = regime_reason(np.zeros(3), np.array([10.0, 2.0, 0.0]))
    assert reason is not None and "D12" in reason


def test_an_intruder_behind_is_rejected_for_a_lost_quadrant():
    """D8: plain arctan(dy/dx) cannot tell ahead from behind."""
    reason = regime_reason(np.zeros(3), np.array([-10.0, 2.0, -3.0]))
    assert reason is not None and "D8" in reason


def test_an_intruder_directly_overhead_is_rejected():
    reason = regime_reason(np.zeros(3), np.array([0.0, 0.0, -5.0]))
    assert reason is not None


def test_the_guard_fires_before_i3dvo_can_divide_by_zero():
    """The guard must catch what would otherwise be a RuntimeWarning.

    `filterwarnings = ["error::RuntimeWarning"]` in pyproject.toml turns numpy's
    divide-by-zero into a failure, so this asserts the ordering is right: the
    bridge never reaches `escape_velocity` with a degenerate geometry.
    """
    bridge = AvoidanceBridge(Params(rpz=1.0, d_sens=20.0), velocity_tolerance=np.inf)

    # delta_x == 0 exactly: arctan(dy/dx) would divide by zero.
    intruder = to_ned(track(2, REF[0], REF[1], REF[2]), REF)
    intruder = type(intruder)(id=2, position=np.array([0.0, 8.0, -2.0]),
                              velocity=np.array([0.0, -2.0, 0.0]))

    decision = bridge.update(np.zeros(3), np.array([2.0, 0.0, 0.0]), intruder)
    assert not decision.engaged


# -- preconditions --------------------------------------------------------

def test_an_intruder_inside_the_protected_zone_is_a_precondition_failure():
    """Below rpz the cone algebra takes the square root of a negative number."""
    params = Params(rpz=1.0, d_sens=10.0)
    reason = precondition_reason(np.zeros(3), np.array([2.0, 0.0, 0.0]),
                                 np.array([0.5, 0.0, 0.0]),
                                 np.zeros(3), params)
    assert reason is not None and "protected zone" in reason


def test_a_stationary_ownship_is_a_precondition_failure():
    params = Params(rpz=1.0, d_sens=10.0)
    reason = precondition_reason(np.zeros(3), np.zeros(3),
                                 np.array([5.0, 0.0, -1.0]),
                                 np.zeros(3), params)
    assert reason is not None and "stationary" in reason


def test_matched_velocities_are_a_precondition_failure():
    params = Params(rpz=1.0, d_sens=10.0)
    v = np.array([2.0, 0.0, 0.0])
    reason = precondition_reason(np.zeros(3), v, np.array([5.0, 0.0, -1.0]), v, params)
    assert reason is not None and "relative velocity" in reason


# -- the engagement policy ------------------------------------------------

OWN_VELOCITY = np.array([2.0, 0.0, 0.0])


def head_on(distance=8.0, elevation=-0.5, closing=4.0):
    """An intruder exactly on a collision course from ahead.

    The elevation offset has to sit in a narrow band to be a useful test case:
    above ~2 deg or `regime_reason` rejects it as singular (D12), but much more
    than the cone's half-angle (~7 deg here) and the two simply miss, so the
    imminence test never fires. `elevation = -0.5 m` at 8 m is 3.6 deg.

    The velocity is solved for rather than guessed, so the relative velocity
    lies exactly along the line of sight.
    """
    from aas.tracks import TrackState

    position = np.array([distance, 0.0, elevation])
    line_of_sight = position / np.linalg.norm(position)

    return TrackState(id=2, position=position,
                      velocity=OWN_VELOCITY - closing * line_of_sight)


def test_no_track_holds_the_current_velocity():
    bridge = AvoidanceBridge(Params(d_sens=10.0))
    decision = bridge.update(np.zeros(3), OWN_VELOCITY, None)

    assert not decision.engaged
    assert decision.reason == "no track"
    assert np.allclose(decision.velocity, [2.0, 0.0, 0.0])


def test_a_hovering_ownship_is_put_on_its_cruise_leg():
    """Without this the AAS encounter cannot happen at all, and says nothing.

    The mission hands over to offboard while the ownship hovers, and the node is
    the only thing publishing setpoints from then on. Seeding the held target
    from the *measured* velocity would command a hover: the intruder would pass
    by, no precondition would fail, and every log line would read "out of
    range". The cruise vector is what carries the ownship into the encounter.
    """
    bridge = AvoidanceBridge(Params(d_sens=10.0), cruise_velocity=[2.0, 0.0, 0.0])
    decision = bridge.update(np.zeros(3), np.zeros(3), None)

    assert np.allclose(decision.velocity, [2.0, 0.0, 0.0])

    # And the gate correctly refuses to re-solve until PX4 has caught up with
    # it -- holding the cruise, not the hover.
    still_slow = bridge.update(np.zeros(3), [0.5, 0.0, 0.0], head_on())
    assert not still_slow.engaged
    assert "settling" in still_slow.reason
    assert np.allclose(still_slow.velocity, [2.0, 0.0, 0.0])


def test_without_a_cruise_the_bridge_still_adopts_the_measured_velocity():
    """The default is unchanged, so `flight/`-style callers are unaffected."""
    bridge = AvoidanceBridge(Params(d_sens=10.0))
    decision = bridge.update(np.zeros(3), np.zeros(3), None)

    assert np.allclose(decision.velocity, np.zeros(3))


def test_a_distant_intruder_is_out_of_range():
    bridge = AvoidanceBridge(Params(d_sens=5.0))
    decision = bridge.update(np.zeros(3), OWN_VELOCITY, head_on(20.0))

    assert not decision.engaged
    assert "out of range" in decision.reason


def test_a_close_head_on_intruder_produces_a_turn():
    bridge = AvoidanceBridge(Params(rpz=1.0, d_sens=10.0), velocity_tolerance=np.inf)
    decision = bridge.update(np.zeros(3), OWN_VELOCITY, head_on())

    assert decision.engaged
    assert decision.solution.conic in ("ellipse", "hyperbola", "plane")
    assert np.all(np.isfinite(decision.velocity))


def test_the_escape_preserves_speed_when_no_speed_up_was_needed():
    """The law rotates the velocity; gain k scales it only in the short-sensing
    branch, so an unengaged gain must leave the speed alone."""
    bridge = AvoidanceBridge(Params(rpz=1.0, d_sens=10.0), velocity_tolerance=np.inf)
    decision = bridge.update(np.zeros(3), OWN_VELOCITY, head_on())

    assert decision.solution.gain >= 1
    expected = 2.0 * decision.solution.gain
    assert np.linalg.norm(decision.velocity) == pytest.approx(expected, rel=1e-9)


def test_the_replan_gate_holds_the_target_until_the_vehicle_settles():
    """The Chapter 3 gate, and the lever CLAUDE.md flags in Chapters 2 and 4."""
    bridge = AvoidanceBridge(Params(rpz=1.0, d_sens=10.0), velocity_tolerance=0.25)

    engaged = bridge.update(np.zeros(3), OWN_VELOCITY, head_on())
    assert engaged.engaged

    # Still far from the commanded target: must not re-solve.
    held = bridge.update(np.zeros(3), OWN_VELOCITY, head_on())
    assert not held.engaged
    assert "settling" in held.reason
    assert np.allclose(held.velocity, engaged.velocity)


def test_an_infinite_tolerance_replans_every_cycle():
    bridge = AvoidanceBridge(Params(rpz=1.0, d_sens=10.0), velocity_tolerance=np.inf)

    bridge.update(np.zeros(3), OWN_VELOCITY, head_on())
    again = bridge.update(np.zeros(3), OWN_VELOCITY, head_on())
    assert again.engaged


def test_the_held_target_is_never_nan():
    """D14 is fixed rather than reproduced, and the bridge must not undo that.

    Closing all the way in crosses into the hyperbolic short-sensing branch,
    where `hyperbola_bounding_lines` can take `arccos` out of domain. That is
    exactly the D14 path: the law returns a degenerate solution, and the bridge
    must hold the previous target rather than hand NaN to PX4. numpy's warnings
    are silenced locally, as the other short-sensing tests do, because here they
    are the expected signal rather than a defect.
    """
    np.seterr(all="ignore")
    bridge = AvoidanceBridge(Params(rpz=1.0, d_sens=10.0), velocity_tolerance=np.inf)

    conics = set()
    for distance in np.linspace(9.5, 1.5, 60):
        decision = bridge.update(np.zeros(3), OWN_VELOCITY, head_on(distance))
        assert np.all(np.isfinite(decision.velocity))
        if decision.solution is not None:
            conics.add(decision.solution.conic)

    # Measured, not assumed: a symmetric head-on sweep is hyperbolic throughout.
    # That is the branch CLAUDE.md records as having no golden-log coverage at
    # all, so if the geometry ever stops reaching it, this test has quietly
    # stopped covering the short-sensing path.
    assert conics == {"hyperbola"}


def offset_encounter(distance, lateral, vertical=0.5, closing=4.0):
    """The shipped mission's geometry: intruder ahead, below, and offset."""
    from aas.tracks import TrackState

    horizontal = np.sqrt(max(distance ** 2 - vertical ** 2 - lateral ** 2, 0.01))
    position = np.array([horizontal, lateral, vertical])
    line_of_sight = position / np.linalg.norm(position)

    return TrackState(id=2, position=position,
                      velocity=OWN_VELOCITY - closing * line_of_sight)


def test_lateral_offset_is_what_selects_the_conic():
    """Why `ros2/missions/` offsets the intruder's track 2 m east.

    A perfectly symmetric head-on encounter cuts a hyperbola -- the branch with
    no golden-log coverage. A lateral offset cuts an ellipse, which is what all
    47 reproducible 2021 runs cut, and is why those runs are named like
    `InitPos[13 -2 7]`. The shipped mission depends on this, so it is pinned
    here: if the classifier changes, the mission stops exercising the branch it
    was designed to exercise.
    """
    np.seterr(all="ignore")
    params = Params(rpz=1.0, d_sens=10.0)

    def conics_over_sweep(lateral):
        seen = set()
        for distance in np.linspace(9.0, 3.0, 25):
            bridge = AvoidanceBridge(params, velocity_tolerance=np.inf)
            decision = bridge.update(np.zeros(3), OWN_VELOCITY,
                                     offset_encounter(distance, lateral))
            assert decision.engaged
            seen.add(decision.solution.conic)
        return seen

    assert conics_over_sweep(0.0) == {"hyperbola"}
    assert conics_over_sweep(2.0) == {"ellipse"}


def test_the_shipped_mission_geometry_stays_inside_the_regime():
    """0.5 m vertical and 2 m lateral must hold the guard from d_sens inwards.

    The elevation band is the tight constraint: too little and D12's guard
    rejects it, too much and the encounter is not a conflict at all. Measured
    here across the whole engagement rather than argued from the comment in the
    mission YAML.
    """
    np.seterr(all="ignore")
    bridge = AvoidanceBridge(Params(rpz=1.0, d_sens=10.0), velocity_tolerance=np.inf)

    for distance in np.linspace(9.0, 3.0, 25):
        intruder = offset_encounter(distance, lateral=2.0)
        assert regime_reason(np.zeros(3), intruder.position) is None

        decision = bridge.update(np.zeros(3), OWN_VELOCITY, intruder)
        assert decision.engaged
        assert np.all(np.isfinite(decision.velocity))


# -- staging an encounter: what the first SITL run got wrong ---------------
#
# The three tests below are the substance of 2026-07-31. The shipped missions
# flew a straight southbound pass offset 2 m laterally from the ownship's
# track, and it never engaged the law at any range -- a silent non-event, the
# same class as the shared-altitude and QoS defects caught before it. The tests
# above did not catch it because `offset_encounter` builds a *collision course*
# at every distance: it puts the offset in the POSITION and then aims the
# velocity down the line of sight. The mission put the offset in the TRACK.

def straight_pass(distance, lateral, vertical=0.5, own_speed=2.0, int_speed=2.0):
    """Two constant headings, antiparallel, offset laterally. Not a conflict."""
    from aas.tracks import TrackState

    horizontal = np.sqrt(max(distance ** 2 - vertical ** 2 - lateral ** 2, 0.01))

    return TrackState(id=2, position=np.array([horizontal, lateral, vertical]),
                      velocity=np.array([-int_speed, 0.0, 0.0]))


def test_a_lateral_offset_pass_never_engages_however_close_it_looks():
    """The defect that would have made the first SITL run a silent no-op.

    A 2 m lateral offset reads as a near miss and is not one: the two pass at
    `hypot(2, 0.5) = 2.06 m`, twice the protected zone, and the imminence test
    is false at every range from `d_sens` inwards. The ownship cruises straight
    through, every log line reading "not imminent", and nothing anywhere says
    the encounter did not happen.
    """
    np.seterr(all="ignore")
    params = Params(rpz=1.0, d_sens=10.0)

    for distance in np.linspace(9.5, 3.0, 30):
        bridge = AvoidanceBridge(params, velocity_tolerance=np.inf)
        decision = bridge.update(np.zeros(3), OWN_VELOCITY,
                                 straight_pass(distance, lateral=2.0))
        assert not decision.engaged
        assert decision.reason == "not imminent"


def test_a_straight_pass_that_does_engage_is_one_that_would_have_collided():
    """And then it is a hyperbola, so a straight pass cannot exercise Chapter 3.

    Sweeping the offset shows the boundary sits exactly at the protected zone:
    a straight pass engages the law only when it would have breached `rpz`, and
    every such pass cuts a HYPERBOLA -- the branch with no golden-log coverage.
    So no straight-pass geometry gives both a real conflict and the branch the
    47 reproducible 2021 runs validate. That is why the mission flies a
    collision course instead.
    """
    np.seterr(all="ignore")
    params = Params(rpz=1.0, d_sens=10.0)

    for lateral in (0.25, 0.5, 0.75):
        conics = set()
        for distance in np.linspace(9.5, 3.0, 20):
            bridge = AvoidanceBridge(params, velocity_tolerance=np.inf)
            decision = bridge.update(np.zeros(3), OWN_VELOCITY,
                                     straight_pass(distance, lateral))
            if decision.engaged:
                conics.add(decision.solution.conic)

        assert np.hypot(lateral, 0.5) < params.rpz     # it is a breach, and
        assert conics == {"hyperbola"}                 # it is the uncovered branch


def collision_course_pass(bearing_deg, vertical=0.5, speed=2.0, time_to_meet=20.0):
    """Both aircraft on straight constant-speed tracks that intersect.

    This is the 2021 campaign's geometry -- `InitPos[13 -2 7]` is an off-axis
    start with the velocity that closes on the ownship -- and the one
    `i3dvo_intruder_run` reproduces by solving the intercept from live tracks.
    Unlike `offset_encounter`, the intruder is not re-aimed at each range: it
    flies one straight line, as a real aircraft on a reposition does.

    `bearing_deg` is the angle between the intruder's track and the ownship's
    reversed heading, so 0 is a pure head-on. Yields `(range, TrackState)` from
    `d_sens` inwards.
    """
    from aas.tracks import TrackState

    bearing = np.radians(bearing_deg)
    direction = np.array([-np.cos(bearing), -np.sin(bearing), 0.0])
    velocity = speed * direction
    # The ownship is at the origin at t=0 and at `meet` at `time_to_meet`; the
    # intruder is 0.5 m below it there and reaches it at the same moment.
    meet = OWN_VELOCITY * time_to_meet + np.array([0.0, 0.0, vertical])
    start = meet - velocity * time_to_meet

    for t in np.linspace(0.0, time_to_meet, 400):
        own = OWN_VELOCITY * t
        intruder = start + velocity * t
        yield float(np.linalg.norm(intruder - own)), own, TrackState(
            id=2, position=intruder, velocity=velocity)


def test_the_approach_bearing_selects_the_conic_on_a_collision_course():
    """Head-on is a hyperbola all the way in; ~15 deg opens as the validated ellipse.

    Two facts, both measured here rather than argued:

    - **Bearing, not miss distance, selects the branch.** A pure head-on
      collision course cuts a hyperbola at every range. Off-axis, the section
      opens as an ellipse -- what all 47 reproducible 2021 runs cut.
    - **A converging encounter passes through BOTH branches.** The cone
      half-angle is `arcsin(rpz / d_oi)`, so it widens as the two close, and
      the plane that cut one nappe at 10 m cuts both further in. At 15 deg the
      switch is at ~6.7 m. An encounter is not "an ellipse encounter"; it is an
      ellipse until it is not, and the sensing distance decides how much of
      each the law ever sees.

    Pinned because `ros2/missions/i3dvo_intruder.yaml` places its station for
    this and `i3dvo_intruder_run` reports which branch it expects before it
    fires.
    """
    np.seterr(all="ignore")
    params = Params(rpz=1.0, d_sens=10.0)

    def conics_inward(bearing_deg):
        """Conic at each range from `d_sens` inwards, in order."""
        sequence = []
        for distance, own, intruder in collision_course_pass(bearing_deg):
            if distance > params.d_sens or distance <= params.rpz:
                continue
            bridge = AvoidanceBridge(params, velocity_tolerance=np.inf)
            bridge.v_target = OWN_VELOCITY.copy()
            decision = bridge.update(own, OWN_VELOCITY, intruder)
            assert decision.engaged, f"not engaged at {distance:.2f} m"
            if not sequence or sequence[-1][0] != decision.solution.conic:
                sequence.append((decision.solution.conic, distance))
        return sequence

    assert [conic for conic, _ in conics_inward(0.0)] == ["hyperbola"]

    off_axis = conics_inward(15.0)
    assert [conic for conic, _ in off_axis] == ["ellipse", "hyperbola"]
    assert 6.0 < off_axis[1][1] < 7.5      # the switch, at ~6.7 m


# -- the intercept solver -------------------------------------------------

def test_intercept_meets_a_crossing_target_at_equal_speed():
    """The equal-speed case is the normal one and is linear, not quadratic."""
    from aas.encounter import intercept_time

    delta = np.array([40.0, -12.0])          # target 40 m north, 12 m west
    v_target = np.array([0.0, 2.0])          # ...running east at 2 m/s
    t = intercept_time(delta, v_target, 2.0)

    assert t is not None
    assert np.linalg.norm(delta + v_target * t) == pytest.approx(2.0 * t, rel=1e-9)


def test_intercept_is_none_when_the_target_outruns_the_chaser():
    from aas.encounter import intercept_time

    # Directly ahead and running away faster than we can close.
    assert intercept_time(np.array([10.0, 0.0]), np.array([5.0, 0.0]), 2.0) is None


def test_approach_bearing_is_zero_head_on_and_grows_off_axis():
    from aas.encounter import approach_bearing

    own_velocity = np.array([2.0, 0.0])
    meet = np.array([40.0, 0.0])

    assert approach_bearing(np.array([80.0, 0.0]), meet, own_velocity) == pytest.approx(0.0)
    assert approach_bearing(np.array([80.0, 40.0]), meet, own_velocity) == pytest.approx(45.0)


# -- the re-plan gate and the axis that is not velocity-controlled ---------

def test_the_gate_ignores_z_while_the_cruise_holds_altitude():
    """A vz estimate bias must not be able to veto the whole avoidance law.

    Measured in SITL 2026-07-31: with the cruise holding altitude flat to 2 cm
    over 30 s, PX4 still reported `vz ~ +0.25 m/s`. Against Chapter 3's 0.25 m/s
    velocity tolerance that closed the re-plan gate for an entire designed
    collision -- the law never ran, and the only sign was the heartbeat logging
    "settling onto previous target" all the way in. On the run before it the
    bias was 0.15 and the gate opened. Whether the law executes cannot be
    decided by estimator bias on an axis nobody commanded a velocity on.
    """
    np.seterr(all="ignore")
    bridge = AvoidanceBridge(Params(rpz=1.0, d_sens=10.0),
                             velocity_tolerance=0.25,
                             cruise_velocity=[2.0, 0.0, 0.0])

    assert bridge.gates_horizontally_only()      # the cruise is holding z

    biased = np.array([2.0, 0.0, 0.26])          # horizontally exact, vz biased
    decision = bridge.update(np.zeros(3), biased,
                             offset_encounter(8.0, lateral=2.0))

    assert decision.engaged, "a vz estimate bias closed the gate"


def test_the_gate_watches_z_again_once_the_law_has_turned():
    """After the first turn z IS commanded as a velocity, so it counts again.

    The escape velocity's vertical component is contribution #3; once it is
    being flown, a vertical error is a real tracking error and re-planning
    before it has settled is exactly what the gate exists to prevent.
    """
    np.seterr(all="ignore")
    bridge = AvoidanceBridge(Params(rpz=1.0, d_sens=10.0),
                             velocity_tolerance=0.25,
                             cruise_velocity=[2.0, 0.0, 0.0])

    engaged = bridge.update(np.zeros(3), np.array([2.0, 0.0, 0.0]),
                            offset_encounter(8.0, lateral=2.0))
    assert engaged.engaged
    assert not bridge.gates_horizontally_only()

    # Vertically far from the escape velocity it just commanded: hold.
    settling = bridge.update(np.zeros(3), bridge.v_target - np.array([0.0, 0.0, 0.4]),
                             offset_encounter(7.0, lateral=2.0))
    assert not settling.engaged
    assert settling.reason == "settling onto previous target"


def test_the_gate_can_be_left_watching_all_three_axes():
    """The faithful Chapter 3 form is still reachable, for comparison runs."""
    np.seterr(all="ignore")
    bridge = AvoidanceBridge(Params(rpz=1.0, d_sens=10.0),
                             velocity_tolerance=0.25,
                             cruise_velocity=[2.0, 0.0, 0.0],
                             cruise_holds_altitude=False)

    decision = bridge.update(np.zeros(3), np.array([2.0, 0.0, 0.26]),
                             offset_encounter(8.0, lateral=2.0))

    assert not bridge.gates_horizontally_only()
    assert not decision.engaged
    assert decision.reason == "settling onto previous target"
