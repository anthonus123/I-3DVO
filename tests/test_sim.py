"""Tests for the Chapter 2 port: controller, dynamics, integrator, scenario.

The Monte Carlo itself has no recorded golden data (`MC_results/` on disk holds
only empty directories), so these are property tests against the equations of
Sections 2.3-2.4 rather than a replay. `test_monte_carlo.py` covers the parts
that can be checked against Table 2.2 and Figure 2.10.
"""

import numpy as np
import pytest

from i3dvo.velocity_obstacle import Params
from sim.dynamics import (GRAVITY, INERTIA, MASS, STATE_DYN, STATE_KIN,
                          dynamic_derivative, kinematic_derivative,
                          rebuild_dcm, rotm_to_euler_xyz, thrust)
from sim.integrator import DYNAMIC, KINEMATIC, REPLAN_GATE, simulate
from sim.pid import PID, chapter2_gains
from sim.scenario import TIME_TO_COLLISION, Scenario, sample_encounter


def _rx(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def _ry(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def _rz(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


# --------------------------------------------------------------------------
# Attitude bookkeeping
# --------------------------------------------------------------------------

@pytest.mark.parametrize("angles", [
    (0.0, 0.0, 0.0),
    (0.3, -0.2, 0.5),
    (-1.1, 0.9, -2.0),
    (0.0, 1.2, 0.0),
])
def test_rotm_to_euler_xyz_round_trips(angles):
    """C = Rx(a) Ry(b) Rz(c) must be recovered exactly from the extracted angles.

    This is the easiest place in the whole port to introduce a silent sign
    error: `i3dvo.geometry.Rx` is the frame-rotation convention, the transpose
    of the one Matlab's `rotm2eul(C, 'XYZ')` assumes -- hence the local `_rx`,
    `_ry`, `_rz` below. A flipped sign here would degrade the controller
    without ever raising.
    """
    a, b, c = angles
    C = _rx(a) @ _ry(b) @ _rz(c)

    recovered = rotm_to_euler_xyz(C)
    rebuilt = _rx(recovered[0]) @ _ry(recovered[1]) @ _rz(recovered[2])

    assert np.linalg.norm(rebuilt - C) < 1e-12


def test_rebuild_dcm_is_column_major():
    """Matlab's `reshape(C(:,1:2), [6,1])` is column-major, not row-major."""
    C = _rx(0.4) @ _ry(-0.3) @ _rz(0.9)
    flat = np.reshape(C[:, 0:2], 6, order="F")

    assert np.allclose(flat[0:3], C[:, 0])
    assert np.allclose(flat[3:6], C[:, 1])
    assert np.allclose(rebuild_dcm(flat), C, atol=1e-12)


# --------------------------------------------------------------------------
# PID (PIDFunc.m)
# --------------------------------------------------------------------------

def test_pid_proportional_and_derivative():
    pid = PID(2.0, 0.0, 3.0, 0.1, 0, 1e9, -1e9)
    pid.setpoint = 1.0

    # first call: error 1, delta_error 1 -> 2*1 + 3*(1/0.1)
    assert pid.update(0.0) == pytest.approx(2.0 + 30.0)
    # second call: error 1 again, so delta_error is 0 and the D term vanishes
    assert pid.update(0.0) == pytest.approx(2.0)


def test_pid_clamps_output():
    pid = PID(100.0, 0.0, 0.0, 0.1, 0, 5.0, -4.0)
    pid.setpoint = 1.0
    assert pid.update(0.0) == 5.0
    pid.setpoint = -1.0
    assert pid.update(0.0) == -4.0


def test_pid_integral_windup_is_clamped():
    pid = PID(0.0, 1.0, 0.0, 1.0, 2.0, 1e9, -1e9)
    pid.setpoint = 1.0
    for _ in range(10):
        pid.update(0.0)
    assert pid.i_term == pytest.approx(2.0)


def test_pid_windup_zero_means_unbounded():
    """`Windup_max == 0` disables the clamp -- it is not a limit of zero."""
    pid = PID(0.0, 1.0, 0.0, 1.0, 0.0, 1e9, -1e9)
    pid.setpoint = 1.0
    for _ in range(10):
        pid.update(0.0)
    assert pid.i_term == pytest.approx(10.0)


def test_attitude_setpoints_lag_by_one_step():
    """`update_pids.m` sets the roll/pitch setpoints from the *previous* step's
    velocity-loop outputs. That one-sample delay is in the cascade that produced
    Table 2.2 -- it is not a transcription slip, and removing it changes the
    transient the Eq (2.32) heuristic exists to absorb."""
    controller = chapter2_gains(0.005, 10.0)
    v_target = np.array([1.0, 1.0, 0.0])

    controller.update(v_target, np.zeros(3), np.zeros(3))
    assert controller.roll.setpoint == 0.0      # vy output was still 0
    assert controller.pitch.setpoint == 0.0

    first_vy = controller.vy.output
    first_vx = controller.vx.output
    assert first_vy != 0.0

    controller.update(v_target, np.zeros(3), np.zeros(3))
    assert controller.roll.setpoint == first_vy
    assert controller.pitch.setpoint == -first_vx


def test_chapter2_gains_match_table_2_1():
    controller = chapter2_gains(0.005, 10.0)
    assert (controller.vx.k_p, controller.vx.k_i, controller.vx.k_d) == (7, 0, 2)
    assert (controller.vz.k_p, controller.vz.k_i, controller.vz.k_d) == (7, 0.01, 0.5)
    assert (controller.roll.k_p, controller.roll.k_d) == (10, 10)
    assert (controller.yaw.k_p, controller.yaw.k_d) == (10, 3)


def test_velocity_saturation_differs_between_columns():
    """Divergence D15: `main.m` gave I-3DVO +-3 m/s and 3DVO +-10 m/s on the
    velocity loops, while Table 2.1 prints +-10 for both. The two dynamic
    columns of Table 2.2 therefore differ by more than the algorithm."""
    assert chapter2_gains(0.005, 10.0).vz.out_max == 10.0
    assert chapter2_gains(0.005, 3.0).vz.out_max == 3.0


# --------------------------------------------------------------------------
# Dynamics (y_dot_dynamics_kinematics.m)
# --------------------------------------------------------------------------

def test_hover_is_an_equilibrium():
    """Level, still, zero controller output -> the feedforward exactly cancels g."""
    controller = chapter2_gains(0.005, 10.0)
    y = np.zeros(STATE_DYN)
    y[6:12] = np.reshape(np.identity(3)[:, 0:2], 6, order="F")

    dy = dynamic_derivative(y, controller)
    assert np.allclose(dy[3:6], 0.0, atol=1e-12)
    assert np.allclose(dy[12:15], 0.0, atol=1e-12)


def test_thrust_saturates_at_30_newtons():
    """Section 2.4: thrust saturation 30 N, and the props cannot push down."""
    assert thrust(np.identity(3), 1000.0) == 30.0
    assert thrust(np.identity(3), -1000.0) == 0.0
    assert thrust(np.identity(3), 0.0) == pytest.approx(MASS * GRAVITY)


def test_intruder_is_constant_velocity_in_both_models():
    controller = chapter2_gains(0.005, 10.0)

    y = np.zeros(STATE_DYN)
    y[6:12] = np.reshape(np.identity(3)[:, 0:2], 6, order="F")
    y[18:21] = [1.0, -2.0, 0.5]
    dy = dynamic_derivative(y, controller)
    assert np.allclose(dy[15:18], [1.0, -2.0, 0.5])
    assert np.allclose(dy[18:21], 0.0)

    y = np.zeros(STATE_KIN)
    y[9:12] = [1.0, -2.0, 0.5]
    dy = kinematic_derivative(y)
    assert np.allclose(dy[6:9], [1.0, -2.0, 0.5])
    assert np.allclose(dy[9:12], 0.0)


def test_angular_dynamics_use_the_spiri_inertia():
    """omega_dot = J^-1 (tau - omega x J omega), J = diag(2, 2, 4)."""
    controller = chapter2_gains(0.005, 10.0)
    controller.roll.output = -2.0       # torque is the negated PID output

    y = np.zeros(STATE_DYN)
    y[6:12] = np.reshape(np.identity(3)[:, 0:2], 6, order="F")

    dy = dynamic_derivative(y, controller)
    assert dy[12] == pytest.approx(2.0 / INERTIA[0, 0])


# --------------------------------------------------------------------------
# Scenario (initialization_MC.m)
# --------------------------------------------------------------------------

def test_sampled_encounter_collides_at_the_origin():
    rng = np.random.default_rng(3)
    for _ in range(50):
        scenario = sample_encounter(rng)
        assert 10.0 <= scenario.x_int[0] <= 13.0
        assert -8.0 <= scenario.x_int[1] <= 8.0
        assert -8.0 <= scenario.x_int[2] <= 8.0

        meeting = scenario.x_int + scenario.v_int * TIME_TO_COLLISION
        assert np.allclose(meeting, 0.0, atol=1e-12)

        own = scenario.x_own + scenario.v_own * TIME_TO_COLLISION
        assert np.allclose(own, 0.0, atol=1e-12)


def test_run_length_matches_find_fails():
    """`find_fails.m` calls a run a failure when it is shorter than T_f/T_s + 1
    saved states, i.e. exactly when the collision check broke the loop early."""
    assert Scenario(x_int=np.zeros(3), v_int=np.zeros(3)).n_steps == 3000


# --------------------------------------------------------------------------
# Integrator (ode4.m)
# --------------------------------------------------------------------------

def test_kinematic_ownship_tracks_the_target_instantly():
    """With the law disabled the kinematic ownship holds its initial velocity."""
    scenario = Scenario(x_int=np.array([500.0, 0.0, 0.0]),
                        v_int=np.zeros(3))
    run = simulate(scenario, Params(d_sens=0.0), model=KINEMATIC,
                   trajectory=True)

    assert not run.collided
    assert run.steps == scenario.n_steps
    assert run.engagements == 0
    final = run.states[-1]
    assert np.allclose(final[0:3], scenario.x_own + scenario.v_own * 15.0,
                       atol=1e-9)


def test_collision_terminates_the_run():
    """A head-on encounter with the law switched off must break early."""
    scenario = Scenario(x_int=np.array([10.0, 0.0, 0.0]),
                        v_int=np.array([-1.0, 0.0, 0.0]))
    run = simulate(scenario, Params(d_sens=0.0), model=KINEMATIC)

    assert run.collided
    assert run.steps < scenario.n_steps
    assert run.min_separation < 1.0


def test_dynamic_ownship_replans_at_most_once_per_run():
    """The `norm(v - v_target) < 1e-5` gate of `ode4.m` is tight enough that the
    dynamic ownship never re-settles inside a 15 s run once it has turned.

    So the dynamic columns of Table 2.2 measure a *single* commanded escape,
    with no correction as the geometry evolves. This is the Chapter 2 ancestor
    of the Eq (4.4) re-planning gate that CLAUDE.md records as throttling the RL
    agent, and it is reproduced rather than loosened.
    """
    rng = np.random.default_rng(7)
    engagements = []
    for _ in range(5):
        scenario = sample_encounter(rng)
        run = simulate(scenario, Params(d_sens=10.0), model=DYNAMIC)
        engagements.append(run.engagements)

    assert max(engagements) == 1
    assert min(engagements) == 1


def test_kinematic_ownship_replans_freely():
    """By contrast the kinematic ownship is snapped onto its target every step,
    so the gate is always satisfied and the law runs continuously."""
    rng = np.random.default_rng(7)
    scenario = sample_encounter(rng)
    run = simulate(scenario, Params(d_sens=10.0), model=KINEMATIC)
    assert run.replans == scenario.n_steps

    # The dynamic ownship is consulted freely up to its single engagement --
    # while disengaged the law returns the current velocity, so the gate is
    # trivially satisfied -- and never again once it has actually turned.
    dynamic = simulate(scenario, Params(d_sens=10.0), model=DYNAMIC)
    assert dynamic.engagements == 1
    assert dynamic.replans < scenario.n_steps


def test_replan_gate_constant_matches_ode4():
    assert REPLAN_GATE == 1e-5


def test_symmetric_head_on_degrades_instead_of_commanding_nan():
    """A perfectly level, perfectly head-on encounter has theta = psi = 0, so
    Eq (2.24)'s `arctan(cot(theta) sin(psi))` is 0/0 -- the hard limit of
    divergence D12. The law must report that it has no solution, not hand the
    vehicle a NaN velocity (the D14 failure mode).

    Probability zero in the Monte Carlo, since y and z are drawn continuously,
    but it is the exact geometry a head-on corridor encounter approaches.
    """
    scenario = Scenario(x_int=np.array([10.0, 0.0, 0.0]),
                        v_int=np.array([-1.0, 0.0, 0.0]))

    with np.errstate(invalid="ignore"):
        run = simulate(scenario, Params(d_sens=10.0), model=DYNAMIC)

    assert run.engagements == 0
    assert run.degenerate > 0
    assert run.collided
