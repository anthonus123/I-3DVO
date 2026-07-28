"""Ownship and intruder models, ported from `y_dot_*_kinematics.m`.

Section 2.3, two ownship models as in `main.m`:

* **kinematic** (`3DVO-Kin-Own`) -- point mass, takes the commanded velocity
  instantaneously. 12 states.
* **dynamic** (`3DVO-Dyn-Own`, `I-3DVO-Dyn-Own`) -- rigid body under the
  Table 2.1 cascade. 21 states.

The intruder is constant-velocity in both. Vehicle is the Section 2.4 Spiri:
1 kg, inertias (2, 2, 4) kg-m^2, thrust saturated at 30 N.
"""

import numpy as np

from i3dvo.geometry import cpm

STATE_KIN = 12      # [x(3) v(3) x_int(3) v_int(3)]
STATE_DYN = 21      # [x(3) v(3) C[:, :2](6) omega(3) x_int(3) v_int(3)]

MASS = 1.0
INERTIA = np.diag([2.0, 2.0, 4.0])
GRAVITY = 9.81
THRUST_MAX = 30.0


def rebuild_dcm(c_red_flat):
    """Rebuild the full DCM from its first two columns.

    Only two are integrated; the third is their cross product, which keeps the
    DCM on SO(3) without renormalising. Matlab's reshape is column-major.
    """
    c_red = np.reshape(c_red_flat, (3, 2), order="F")
    c_3 = cpm(c_red[:, 0]) @ c_red[:, 1]
    return np.column_stack((c_red, c_3))


def rotm_to_euler_xyz(C):
    """Matlab `rotm2eul(C, 'XYZ')`: angles of the decomposition C = Rx@Ry@Rz.

    Written out, not composed from `i3dvo.geometry.Rx` -- that is the
    frame-rotation convention, and building C from it would give this C's
    transpose and silently flip two of the three feedback signs.
    """
    pitch = np.arcsin(np.clip(C[0, 2], -1.0, 1.0))
    roll = np.arctan2(-C[1, 2], C[2, 2])
    yaw = np.arctan2(-C[0, 1], C[0, 0])
    return np.array([roll, pitch, yaw])


def thrust(C, vz_output):
    """Collective thrust. Matlab `t_controller`.

    `0.5*(trace(C) - 1)` is the axis-angle cosine, so hover thrust is scaled up
    as the vehicle tilts. Floored at 0 -- the props cannot push down.
    """
    tilt = 0.5 * (np.trace(C) - 1.0)
    t_b = MASS * GRAVITY / tilt + vz_output
    return min(max(t_b, 0.0), THRUST_MAX)


def kinematic_derivative(y, controller=None):
    """12-state model: both vehicles are constant-velocity point masses.

    The ownship's velocity is not integrated -- the integrator overwrites it
    with the commanded target each step. Hence the "instant response" case.
    """
    dy = np.zeros(STATE_KIN)
    dy[0:3] = y[3:6]
    dy[6:9] = y[9:12]
    return dy


def dynamic_derivative(y, controller):
    """21-state model: rigid-body ownship under the Table 2.1 cascade.

    Controller outputs are held fixed across all four RK stages and advance once
    per step, making this a discrete controller at the 0.005 s step.
    """
    v = y[3:6]
    C = rebuild_dcm(y[6:12])
    omega = y[12:15]
    v_int = y[18:21]

    t_b = thrust(C, controller.vz.output)
    tau = controller.torque

    d_v = np.array([0.0, 0.0, -GRAVITY]) + C.T @ np.array([0.0, 0.0, 1.0]) * t_b / MASS
    d_C = -cpm(omega) @ C
    d_omega = np.linalg.solve(INERTIA, tau - cpm(omega) @ INERTIA @ omega)

    dy = np.zeros(STATE_DYN)
    dy[0:3] = v
    dy[3:6] = d_v
    dy[6:12] = np.reshape(d_C[:, 0:2], 6, order="F")
    dy[12:15] = d_omega
    dy[15:18] = v_int
    return dy
