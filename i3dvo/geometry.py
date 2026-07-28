"""Rotation and vector helpers shared by the whole I-3DVO stack.

Sign conventions follow the code that flew (see CLAUDE.md), not the textbook
forms. Do not "correct" them in isolation.

There is deliberately **no** inertial-to-body rotation here: per D1 the flown
code built one and never used the result, so the law runs NED-inertial. Adding
it back would silently change every number.
"""

import numpy as np


def Rx(angle):
    """Eq (2.12)'s `C_p_phi`, used to enter avoidance-plane coordinates.

    The +sin/-sin placement is the frame-rotation convention -- the transpose
    of the vector-rotation one.
    """
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[1, 0, 0],
                     [0, c, s],
                     [0, -s, c]])


def cpm(v):
    """Cross-product matrix of a 3-vector."""
    return np.array([[0, -v[2], v[1]],
                     [v[2], 0, -v[0]],
                     [-v[1], v[0], 0]])


def elevation_azimuth(x_own, x_int):
    """Elevation `theta_oi` and azimuth `psi_oi`, from ownship to intruder.

    Section 2.1.1 says "from the intruder to the ownship", contradicting its own
    `d_oi` and Eq (2.4); the direction here is the self-consistent one.

    Bit-for-bit as flown: plain `arctan` and a negated delta_z. The lost
    quadrant at delta_x < 0 and the singularity at delta_x == 0 are real
    defects (D8/D9), NOT fixed -- the flight results were produced with them.
    """
    delta = np.asarray(x_int) - np.asarray(x_own)
    xy_norm = np.sqrt(delta[0] ** 2 + delta[1] ** 2)

    theta = np.arctan(-delta[2] / xy_norm)
    psi = np.arctan(delta[1] / delta[0])

    return theta, psi
