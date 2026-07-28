"""Rotation and vector helpers shared by the whole I-3DVO stack.

Sign conventions follow the code that actually flew (see DIVERGENCES in CLAUDE.md),
not the textbook forms. Do not "correct" them in isolation.

There is deliberately **no** inertial-to-body rotation here. Divergence D1: the
flown code built one, rotated the states through it, and then never used the
result (`vr_i = vr_b`, with the transpose commented out), so the entire law runs
in the NED inertial frame -- and that is the form the 25/27 flight tests
validate. Adding the transform back would silently change every number.
"""

import numpy as np


def Rx(angle):
    """Rotation about x, used to enter collision-avoidance-plane coordinates.

    This is Eq (2.12)'s `C_p_phi`. Note the +sin/-sin placement: it is the
    frame-rotation convention, the transpose of the vector-rotation one.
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


def inertial_to_body(roll, pitch, yaw):
    """NED inertial -> body rotation, from Euler angles in radians."""
    return Rz(-yaw) @ Ry(-pitch) @ Rx(-roll)


def elevation_azimuth(x_own, x_int):
    """Elevation `theta_oi` and azimuth `psi_oi`, from ownship to intruder.

    Section 2.1.1 calls these "the elevation and azimuth angles from the
    intruder to the ownship", but its own definition of `d_oi` in the same
    paragraph points from ownship to intruder, and Eq (2.4) is built on that.
    The direction used here is the one the rest of the thesis is consistent
    with, and the one that flew.

    Kept bit-for-bit as flown: plain `arctan` (not `arctan2`) and a negated
    delta_z. The lost quadrant when delta_x < 0 and the singularity at
    delta_x == 0 are real defects, recorded as divergences D8/D9 -- they are
    NOT fixed here because the 25/27 flight-test results were produced with
    them in place.
    """
    delta = np.asarray(x_int) - np.asarray(x_own)
    xy_norm = np.sqrt(delta[0] ** 2 + delta[1] ** 2)

    theta = np.arctan(-delta[2] / xy_norm)
    psi = np.arctan(delta[1] / delta[0])

    return theta, psi
