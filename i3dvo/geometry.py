"""Rotation and vector helpers shared by the whole I-3DVO stack.

Sign conventions follow the code that actually flew (see DIVERGENCES in CLAUDE.md),
not the textbook forms. Do not "correct" them in isolation.
"""

import numpy as np


def Rx(angle):
    """Canonical rotation about x. Note the +sin/-sin placement: this is the
    frame-rotation (transpose of the vector-rotation) convention."""
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[1, 0, 0],
                     [0, c, s],
                     [0, -s, c]])


def Ry(angle):
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[c, 0, -s],
                     [0, 1, 0],
                     [s, 0, c]])


def Rz(angle):
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[c, -s, 0],
                     [s, c, 0],
                     [0, 0, 1]])


def cpm(v):
    """Cross-product matrix of a 3-vector."""
    return np.array([[0, -v[2], v[1]],
                     [v[2], 0, -v[0]],
                     [-v[1], v[0], 0]])


def inertial_to_body(roll, pitch, yaw):
    """NED inertial -> body rotation, from Euler angles in radians."""
    return Rz(-yaw) @ Ry(-pitch) @ Rx(-roll)


def elevation_azimuth(x_own, x_int):
    """Elevation and azimuth from ownship to intruder.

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
