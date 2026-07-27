"""Velocity-obstacle geometry: the cone, the buffer, and the imminence test.

Thesis Chapter 2, Section 2.1. Equation numbers refer to the thesis PDF.
"""

from dataclasses import dataclass

import numpy as np

from .geometry import elevation_azimuth


@dataclass(frozen=True)
class Params:
    """I-3DVO tuning parameters. Defaults are the flight-test values (Table 3.2)."""

    rpz: float = 1.0            # protected-zone radius [m]
    d_sens: float = 10.0        # sensing distance [m]
    n_vertices: int = 100       # vertices used to draw the conic section
    buffer_rate: float = 2.0    # intruder turn-rate allowance w [rad/s]
    buffer_dt: float = 0.1      # buffer horizon delta_t [s]
    max_gain: int = 50          # cap on the speed-up gain k (divergence D10)


@dataclass(frozen=True)
class Cone:
    """The velocity obstacle around an intruder, in the ownship frame."""

    theta: float        # elevation to intruder
    psi: float          # azimuth to intruder
    d_vo: float         # Eq (2.1)
    r_vo: float         # Eq (2.2)
    alpha_vo: float     # opening half-angle, Eq (2.3)
    D_vo: np.ndarray    # symmetry-axis vector, Eq (2.4)
    d_oi: float         # ownship-intruder separation


def cone(x_own, x_int, params):
    """Build the collision cone. Eqs (2.1)-(2.4)."""
    x_own = np.asarray(x_own, dtype=float)
    x_int = np.asarray(x_int, dtype=float)

    d_oi = np.linalg.norm(x_int - x_own)
    theta, psi = elevation_azimuth(x_own, x_int)

    rpz = params.rpz
    d_vo = (d_oi ** 2 - rpz ** 2) / d_oi
    r_vo = rpz * np.sqrt(d_oi ** 2 - rpz ** 2) / d_oi
    alpha_vo = np.arctan(r_vo / d_vo)

    # Divergence D9: z-component is -sin(theta) where Eq (2.4) prints +sin(theta).
    # It pairs with the negated delta_z in elevation_azimuth; the two cancel.
    D_vo = d_vo * np.array([np.cos(theta) * np.cos(psi),
                            np.cos(theta) * np.sin(psi),
                            -np.sin(theta)])

    return Cone(theta=theta, psi=psi, d_vo=d_vo, r_vo=r_vo,
                alpha_vo=alpha_vo, D_vo=D_vo, d_oi=d_oi)


def buffer_velocity(c, v_int, params):
    """Inflate the obstacle to tolerate an intruder turning at `buffer_rate`.

    Returns the buffered (v_int, D_vo, d_vo). This step is in the flown code but
    is not documented in the thesis, and the Matlab header lists it as a TODO
    (divergence D6). It is retained because it was active during the flight tests.
    """
    v_int = np.asarray(v_int, dtype=float)

    r_vi = np.linalg.norm(v_int) * np.sqrt(
        2 * (1 - np.cos(params.buffer_rate * params.buffer_dt)))
    v_buffered = v_int - r_vi * c.D_vo / (c.d_vo * np.sin(c.alpha_vo))

    D_vo = c.D_vo + (v_int - v_buffered)
    d_vo = np.linalg.norm(D_vo)

    return v_buffered, D_vo, d_vo


def is_collision_imminent(x_own, x_int, v_own, v_int, alpha_vo, d_oi, d_sens):
    """Eq (2.5): is the relative velocity inside the collision cone, and is the
    intruder close enough to matter?

    Divergence D7: the flown code compares |cos| against |cos(alpha_vo)|, so it
    also fires when the relative velocity points *away* from the intruder. The
    thesis states the signed form.
    """
    D_oi = np.asarray(x_int) - np.asarray(x_own)
    v_rel = np.asarray(v_own) - np.asarray(v_int)

    c_theta = np.dot(v_rel, D_oi) / (np.linalg.norm(v_rel) * d_oi)

    return bool(abs(c_theta) > abs(np.cos(alpha_vo)) and d_oi < d_sens)
