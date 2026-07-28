"""Encounter setup, from `initialization_MC.m` / `initialization_single.m`.

Section 2.4: ownship at [-10, 0, 0] m flying [1, 0, 0] m/s; intruder at
x_i in [10, 13], y_i and z_i in [-8, 8], with the velocity that puts it at the
origin in the same 10 s -- so the undisturbed pair always collides there.

The RNG is numpy's, not Matlab's, so individual encounters do not correspond to
the 2021 runs. Only ensemble statistics are comparable, which is all Table 2.2
reports.
"""

from dataclasses import dataclass, field

import numpy as np

TIME_TO_COLLISION = 10.0    # `timereq` = |x_0| / |v_0|


@dataclass
class Scenario:
    """One encounter, plus the integration settings of Section 2.4."""

    x_int: np.ndarray
    v_int: np.ndarray
    x_own: np.ndarray = field(default_factory=lambda: np.array([-10.0, 0.0, 0.0]))
    v_own: np.ndarray = field(default_factory=lambda: np.array([1.0, 0.0, 0.0]))
    t_final: float = 15.0
    t_step: float = 0.005

    @property
    def n_steps(self):
        """Steps in a run that survives to the end; `find_fails.m` counts these."""
        return int(round(self.t_final / self.t_step))


def sample_encounter(rng):
    """Draw one random intruder. Port of `initialization_MC.m`.

    Matlab drew sign and magnitude separately rather than sampling [-8, 8]
    directly -- same distribution bar an unreachable zero. Kept so the code
    reads against the original.
    """
    x_val = 3.0 * rng.random() + 10.0
    y_val = np.where(rng.integers(2) == 0, -1.0, 1.0) * (8.0 * rng.random())
    z_val = np.where(rng.integers(2) == 0, -1.0, 1.0) * (8.0 * rng.random())

    x_int = np.array([x_val, float(y_val), float(z_val)])
    return Scenario(x_int=x_int, v_int=-x_int / TIME_TO_COLLISION)
