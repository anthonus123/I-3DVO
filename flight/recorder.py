"""Run logger, writing the 21-column format the 2021 campaign used.

The layout is preserved exactly so that old and new runs stay comparable and the
golden regression tests in `tests/` keep working:

    t | own_pos(3) | own_vel(3) | own_att(3) | int_pos(3) | int_vel(3)
      | d_oi | rpz | v_target(3)

Alongside it, `Results` holds [turn_upper, turn_lower, phi] and `VO` the 400
velocity-obstacle curve samples from the last engaged step -- the two files that
make a run reproducible after the fact.
"""

import datetime
import os

import numpy as np


class RunRecorder:
    """Accumulates one run in memory, then writes it as three text files."""

    def __init__(self, output_root, label):
        self.output_root = output_root
        self.label = label
        self.rows = []
        self.vo_curve = None
        self.diagnostics = None

    def add(self, t, own_pos, own_vel, own_att, int_pos, int_vel, d_oi, rpz,
            v_target):
        self.rows.append(np.hstack([t, own_pos, own_vel, own_att, int_pos,
                                    int_vel, d_oi, rpz, v_target]))

    def note_solution(self, solution):
        """Keep the last engaged solution -- that is what the campaign saved."""
        if not solution.engaged:
            return
        self.diagnostics = np.array([solution.turn_upper, solution.turn_lower,
                                     solution.phi])
        if solution.vo_curve is not None:
            self.vo_curve = solution.vo_curve

    def write(self):
        """Write the run to disk. Returns the directory, or None if empty."""
        if not self.rows:
            return None

        stamp = datetime.datetime.now().isoformat(sep=" ", timespec="microseconds")
        run_dir = os.path.join(self.output_root, f"{self.label}-{stamp}")
        os.makedirs(run_dir, exist_ok=True)

        np.savetxt(os.path.join(run_dir, f"InitPos{self.label}"),
                   np.vstack(self.rows))
        if self.diagnostics is not None:
            np.savetxt(os.path.join(run_dir, f"Results{self.label}"),
                       self.diagnostics)
        if self.vo_curve is not None:
            np.savetxt(os.path.join(run_dir, f"VO{self.label}"), self.vo_curve)

        return run_dir
