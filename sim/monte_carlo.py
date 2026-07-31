"""The Table 2.2 Monte Carlo: collisions vs sensing distance, three columns.

Section 2.4.1. Each cell is `n_mc` encounters at one sensing distance under one
(model, method) pair:

    3DVO-Kin-Own      kinematic ownship, twelve-plane search   (Jenie [27])
    3DVO-Dyn-Own      dynamic ownship,   twelve-plane search
    I-3DVO-Dyn-Own    dynamic ownship,   optimal-plane search  (this thesis)

All three columns at one sensing distance share the same encounters. Matlab
redrew per column; pairing reduces the variance of the column *difference*,
which is what the table is read for.

Nothing here compares against the printed thesis numbers -- per CLAUDE.md's
validation gate, this module's output *is* the baseline.
"""

from dataclasses import dataclass, replace

import numpy as np

from .integrator import DYNAMIC, KINEMATIC, REPLAN_GATE, simulate
from .scenario import sample_encounter
from .velocity_obstacle import METHOD_OPTIMAL, METHOD_TWELVE

SENSING_DISTANCES = (10.0, 8.0, 6.0, 4.0, 3.0, 2.0)

COLUMNS = (
    ("3DVO-Kin-Own", KINEMATIC, METHOD_TWELVE),
    ("3DVO-Dyn-Own", DYNAMIC, METHOD_TWELVE),
    ("I-3DVO-Dyn-Own", DYNAMIC, METHOD_OPTIMAL),
)


@dataclass
class Cell:
    """One (sensing distance, column) result."""

    column: str
    d_sens: float
    n_mc: int
    collisions: int
    degenerate_runs: int        # runs where the law failed to solve at least once
    gain_runs: int              # runs that commanded a speed-up (k > 1)
    min_clearance: float        # tightest miss among the runs that did NOT collide;
                                # None when every run in the cell collided

    @property
    def rate(self):
        return self.collisions / self.n_mc

    @property
    def wilson_interval(self):
        """95% Wilson score interval on the collision rate.

        Wilson, not normal-approximation: most cells sit at or near zero, where
        the normal interval is meaningless.
        """
        z = 1.959963984540054
        n, p = self.n_mc, self.rate
        denom = 1 + z ** 2 / n
        centre = (p + z ** 2 / (2 * n)) / denom
        half = z * np.sqrt(p * (1 - p) / n + z ** 2 / (4 * n ** 2)) / denom
        return max(0.0, centre - half), min(1.0, centre + half)


def run_cell(d_sens, column, n_mc, params, seed, replan_gate=REPLAN_GATE,
             velocity_saturation=None):
    """Run one cell. `seed` fixes the encounter sequence, shared across columns.

    `velocity_saturation` is None by default, which keeps `main.m`'s per-method
    values (D15: 3 m/s for I-3DVO, 10 for the baseline). Pass a number to hold
    both columns at the same limit -- the knob D15 records as mattering more
    than the algorithm does.
    """
    name, model, method = column
    rng = np.random.default_rng(seed)
    cell_params = replace(params, d_sens=d_sens)

    collisions = 0
    degenerate_runs = 0
    gain_runs = 0
    # Only successful runs carry a meaningful closest approach: a collided run
    # stops the instant it crosses rpz, so its minimum is always ~rpz.
    min_clearance = np.inf

    for _ in range(n_mc):
        scenario = sample_encounter(rng)
        run = simulate(scenario, cell_params, method=method, model=model,
                       replan_gate=replan_gate,
                       velocity_saturation=velocity_saturation)

        collisions += int(run.collided)
        degenerate_runs += int(run.degenerate > 0)
        gain_runs += int(run.max_gain > 1)
        if not run.collided:
            min_clearance = min(min_clearance, run.min_separation)

    return Cell(column=name, d_sens=d_sens, n_mc=n_mc, collisions=collisions,
                degenerate_runs=degenerate_runs, gain_runs=gain_runs,
                min_clearance=None if np.isinf(min_clearance)
                else float(min_clearance))


def cell_jobs(n_mc, params, seed, sensing_distances=SENSING_DISTANCES,
              columns=COLUMNS, replan_gate=REPLAN_GATE,
              velocity_saturation=None):
    """Every (d_sens, column) pair, with the per-distance seed each one needs.

    Columns at one distance share a seed and so see the same encounters;
    distances differ, so the table is not six repetitions of one sample.
    """
    for i, d_sens in enumerate(sensing_distances):
        for column in columns:
            yield (d_sens, column, n_mc, params, seed + i, replan_gate,
                   velocity_saturation)


def format_table(cells, sensing_distances=SENSING_DISTANCES, columns=COLUMNS):
    """Render the results in the shape of Table 2.2."""
    names = [c[0] for c in columns]
    by_key = {(c.d_sens, c.column): c for c in cells}

    width = max(len(n) for n in names) + 2
    lines = ["d_sens" + "".join(n.rjust(width) for n in names)]
    lines.append("-" * len(lines[0]))

    for d_sens in sensing_distances:
        row = f"{d_sens:>6.0f}"
        for name in names:
            cell = by_key.get((d_sens, name))
            row += ("-" if cell is None else str(cell.collisions)).rjust(width)
        lines.append(row)

    return "\n".join(lines)
