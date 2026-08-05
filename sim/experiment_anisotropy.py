"""Is Chapter 2's velocity response direction-dependent, and by how much?

    python3 -m sim.experiment_anisotropy

Eq (2.32) overturns every escape by the same rule regardless of which way it
points: `eps = (pi/2 + arctan(y_esc/x_esc))/2`, a hard 45 deg floor. That is a
margin for the ownship's transient paid in turn angle, with the vehicle's actual
response appearing nowhere. This measures the response the heuristic is standing
in for, resolved by direction, so that "which escapes are cheap for this
airframe" becomes a number instead of a constant.

This is **not** direction B of `paper/DIRECTIONS.md` repeated. That inflated
`rpz` by `mu = tau*||dv||`, which widens `alpha_vo`, pushes the conic hyperbolic
and hands the encounter to Eq (2.30) -- the measured mechanism by which it died
(`results/chapter2/LAG_MARGIN.md`). A direction cost selects *within* the
feasible set and never touches `rpz`, so it cannot fire that mechanism.

## What is measured

Speed-preserving turns from `v0 = [1,0,0]` m/s, parameterised the way the law
commands them: a turn angle from straight ahead and a clock angle about the
`x` axis, which is the safe plane `phi`. Clock 0 is a horizontal turn, +90 is
straight up, -90 straight down.

Two statistics, because they disagree and the disagreement is the point:

* **time to 1/e of the initial velocity error** -- comparable to the 0.43 s
  `sim/experiment_lag_margin.velocity_time_constant` reports, which was fitted
  on one horizontal turn and is therefore a single sample of this table.
* **time to settle within a fixed absolute error** (`ABSOLUTE_TOLERANCE`) --
  what a velocity obstacle actually needs, since the cone is a constraint on the
  velocity vector and not on a ratio to its own initial error. Under saturation
  the 1/e statistic *falls* as the commanded turn grows, which is an artifact of
  normalising by a larger initial error.

**Settling, not first crossing.** Four of the 45 cells measured -- all of them
90 degree turns -- dip inside the tolerance and come back out, the worst by
0.15 m/s for 1.8 s. Reporting the first crossing would have made those cells
look like the *fastest* in the table when they are among the slowest, which is
the same class of artifact as the 1/e statistic. `t_absolute` is therefore the
time after which the error never again leaves the tolerance inside `t_max`.

Chapter 2's Spiri is 1 kg carrying `diag(2, 2, 4)` kg-m^2, so the horizontal
axes are isotropic by construction (`vx` and `vy` are the same PID `(7,0,2)`,
`Ixx == Iyy`). The table therefore resolves horizontal against vertical, and
up against down, which is all the anisotropy this model can express.
"""

import argparse

import numpy as np

from .dynamics import STATE_DYN, dynamic_derivative, rebuild_dcm, rotm_to_euler_xyz
from .pid import chapter2_gains

STEP = 0.005            # Chapter 2's timestep
T_MAX = 10.0
ABSOLUTE_TOLERANCE = 0.1    # m/s, a tenth of the nominal 1 m/s cruise

CLOCKS = (0, 30, 45, 60, 90, -30, -45, -60, -90)
TURNS = (15, 30, 45, 60, 90)


def escape(turn_deg, clock_deg, speed=1.0):
    """A speed-preserving turn: `[1,0,0]` rotated by `turn` in the plane `clock`."""
    turn, clock = np.radians(turn_deg), np.radians(clock_deg)
    return speed * np.array([np.cos(turn),
                             np.sin(turn) * np.cos(clock),
                             np.sin(turn) * np.sin(clock)])


def response(target, v0=(1.0, 0.0, 0.0), saturation=3.0, step=STEP, t_max=T_MAX):
    """Fly one commanded velocity step under the Table 2.1 cascade.

    Returns `(t_relative, t_absolute, peak_roll_setpoint, saturated_steps)`.
    Either time is `None` if it was not reached inside `t_max`.
    """
    y = np.zeros(STATE_DYN)
    y[3:6] = v0
    y[6:12] = np.reshape(np.identity(3)[:, 0:2], 6, order="F")
    y[15:18] = [50.0, 0.0, 0.0]     # intruder parked far away; unused here

    controller = chapter2_gains(step, saturation)
    target = np.asarray(target, dtype=float)
    initial = float(np.linalg.norm(np.asarray(v0, dtype=float) - target))

    t_relative, peak_setpoint, saturated = None, 0.0, 0
    # Settling: the last step at which the error was still outside tolerance.
    # `None` until it has been inside at least once.
    last_outside, ever_inside = None, False

    for i in range(1, int(round(t_max / step)) + 1):
        s1 = dynamic_derivative(y, controller)
        s2 = dynamic_derivative(y + step * s1 / 2, controller)
        s3 = dynamic_derivative(y + step * s2 / 2, controller)
        s4 = dynamic_derivative(y + step * s3, controller)
        y = y + step * (s1 + 2 * s2 + 2 * s3 + s4) / 6

        euler = rotm_to_euler_xyz(rebuild_dcm(y[6:12]))
        controller.update(target, y[3:6], euler)

        peak_setpoint = max(peak_setpoint, abs(controller.roll.setpoint))
        saturated += int(abs(controller.vy.output) >= saturation - 1e-9)

        error = float(np.linalg.norm(y[3:6] - target))
        if t_relative is None and initial > 0 and error / initial < np.exp(-1.0):
            t_relative = i * step
        if error < ABSOLUTE_TOLERANCE:
            ever_inside = True
        else:
            last_outside = i * step

    t_absolute = None if not ever_inside else (last_outside or 0.0)
    return t_relative, t_absolute, peak_setpoint, saturated


def _cell(value):
    return f"{value:.3f}" if value is not None else "none"


def table(index, saturation):
    """The direction table, for whichever statistic `index` selects (0 or 1)."""
    print(f"{'clock':>7s}" + "".join(f"{f'{t} deg':>9s}" for t in TURNS))
    for clock in CLOCKS:
        row = [response(escape(t, clock), saturation=saturation)[index]
               for t in TURNS]
        print(f"{clock:>7d}" + "".join(f"{_cell(v):>9s}" for v in row))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--saturation", type=float, default=3.0,
                        help="velocity-loop saturation; 3 is I-3DVO's (D15)")
    args = parser.parse_args()

    np.seterr(all="ignore")

    print("Chapter 2 cascade, speed-preserving turns from [1,0,0] m/s, "
          f"velocity saturation {args.saturation:g} m/s")
    print("clock 0 = horizontal, +90 = straight up, -90 = straight down\n")

    print(f"--- time to 1/e of initial velocity error, s "
          f"(comparable to lag_margin's 0.43) ---")
    table(0, args.saturation)

    print(f"\n--- time to SETTLE within {ABSOLUTE_TOLERANCE:g} m/s absolute, s "
          f"(what the cone actually needs) ---")
    table(1, args.saturation)

    print("\n--- is the horizontal loop saturated? peak roll setpoint, rad ---")
    print("(the velocity loop's output IS the roll setpoint, in radians, and it")
    print(f" clamps at +-{args.saturation:g}; anything at the clamp is rate-limited,")
    print(" not proportional, so no first-order time constant describes it)")
    print(f"{'turn':>6s} {'|dv| m/s':>9s} {'peak sp rad':>12s} {'sat. steps':>11s}")
    for turn in (0.5, 5, 15, 30, 45, 90):
        target = escape(turn, 0)
        dv = float(np.linalg.norm(target - np.array([1.0, 0.0, 0.0])))
        _, _, peak, saturated = response(target, saturation=args.saturation)
        print(f"{turn:>6.1f} {dv:>9.3f} {peak:>12.3f} {saturated:>11d}")

    print("\n--- up against down: is D2's 'cannot thrust down' justified here? ---")
    for label, target in (("straight up", (0.0, 0.0, 1.0)),
                          ("straight down", (0.0, 0.0, -1.0))):
        t_rel, t_abs, _, _ = response(target, v0=(0.0, 0.0, 0.0),
                                      saturation=args.saturation)
        print(f"  {label:>14s} from hover: 1/e at {_cell(t_rel)} s, "
              f"{ABSOLUTE_TOLERANCE:g} m/s at {_cell(t_abs)} s")


if __name__ == "__main__":
    main()
