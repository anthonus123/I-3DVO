"""How wrong is `mu = tau*||dv||` on a vehicle that is not first order?

    python3 -m sim.experiment_lag_offset

`sim/lag_margin.py` derives the margin from a **first-order** velocity lag, and
it is exact for that model -- `tests/test_lag_margin.py` checks it against a
stepped integration. Chapter 2's ownship is not that model: it is a cascaded PID
over rigid-body attitude dynamics, with thrust saturation, and `tau` measured to
1/e summarises it *as if* it were first order. So the closed form is exact for
the model and an approximation for the vehicle, and the size of that
approximation is a limitation to state rather than to discover in review.

This measures it directly, on the real cascade, without the bookkeeping an
in-encounter replay would need: command a step from `v_0` to `v_t`, integrate
the true dynamics, and compare the position offset that actually accumulates
against `tau*||v_t - v_0||`. A ratio above 1 means the margin is **optimistic**
-- the vehicle falls further behind than the closed form predicts -- which is
the direction that matters for safety.
"""

import argparse
import json
import platform
import time

import numpy as np

from .dynamics import (STATE_DYN, dynamic_derivative, rebuild_dcm,
                       rotm_to_euler_xyz)
from .experiment_lag_margin import velocity_time_constant
from .pid import chapter2_gains

STEP = 0.005
SETTLE_S = 8.0      # several tau, so the offset has reached its asymptote


def offset_after_step(v_own, v_target, saturation=3.0, step=STEP,
                      settle_s=SETTLE_S):
    """Position offset the real cascade accumulates against the ideal path.

    The ideal path is the one a velocity obstacle assumes: the ownship flying
    `v_target` from the instant it is commanded. Returns the norm of
    `flown - ideal` at `settle_s`, by when a first-order response would have
    reached its asymptote to better than a part in a thousand.
    """
    y = np.zeros(STATE_DYN)
    y[3:6] = v_own
    y[6:12] = np.reshape(np.identity(3)[:, 0:2], 6, order="F")
    y[15:18] = [500.0, 0.0, 0.0]        # intruder parked far away; unused here

    controller = chapter2_gains(step, saturation)
    flown = np.zeros(3)
    for _ in range(int(round(settle_s / step))):
        s1 = dynamic_derivative(y, controller)
        s2 = dynamic_derivative(y + step * s1 / 2, controller)
        s3 = dynamic_derivative(y + step * s2 / 2, controller)
        s4 = dynamic_derivative(y + step * s3, controller)
        y = y + step * (s1 + 2 * s2 + 2 * s3 + s4) / 6
        controller.update(v_target, y[3:6],
                          rotm_to_euler_xyz(rebuild_dcm(y[6:12])))
        flown = flown + y[3:6] * step

    ideal = np.asarray(v_target, dtype=float) * settle_s

    return float(np.linalg.norm(flown - ideal))


def sweep(tau, turns_deg=(15, 30, 45, 60, 75, 90, 120), speed=1.0):
    """The offset against the closed form, over the turn angles the law emits.

    A speed-preserving turn of `theta` has `||dv|| = 2 s sin(theta/2)`, so this
    sweeps the manoeuvre size the margin is supposed to scale with. Both a
    horizontal and a climbing turn are taken at each angle, because the ownship
    is not isotropic -- it turns by tilting, and the vertical axis is thrust.
    """
    v_own = np.array([speed, 0.0, 0.0])

    rows = []
    for turn in turns_deg:
        angle = np.radians(turn)
        for label, v_target in (
                ("horizontal", speed * np.array([np.cos(angle), np.sin(angle), 0.0])),
                ("climbing", speed * np.array([np.cos(angle), 0.0, -np.sin(angle)]))):
            change = float(np.linalg.norm(v_target - v_own))
            measured = offset_after_step(v_own, v_target)
            predicted = tau * change
            rows.append({"turn_deg": turn, "axis": label,
                         "dv_m_s": change, "predicted_m": predicted,
                         "measured_m": measured,
                         "ratio": measured / predicted if predicted > 0 else None})

    return rows


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", default="results/chapter2/lag_offset.json")
    args = parser.parse_args(argv)

    tau = velocity_time_constant()
    rows = sweep(tau)

    print(f"tau = {tau:.3f} s (to 1/e, saturation 3 m/s)\n")
    print(f"{'turn':>6} {'axis':>11} {'||dv||':>8} {'tau*||dv||':>11} "
          f"{'measured':>9} {'ratio':>7}")
    for row in rows:
        print(f"{row['turn_deg']:>5.0f}d {row['axis']:>11} {row['dv_m_s']:>8.3f} "
              f"{row['predicted_m']:>11.3f} {row['measured_m']:>9.3f} "
              f"{row['ratio']:>7.2f}")

    ratios = [row["ratio"] for row in rows]
    print(f"\nratio measured/predicted: min {min(ratios):.2f}  "
          f"median {float(np.median(ratios)):.2f}  max {max(ratios):.2f}")
    print("above 1 means the closed form UNDER-predicts the offset, "
          "i.e. the margin is optimistic")

    with open(args.out, "w") as sink:
        json.dump({"generated": time.strftime("%Y-%m-%dT%H:%M:%S"),
                   "machine": platform.node(), "tau_s": tau, "rows": rows},
                  sink, indent=2)
        sink.write("\n")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
