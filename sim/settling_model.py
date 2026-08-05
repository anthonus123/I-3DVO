"""`t_settle` from the vehicle and the control law, with no precomputed table.

`results/chapter2/settling_table.json` is an 18 x 13 grid measured once from the
full 21-state model at `v0 = [1,0,0]` m/s and velocity saturation 3 m/s. It is
exact where it was measured and undefined everywhere else -- at any other cruise
speed, and at `k > 1`, where Eq (2.30) has raised `|v_own|` (invalid at
`d_sens = 2 m`, where the gain fires 204/500; `results/chapter2/SPEED_GAIN.md`).
This module replaces the lookup with the dynamics, so `t_settle` becomes a
function of `(v0, v_cmd, m, J, g, the six gains, the saturation)`.

Two routes, and they answer different questions. Neither fits anything to the
measured grid; both are validated against it in `results/chapter2/SETTLING_MODEL.md`.

## 1. `horizontal_poles` / `vertical_pole` -- closed form, exact, bounded

The cascade linearises about hover in closed form. Writing `e` for one
horizontal axis' velocity error, eliminating the tilt through `e' = -g phi`
gives a cubic whose coefficients are the gains:

    e''' + (kda kdv g + kda)/J e'' + (kpa kdv g + kpa + kda kpv g)/J e'
         + (kpa kpv g)/J e = 0

Its dominant root is **-0.996 /s**. The vertical loop's output is a force in
newtons added to the collective (`dynamics.thrust`), so that axis is first order
at **-kpz/(m + kdz) = -4.667 /s**. Yaw contributes `-0.375 +- 1.54j` and never
enters the velocity error at hover. All three reproduce a numerical
linearisation of the full closed loop to three decimals.

A step from steady flight then settles at

    t = ln(C |dv| / tol) / |lam_1|,     C = 1.4126

with `C` the dominant mode's residue for `(e, e', e'') = (|dv|, 0, 0)`, taken
from the Vandermonde solve -- derived, not fitted. It reproduces every
unsaturated *horizontal* cell of the grid to within 0.031 s.

**It is a single-axis horizontal formula and models no vertical channel.**
Applied to an escape that also climbs it errs *short* -- `25 deg` at clock 90
reads 0.000 s against a measured 0.415 s. Combining the axes means a scalar
root find on a sum of exponentials; `response` below does that job by
integrating, so this is left single-axis on purpose.

**Its regime is small-signal only.** The velocity loops clamp their *own*
outputs, so saturation begins per axis at `sat/kpv = 0.4286` m/s, and
`dv_x = cos(turn) - 1` passes that at a turn of **55.1 deg**. Section 2.4's
commanded turns have a p10 of 56.5-63.3 deg at every sensing range
(`results/chapter2/T_SETTLE_HEURISTIC.md`), so more than 90 % of the law's own
escapes are saturated on the x axis alone. Past that point a spliced saturated
phase drifts by up to 1.5 s, and the closed form is a bound, not a prediction.

## 2. `response` -- reduced model, table-free, accurate throughout

So integrate instead of splicing. The 21-state rigid body is replaced by the
five states the controller actually closes, keeping every clamp, the one-step
cascade lag and the tilt/thrust coupling exactly as `sim/dynamics.py` has them:

    t_b   = m g / cos(alpha) + u_z                    collective, alpha = tilt
    v_z'  = u_z cos(alpha) / m
    v_y'  = (g / cos(alpha) + u_z / m) sin(roll)
    v_x'  = -(g / cos(alpha) + u_z / m) sin(pitch)

with attitude a double integrator on `Ixx = Iyy` driven by the same PID objects
`sim/pid.py` defines. Yaw is dropped as decoupled.

Measured against all 234 cells of the grid: **RMS 0.020 s, median 0.000 s,
225 of 234 within 0.05 s, worst cell 0.175 s.**
"""

import numpy as np

from sim.pid import PID

G = 9.81
MASS = 1.0
INERTIA_XY = 2.0
STEP = 0.005            # Chapter 2's timestep; the controller is discrete on it
TOLERANCE = 0.1         # m/s, the tolerance the measured grid uses


# --------------------------------------------------------------- closed form
def horizontal_poles(g=G, j=INERTIA_XY, kpv=7.0, kdv=2.0, kpa=10.0, kda=10.0):
    """Roots of the velocity-error cubic for one horizontal axis, dominant first."""
    return np.sort(np.roots([
        1.0,
        (kda * kdv * g + kda) / j,
        (kpa * kdv * g + kpa + kda * kpv * g) / j,
        kpa * kpv * g / j,
    ]).real)[::-1]


def vertical_pole(m=MASS, kpz=7.0, kdz=0.5):
    """The vertical loop adds a force to the collective, so the axis is first order."""
    return -kpz / (m + kdz)


def dominant_residue(poles=None):
    """`C` in `t = ln(C |dv| / tol)/|lam_1|`: the dominant mode's share of a step."""
    l1, l2, l3 = horizontal_poles() if poles is None else poles
    return l2 * l3 / ((l1 - l2) * (l1 - l3))


def small_signal_settle(dv, tol=TOLERANCE, sat=3.0, kpv=7.0):
    """Closed-form `t_settle` for a step on ONE horizontal axis.

    `dv` is that axis' velocity change, not the norm -- the clamps are on each
    velocity loop's own output, so an error split across two axes may leave both
    unsaturated where the same total on one axis would not. Passing a norm here
    reads the wrong regime.

    Returns `None` once `kpv * dv` exceeds the clamp: past that the splice is a
    bound and not a prediction, and reporting it as one is how the projection
    would silently become `always90`. There is no vertical channel here -- see
    the module docstring.
    """
    dv = abs(float(dv))
    if kpv * dv > sat:
        return None
    if dv <= tol:
        return 0.0
    poles = horizontal_poles()
    return float(np.log(dominant_residue(poles) * dv / tol) / abs(poles[0]))


# -------------------------------------------------------------- reduced model
def _controller(step, sat):
    """The five loops of `pid.chapter2_gains` that touch the velocity error."""
    return {
        "vx": PID(7, 0, 2, step, 3, sat, -sat),
        "vy": PID(7, 0, 2, step, 3, sat, -sat),
        "vz": PID(7, 0.01, 0.5, step, 1, sat, -sat),
        "roll": PID(10, 0, 10, step, 3, 30, -30),
        "pitch": PID(10, 0, 10, step, 3, 30, -30),
    }


def _derivative(s, c, m, j, g):
    """`s = [vx, vy, vz, roll, pitch, roll_rate, pitch_rate]`.

    Signs follow `dynamics.dynamic_derivative`: `d_C = -cpm(omega) C` with
    `rotm_to_euler_xyz` makes a positive roll accelerate `+y` and a positive
    pitch accelerate `-x`, and `torque = -roll.output` twice negated leaves the
    attitude rates driven by `+output/J`.
    """
    tilt = np.hypot(s[3], s[4])
    cos_tilt = np.cos(tilt)
    specific = g / cos_tilt + c["vz"].output / m
    return np.array([
        -specific * np.sin(s[4]),
        specific * np.sin(s[3]),
        c["vz"].output * cos_tilt / m,
        s[5],
        s[6],
        c["roll"].output / j,
        c["pitch"].output / j,
    ])


def response(v_target, v0=(1.0, 0.0, 0.0), sat=3.0, tol=TOLERANCE, t_max=6.0,
             step=STEP, m=MASS, j=INERTIA_XY, g=G):
    """Time after which `|v - v_target|` never again leaves `tol`.

    `None` if it had not settled inside `t_max` -- which is the useful answer
    when `t_max` is passed as the time to closest approach, since the caller
    only needs to know whether the escape arrives before the encounter does.

    Settling, not first crossing: several large-turn responses dip inside the
    tolerance and come back out, and scoring the first crossing would report the
    slowest cells in the grid as among the fastest. For the same reason a run
    still outside the tolerance at `t_max` returns `None` and never `t_max`:
    a dip-and-re-exit truncated by the horizon would otherwise be reported as
    having settled exactly in time, which is the answer that gets a caller
    hurt.
    """
    v_target = np.asarray(v_target, dtype=float)
    s = np.zeros(7)
    s[0:3] = v0
    c = _controller(step, sat)

    last_outside, inside = None, False
    for i in range(1, int(round(t_max / step)) + 1):
        k1 = _derivative(s, c, m, j, g)
        k2 = _derivative(s + step * k1 / 2, c, m, j, g)
        k3 = _derivative(s + step * k2 / 2, c, m, j, g)
        k4 = _derivative(s + step * k3, c, m, j, g)
        s = s + step * (k1 + 2 * k2 + 2 * k3 + k4) / 6

        # `VelocityController.update`'s order: the attitude loops read the
        # velocity loops' *previous* outputs, and only then are all five updated.
        c["roll"].setpoint = c["vy"].output
        c["pitch"].setpoint = -c["vx"].output
        c["vx"].setpoint, c["vy"].setpoint, c["vz"].setpoint = v_target
        c["vx"].update(s[0])
        c["vy"].update(s[1])
        c["roll"].update(s[3])
        c["pitch"].update(s[4])
        c["vz"].update(s[2])

        inside = np.linalg.norm(s[0:3] - v_target) < tol
        if not inside:
            last_outside = i * step

    if not inside:
        return None
    return last_outside or 0.0
