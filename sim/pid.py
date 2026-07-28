"""The Chapter 2 velocity/attitude controller, ported from `PIDFunc.m` + `update_pids.m`.

Section 2.3.3, gains in Table 2.1. Two details of the original are load-bearing
and are reproduced deliberately:

* **The saturation is on the PID output, not on the error.** The note under
  Table 2.1 says the limits apply to the state error ("if the error is 12 m/s it
  is set to 10 m/s"); `PIDFunc.update` clamps `Output`. The code is what ran.
* **The attitude setpoints lag by one step.** `update_pids` reads
  `pids(1).Output` / `pids(2).Output` to set the roll and pitch setpoints
  *before* updating those two loops, so the inner loops always chase the
  previous step's outer-loop command. This is a one-sample delay in the cascade
  and it is not an accident of transcription -- do not "fix" it.

Divergence D15: `main.m` gives the I-3DVO runs velocity-loop saturation limits
of +-3 m/s and the 3DVO runs +-10 m/s, while Table 2.1 prints +-10 for both.
The two dynamic columns of Table 2.2 therefore differ by more than the avoidance
algorithm. `chapter2_gains` returns what each column actually used.
"""

import numpy as np


class PID(object):
    """Port of `PIDFunc`. Discrete PID with integral windup and output clamping."""

    def __init__(self, k_p, k_i, k_d, t_s, windup_max, out_max, out_min):
        self.k_p = k_p
        self.k_i = k_i
        self.k_d = k_d
        self.t_s = t_s
        self.windup_max = windup_max
        self.out_max = out_max
        self.out_min = out_min

        self.setpoint = 0.0
        self.i_term = 0.0
        self.last_error = 0.0
        self.output = 0.0

    def update(self, state):
        error = self.setpoint - state
        delta_error = error - self.last_error

        self.i_term += error * self.t_s
        if abs(self.i_term) > abs(self.windup_max) and self.windup_max != 0:
            self.i_term = np.sign(self.i_term) * self.windup_max

        d_term = delta_error / self.t_s
        self.last_error = error

        output = self.k_p * error + self.k_i * self.i_term + self.k_d * d_term
        self.output = min(max(output, self.out_min), self.out_max)
        return self.output


def chapter2_gains(t_s, velocity_saturation):
    """The six loops of `main.m`, in the order `update_pids.m` expects.

    `velocity_saturation` is 10.0 for the 3DVO columns and 3.0 for I-3DVO
    (divergence D15). The attitude limits are +-30 and +-10 as in `main.m`;
    Table 2.1 labels them deg/s, but they clamp a setpoint that is consumed in
    **radians**, so in practice the attitude loops run unsaturated.
    """
    s = velocity_saturation
    return VelocityController(
        vy=PID(7, 0, 2, t_s, 3, s, -s),
        vx=PID(7, 0, 2, t_s, 3, s, -s),
        roll=PID(10, 0, 10, t_s, 3, 30, -30),
        pitch=PID(10, 0, 10, t_s, 3, 30, -30),
        yaw=PID(10, 0, 3, t_s, 1, 10, -10),
        vz=PID(7, 0.01, 0.5, t_s, 1, s, -s),
    )


class VelocityController(object):
    """The cascade of `update_pids.m`: velocity outer loop -> attitude inner loop."""

    def __init__(self, vy, vx, roll, pitch, yaw, vz):
        self.vy = vy
        self.vx = vx
        self.roll = roll
        self.pitch = pitch
        self.yaw = yaw
        self.vz = vz

    def update(self, v_target, v, euler):
        """One controller step. `euler` is the XYZ decomposition of the DCM.

        Setpoint order matters: roll and pitch are set from the velocity loops'
        *previous* outputs, and only then are all six loops updated.
        """
        self.vy.setpoint = v_target[1]
        self.vx.setpoint = v_target[0]
        self.roll.setpoint = self.vy.output
        self.pitch.setpoint = -self.vx.output
        self.yaw.setpoint = 0.0
        self.vz.setpoint = v_target[2]

        self.vy.update(v[1])
        self.vx.update(v[0])
        self.roll.update(euler[0])
        self.pitch.update(euler[1])
        self.yaw.update(euler[2])
        self.vz.update(v[2])

    @property
    def torque(self):
        """Body torque command. Note the sign inversion, as in `y_dot_dynamics`."""
        return np.array([-self.roll.output, -self.pitch.output, -self.yaw.output])
