"""Chapter 2: the Matlab Monte-Carlo simulation, ported to Python.

`velocity_obstacle` here is the *Chapter 2* form of the avoidance law. It is not
a fourth copy of the algorithm: the geometry (cone, buffer, conic sampling,
ellipse turn search) is imported from `i3dvo`, and only the parts where the
Matlab genuinely differs from the code that flew are written out again. See the
module docstring of `sim/velocity_obstacle.py`.
"""

from .dynamics import STATE_DYN, STATE_KIN, dynamic_derivative, kinematic_derivative
from .pid import PID, VelocityController, chapter2_gains
from .scenario import Scenario, sample_encounter
from .integrator import DYNAMIC, KINEMATIC, Run, simulate
from .velocity_obstacle import METHOD_OPTIMAL, METHOD_TWELVE, escape_velocity_ch2

__all__ = [
    "STATE_DYN", "STATE_KIN", "dynamic_derivative", "kinematic_derivative",
    "PID", "VelocityController", "chapter2_gains", "Scenario",
    "sample_encounter", "DYNAMIC", "KINEMATIC", "Run", "simulate",
    "METHOD_OPTIMAL", "METHOD_TWELVE", "escape_velocity_ch2",
]
