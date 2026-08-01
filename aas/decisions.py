"""Read an avoidance node's own log back as structured decisions.

`ros2/measure_encounter.py` measures what the two aircraft *did*, from PX4's
100 Hz local position. This reads what the law *decided*, from the node's log:
the conic branch, the turn angle, the gain, the commanded velocity, and every
reason it held instead. The two are complementary and neither substitutes for
the other -- the node's own separation figure comes from `/tracks` at 1 Hz with
dead reckoning, so it is the law's view of the encounter rather than the
encounter.

ROS-free on purpose, like the rest of `aas/`: a log file is a log file, and
scoring a run must not need a simulator.

**What the log is and is not.** `node.py` prints one line per engaged cycle, but
holds are printed only on a *change of reason* plus a 2 s heartbeat. So a hold
count here is a count of log lines, not of control cycles; the honest quantity
is the *duration* a reason was in effect, which is what `hold_spans` gives.
"""

import re
from dataclasses import dataclass, field

import numpy as np

# One `[INFO] [<stamp>] [<logger>]: <message>` line, as rclpy's console format
# emits it. The stamp is the wall clock, in seconds.
_LINE = re.compile(r"^\[(?P<level>\w+)\]\s+\[(?P<stamp>[\d.]+)\]\s+"
                   r"\[(?P<logger>[^\]]+)\]:\s+(?P<message>.*)$")

# `<conic> turn=<rad> rad k=<gain> v_target=[ a b c ]`, the engaged line.
_ENGAGED = re.compile(r"^(?P<conic>\w+)\s+turn=(?P<turn>\S+)\s+rad\s+"
                      r"k=(?P<gain>\S+)\s+v_target=\[(?P<target>[^\]]*)\]$")

# `holding: <reason>` with the optional 2 s heartbeat suffix `(|v-v_targ|=x)`.
_HOLDING = re.compile(r"^holding:\s+(?P<reason>.*?)"
                      r"(?:\s+\(\|v-v_targ\|=(?P<error>\S+)\))?$")

# `I-3DVO referencing as 'i3dvo' (rpz=1.0 m, d_sens=10.0 m, buffer_rate=...)`.
# Deliberately not anchored on the closing parenthesis: the node's banner grew
# to carry the whole configuration, and an anchored pattern silently stopped
# matching -- the first run through this harness recorded `controller_name:
# null` and nothing failed, because a banner is not a decision.
_STARTUP = re.compile(r"referencing as '(?P<controller>[^']+)'\s+"
                      r"\(rpz=(?P<rpz>[\d.]+) m, d_sens=(?P<d_sens>[\d.]+) m")

# The hold reasons `aas.scenario` can emit, as families. A reason that matches
# none of these did not come from the bridge, and that is worth knowing: check
# U6 of `results/aas/SITL_CRITERION.md` exists because a silent or unattributed
# hold is the failure mode this path keeps producing.
_REASON_FAMILIES = (
    ("no track", r"^no track$"),
    ("out of range", r"^out of range \([\d.]+ m\)$"),
    ("gate", r"^settling onto previous target$"),
    ("not imminent", r"^not imminent$"),
    ("degenerate", r"^degenerate solve$"),
    ("inside protected zone", r"^separation [\d.]+ m is inside the protected zone$"),
    ("stationary", r"^ownship is stationary: no turn circle$"),
    ("zero relative velocity", r"^zero relative velocity: imminence test undefined$"),
    ("D8", r"^intruder not ahead \(delta_x <= 0\): azimuth quadrant lost, D8$"),
    ("D12", r"^near-level encounter \([+-][\d.]+ deg\): optimal plane singular, D12$"),
    ("overhead", r"^intruder directly overhead: azimuth undefined$"),
)

# The elevation D12 rejected, for the record: it is the quantity that says
# whether the encounter is inside the usable band.
_D12_ELEVATION = re.compile(r"^near-level encounter \((?P<elevation>[+-][\d.]+) deg\)")


def reason_family(reason):
    """The family of a hold reason, or None if the bridge cannot have emitted it."""
    for name, pattern in _REASON_FAMILIES:
        if re.match(pattern, reason):
            return name

    return None


@dataclass(frozen=True)
class Engagement:
    """One cycle on which the law issued a new escape velocity."""

    time_s: float
    conic: str
    turn_angle_rad: float
    gain: float
    v_target: np.ndarray

    def climbs(self):
        """Is the escape upward? NED, so down-component negative. D2."""
        return float(self.v_target[2]) < 0.0

    def speed(self):
        return float(np.linalg.norm(self.v_target))


@dataclass(frozen=True)
class Hold:
    """One logged cycle on which the law did not issue a velocity."""

    time_s: float
    reason: str
    family: str = None
    error_m_s: float = None     # |v - v_target|, only on the 2 s heartbeat


@dataclass
class DecisionLog:
    """Everything the node said, parsed."""

    engagements: list = field(default_factory=list)
    holds: list = field(default_factory=list)
    controller_name: str = None
    rpz: float = None
    d_sens: float = None
    unparsed: list = field(default_factory=list)     # node lines matching nothing

    def first_engagement(self):
        return self.engagements[0] if self.engagements else None

    def engaged(self):
        return bool(self.engagements)

    def commanded_nan(self):
        """Did any commanded velocity carry a non-finite component? D14."""
        return any(not np.all(np.isfinite(e.v_target)) for e in self.engagements)

    def unattributed_holds(self):
        """Hold reasons no `aas.scenario` branch can produce."""
        return sorted({h.reason for h in self.holds if h.family is None})

    def hold_families(self):
        return sorted({h.family for h in self.holds if h.family is not None})

    def hold_spans(self):
        """(family, t_start, t_end) for each run of one reason, engagements included.

        The honest way to say "how long was it held on the gate": the log
        prints holds on change plus a 2 s heartbeat, so counting lines counts
        the logger's throttle, not the control loop.
        """
        events = ([(h.time_s, h.family) for h in self.holds]
                  + [(e.time_s, "engaged") for e in self.engagements])
        events.sort()

        spans, start, current = [], None, None
        for time_s, family in events:
            if family != current:
                if current is not None:
                    spans.append((current, start, time_s))
                start, current = time_s, family
        if current is not None:
            spans.append((current, start, events[-1][0]))

        return spans

    def seconds_held_on(self, family):
        return sum(end - start for name, start, end in self.hold_spans()
                   if name == family)

    def d12_elevations_deg(self):
        """Elevations at which D12's guard fired, in order."""
        found = []
        for hold in self.holds:
            match = _D12_ELEVATION.match(hold.reason)
            if match is not None:
                found.append(float(match.group("elevation")))

        return found


def parse_node_log(text):
    """Parse the avoidance node's console log into a `DecisionLog`.

    Lines that are not this node's own output -- rclpy startup chatter, other
    nodes multiplexed into the same file -- are ignored rather than collected;
    only messages that look like ours and fail to parse go in `unparsed`.
    """
    log = DecisionLog()

    for raw in text.splitlines():
        line = _LINE.match(raw.strip())
        if line is None or "i3dvo_avoidance" not in line.group("logger"):
            continue

        message = line.group("message")
        stamp = float(line.group("stamp"))

        startup = _STARTUP.search(message)
        if startup is not None:
            log.controller_name = startup.group("controller")
            log.rpz = float(startup.group("rpz"))
            log.d_sens = float(startup.group("d_sens"))
            continue

        engaged = _ENGAGED.match(message)
        if engaged is not None:
            log.engagements.append(Engagement(
                time_s=stamp,
                conic=engaged.group("conic"),
                turn_angle_rad=float(engaged.group("turn")),
                gain=float(engaged.group("gain")),
                v_target=np.array([float(x) for x in engaged.group("target").split()]),
            ))
            continue

        holding = _HOLDING.match(message)
        if holding is not None:
            reason = holding.group("reason")
            error = holding.group("error")
            log.holds.append(Hold(
                time_s=stamp,
                reason=reason,
                family=reason_family(reason),
                error_m_s=None if error is None else float(error),
            ))
            continue

        log.unparsed.append(message)

    return log


def summarise(log):
    """The reported quantities of `results/aas/SITL_CRITERION.md`, as plain data."""
    first = log.first_engagement()

    return {
        "controller_name": log.controller_name,
        "rpz_m": log.rpz,
        "d_sens_m": log.d_sens,
        "engaged": log.engaged(),
        "engagement_count": len(log.engagements),
        "first_conic": None if first is None else first.conic,
        # Every branch the encounter took, in order. An encounter is not "an
        # ellipse encounter": on a converging collision course the cone widens
        # as `arcsin(rpz/d_oi)` grows, and the section crosses from ellipse to
        # hyperbola at ~6.7 m. The criterion scores the FIRST engagement, so
        # this is the only place a crossover would be visible -- and it is
        # reported, never scored.
        "conics": [engagement.conic for engagement in log.engagements],
        "first_turn_angle_rad": None if first is None else round(first.turn_angle_rad, 4),
        "first_turn_angle_deg": (None if first is None
                                 else round(float(np.degrees(abs(first.turn_angle_rad))), 2)),
        "first_gain": None if first is None else first.gain,
        "first_v_target_ned_m_s": (None if first is None
                                   else [round(float(x), 4) for x in first.v_target]),
        "first_target_speed_m_s": None if first is None else round(first.speed(), 4),
        "first_escape_climbs": None if first is None else first.climbs(),
        "commanded_nan": log.commanded_nan(),
        "degenerate_solves": sum(1 for h in log.holds if h.family == "degenerate"),
        "hold_families": log.hold_families(),
        "unattributed_holds": log.unattributed_holds(),
        "seconds_held_on_gate": round(log.seconds_held_on("gate"), 2),
        "d12_rejections": len(log.d12_elevations_deg()),
        "d12_elevations_deg": log.d12_elevations_deg(),
    }
