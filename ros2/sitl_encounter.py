"""Fly one scenario of `results/aas/SITL_CRITERION.md`, end to end, unattended.

    python3 ros2/sitl_encounter.py baseline
    python3 ros2/sitl_encounter.py hyperbola --results results/aas/sitl

Launches the pinned aerial-autonomy-stack (PX4 SITL + Gazebo, two x500 quads),
puts *this* source tree into both aircraft containers and proves it did, runs
the two missions in the order the mission files document, fires the encounter,
records both aircraft at 100 Hz, measures the result and scores it against the
criterion -- then tears the whole thing down whatever happened.

The 2026-07-31 encounters were driven by hand across four xterms. That is fine
once and useless as evidence: the three defects found that day all produced a
*silent non-event* rather than an error, and telling those apart needs the same
sequence run the same way twice. This is that sequence, written down.

**AAS is not patched.** The stack is started by its own `sim_run.sh` and driven
through `docker exec`; the only thing this file installs is the overlay package,
by the documented route.

## Why teardown is a safety requirement and not tidiness

A mission node killed mid-`offboard` leaves `/offboard_flag` latched active, so
the avoidance node keeps streaming setpoints, PX4 stays in OFFBOARD, and `land`
is *rejected* -- there is no cancel path. On 2026-07-31 an ownship flew 363 m
north unattended before its window closed. So `stop()` is registered with
`atexit` the moment the stack comes up, and it force-removes the containers if
the polite path does not finish. It is idempotent.

## No try/except, per the repo's rule -- and none is needed

Every step returns a `Step` and the caller checks it; `subprocess` is used with
explicit return-code checks and never with `timeout=` (which signals by
raising). Waiting is done by polling to a deadline, so a step that never
completes returns a failed `Step` rather than hanging or throwing. `atexit`
covers the paths this file does not control -- an unhandled error, a Ctrl-C, a
SIGTERM -- because the interpreter runs exit handlers on all three.
"""

import argparse
import atexit
import hashlib
import json
import os
import re
import shutil
import signal
import subprocess
import sys
import time
from dataclasses import dataclass

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, REPO_ROOT)
sys.path.insert(0, os.path.join(REPO_ROOT, "ros2"))

from aas.criterion import SCENARIOS, score                      # noqa: E402
from aas.decisions import parse_node_log, summarise             # noqa: E402
from measure_encounter import measure                           # noqa: E402

AAS_TOOLS = os.path.join(REPO_ROOT, "third_party", "aerial-autonomy-stack",
                         "tools_and_docs")
OVERLAY_SRC = os.path.join(REPO_ROOT, "third_party", "aerial-autonomy-stack",
                           "aircraft", "aircraft_ws", "src", "i3dvo_avoidance")
MISSIONS_SRC = os.path.join(REPO_ROOT, "ros2", "missions")

INSTANCE = 0
OWNSHIP, INTRUDER = 1, 2
SIM_CONTAINER = f"simulation-container-inst{INSTANCE}"
GND_CONTAINER = f"ground-container-inst{INSTANCE}"

# Sourced before every in-container command. `/root/.bashrc` carries the same
# lines but returns early when bash is non-interactive, so it cannot be used.
SOURCE = ("source /opt/ros/humble/setup.bash"
          " && source /aas/github_ws/install/setup.bash"
          " && source /aas/aircraft_ws/install/setup.bash")

# In-container paths. Everything the run produces is written here and copied
# out at the end, so nothing depends on a bind mount.
NODE_LOG = "/tmp/i3dvo_node.log"
MISSION_LOG = "/tmp/i3dvo_mission.log"
RECORD_CSV = "/tmp/i3dvo_state.csv"
PROBE_CSV = "/tmp/i3dvo_probe.csv"
INTRUDER_RUN_LOG = "/tmp/i3dvo_intruder_run.log"

# Deadlines, all wall-clock seconds. RTF is 1.0, so these are also sim seconds.
CONTAINERS_UP_S = 180.0
BUILD_S = 300.0
PX4_READY_S = 300.0
STATION_S = 420.0
OFFBOARD_S = 180.0
ENCOUNTER_S = 120.0
TEARDOWN_S = 120.0

# The ownship cruises from the moment offboard begins and never stops, so the
# encounter has to be armed while it is still short of the intruder's station.
# Five seconds is long enough for PX4 to reach the commanded 2 m/s (the
# intercept solver refuses below 0.5 m/s) and short enough to leave the whole
# 76 m run-in ahead of it.
ARM_DELAY_S = 5.0
# The intruder is aimed a second time, from closer in, and this is staging
# rather than tuning: the intercept is solved from `/tracks` at 1 Hz with dead
# reckoning, so at ~60 m the ownship's position carries up to a second of
# staleness -- about 2 m at 2 m/s -- and the aim error is proportional to the
# time still to run. Measured on the first automated encounter (2026-08-01,
# `results/aas/sitl/superseded/baseline_first_attempt/`): one aim from 60 m out
# left a counterfactual miss of 1.067 m, i.e. a *near miss* rather than a
# protected-zone breach, and the run correctly VOIDed on V2 with nothing to
# avoid. Re-aiming halves the remaining run and so the aim error with it.
#
# Fixed for every scenario and decided before the re-fly. It is not a retry:
# the sequence is the same whatever the outcome.
#
# Six seconds, not more: `intruder_run` refuses a meeting point closer than
# `MIN_APPROACH_M = 15 m`, and at a 4 m/s closing rate the meeting point
# retreats toward the intruder at 2 m/s. Six seconds leaves it around 20 m out,
# so the intruder still has ~7 s of settled flight before the ownship's law
# sees it at `d_sens`.
REAIM_DELAY_S = 6.0
# How long to keep recording after the law first engages, or after the two have
# passed each other. The encounter itself is over in a few seconds.
SETTLE_AFTER_S = 25.0

# `intercept in 16.0 s at N=+38.1 E=+1.2 (local), 41.2 m out, bearing 27.4 deg`
_BEARING = re.compile(r"bearing\s+(?P<bearing>[\d.]+)\s+deg")


def aircraft(drone_id):
    return f"aircraft-container-inst{INSTANCE}_{drone_id}"


@dataclass
class Step:
    """The result of one stage. `ok` False stops the run; `void` explains why."""

    ok: bool
    detail: str = ""
    value: object = None


def ran(command, **kwargs):
    """`subprocess.run` with output captured and no exception on failure."""
    return subprocess.run(command, capture_output=True, text=True, **kwargs)


def docker(container, command, detach=False):
    """Run a shell command inside `container`, with the ROS overlays sourced."""
    flags = ["-d"] if detach else []
    return ran(["docker", "exec", *flags, container, "bash", "-c",
                f"{SOURCE} && {command}"])


def container_running(name):
    out = ran(["docker", "ps", "--format", "{{.Names}}"])
    return name in out.stdout.split()


def poll_until(predicate, deadline_s, period_s=2.0):
    """Call `predicate` until it returns a truthy value or the deadline passes."""
    deadline = time.monotonic() + deadline_s
    while time.monotonic() < deadline:
        answer = predicate()
        if answer:
            return answer
        time.sleep(period_s)

    return None


class Sitl:
    """One SITL run: bring the stack up, fly a scenario, take it down."""

    def __init__(self, scenario, log, directory):
        self.scenario = scenario
        self.log = log
        self.directory = directory
        self.process = None
        self.sim_log = None
        self.stopped = False
        self.provenance = {}

    # -- the stack --------------------------------------------------------

    def start(self):
        """Launch `sim_run.sh` headless with two quads, and wait for containers."""
        if not os.path.isdir(AAS_TOOLS):
            return Step(False, f"{AAS_TOOLS} not found: "
                               "git submodule update --init third_party/aerial-autonomy-stack")

        stale = [name for name in (SIM_CONTAINER, GND_CONTAINER,
                                   aircraft(OWNSHIP), aircraft(INTRUDER))
                 if container_running(name)]
        if stale:
            return Step(False, f"containers already running: {stale}. "
                               "Another simulation is up; refusing to share it.")

        environment = dict(os.environ)
        environment.update({
            # NOT headless, and this is not a preference. Measured 2026-08-01:
            # `ground.yml.erb:71` skips QGroundControl when HEADLESS=true, and
            # PX4 then reports `Preflight Fail: No connection to the GCS`
            # forever. `pre_flight_checks_pass` stays false, every takeoff goal
            # is rejected by `px4_interface.cpp:takeoff_handle_goal`, and the
            # mission node gives up after two tries. So a headless AAS cannot
            # arm at all, and the only symptom at this level is a mission that
            # fails immediately. Overridable for a box with no display, where
            # the run will not fly -- see `AAS_HEADLESS` in ros2/README.md.
            "HEADLESS": os.environ.get("AAS_HEADLESS", "false"),
            "NUM_QUADS": "2", "NUM_VTOLS": "0",
            "NUM_TAILS": "0", "DEV": "false", "GND_CONTAINER": "true",
            "RTF": "1.0", "INSTANCE": str(INSTANCE), "AUTOPILOT": "px4",
            "WORLD": "impalpable_greyness", "PLOT": "false",
            # No camera, no LiDAR, no visual odometry. The avoidance law takes
            # its intruder state from `/tracks`, which is GPS state-sharing, so
            # none of the three is used -- and rendering two cameras and two
            # LiDARs plus YOLO on both aircraft put this box at load ~7 with a
            # GTX 1070 also drawing Gazebo and QGroundControl.
            #
            # That is not a comfort measure. `px4_interface.cpp`'s
            # `takeoff_handle_accepted` calls `do_takeoff` **once** and then
            # waits for the altitude to rise; there is no retry. If that single
            # `vehicle_command` is dropped -- and PX4's console prints
            # `ERROR [mavlink] vehicle_command_ack lost` under this load -- the
            # FSM sits in MC_TAKEOFF forever, the mission log repeats "Active
            # step: Takeoff" and nothing ever says anything is wrong. Measured
            # 2026-08-01: it cost roughly one run in two.
            "CAMERA": "false", "LIDAR": "false", "ODOM": "none",
        })

        self.say(f"launching sim_run.sh (2 quads, "
                 f"HEADLESS={environment['HEADLESS']})")
        # To a file, not a pipe: nothing here reads `sim_run.sh` while it runs,
        # and an unread pipe deadlocks the writer once its buffer fills.
        self.sim_log = open(os.path.join(self.directory, "sim_run.log"), "w")
        self.process = subprocess.Popen(
            ["./sim_run.sh"], cwd=AAS_TOOLS, env=environment,
            stdin=subprocess.PIPE, stdout=self.sim_log,
            stderr=subprocess.STDOUT, text=True)
        atexit.register(self.stop)
        signal.signal(signal.SIGTERM, lambda *_: sys.exit(1))

        wanted = (SIM_CONTAINER, GND_CONTAINER, aircraft(OWNSHIP), aircraft(INTRUDER))
        up = poll_until(lambda: all(container_running(n) for n in wanted),
                        CONTAINERS_UP_S)
        if not up:
            missing = [n for n in wanted if not container_running(n)]
            return Step(False, f"containers never came up: {missing}")

        return Step(True, "four containers running")

    def stop(self):
        """Take the stack down. Registered with `atexit`; safe to call twice."""
        if self.stopped:
            return
        self.stopped = True

        self.say("tearing down")
        if (self.process is not None and self.process.poll() is None
                and self.process.stdin is not None and not self.process.stdin.closed):
            # `sim_run.sh` waits on `read -n 1` and runs its own cleanup trap
            # on exit, which also copies the PX4 ulogs out. Give it that path
            # first; kill only if it does not take it.
            self.process.stdin.write("\n")
            self.process.stdin.flush()
            if not poll_until(lambda: self.process.poll() is not None, TEARDOWN_S):
                self.say("sim_run.sh did not exit; killing it")
                self.process.kill()

        # Whatever happened above, nothing may be left flying.
        for name in (aircraft(OWNSHIP), aircraft(INTRUDER), GND_CONTAINER,
                     SIM_CONTAINER):
            if container_running(name):
                self.say(f"force-removing {name}")
                ran(["docker", "rm", "-f", name])

        if self.sim_log is not None and not self.sim_log.closed:
            self.sim_log.close()

    def say(self, message):
        line = f"[{time.strftime('%H:%M:%S')}] {message}"
        print(line, flush=True)
        self.log.write(line + "\n")
        self.log.flush()

    # -- the overlay ------------------------------------------------------

    def install_overlay(self):
        """Refresh the host tree, copy it into both aircraft, and prove it took.

        The images carry a copy baked in at build time. Check V1 of the
        criterion exists because flying that copy is indistinguishable, from
        the outside, from the law simply doing nothing.
        """
        refresh = ran([os.path.join(REPO_ROOT, "ros2", "install_overlay.sh")])
        if refresh.returncode != 0:
            return Step(False, f"install_overlay.sh failed: {refresh.stderr.strip()}")

        host = ran([sys.executable, os.path.join(REPO_ROOT, "ros2", "overlay_hash.py")],
                   cwd=REPO_ROOT,
                   env={**os.environ,
                        "PYTHONPATH": os.pathsep.join(
                            [REPO_ROOT, os.path.join(REPO_ROOT, "ros2", "i3dvo_avoidance")])})
        if host.returncode != 0:
            return Step(False, f"could not hash the host overlay: {host.stderr.strip()}")
        host_hash = host.stdout.strip()
        self.say(f"host overlay {host_hash[:12]}")

        for drone_id in (OWNSHIP, INTRUDER):
            container = aircraft(drone_id)

            wipe = ran(["docker", "exec", container, "rm", "-rf",
                        "/aas/aircraft_ws/src/i3dvo_avoidance"])
            if wipe.returncode != 0:
                return Step(False, f"could not clear the overlay in {container}: "
                                   f"{wipe.stderr.strip()}")

            copy = ran(["docker", "cp", OVERLAY_SRC,
                        f"{container}:/aas/aircraft_ws/src/i3dvo_avoidance"])
            if copy.returncode != 0:
                return Step(False, f"docker cp of the overlay failed: {copy.stderr.strip()}")

            for name in sorted(os.listdir(MISSIONS_SRC)):
                mission = ran(["docker", "cp", os.path.join(MISSIONS_SRC, name),
                               f"{container}:/aas/aircraft_resources/missions/{name}"])
                if mission.returncode != 0:
                    return Step(False, f"docker cp of {name} failed: {mission.stderr.strip()}")

            self.say(f"building the overlay in {container}")
            build = docker(container, "cd /aas/aircraft_ws && colcon build "
                                      "--packages-select i3dvo_avoidance --symlink-install")
            if build.returncode != 0:
                return Step(False, f"colcon build failed in {container}:\n{build.stdout[-2000:]}")

            # The hash tool is not part of the package -- it is an instrument,
            # not a dependency -- so it is dropped in beside the build rather
            # than vendored into what flies. Run *after* sourcing the overlay,
            # so it hashes the packages colcon just made importable, which is
            # exactly the code the node will execute.
            tool = ran(["docker", "cp", os.path.join(REPO_ROOT, "ros2", "overlay_hash.py"),
                        f"{container}:/tmp/overlay_hash.py"])
            if tool.returncode != 0:
                return Step(False, f"docker cp of overlay_hash.py failed: {tool.stderr.strip()}")

            check = docker(container, "python3 /tmp/overlay_hash.py")
            if check.returncode != 0:
                return Step(False, f"could not hash the overlay in {container}: "
                                   f"{check.stdout.strip()} {check.stderr.strip()}")

            container_hash = check.stdout.strip().splitlines()[-1]
            self.say(f"{container} overlay {container_hash[:12]}")
            if container_hash != host_hash:
                return Step(False, f"V1: {container} is running {container_hash[:12]}, "
                                   f"the host has {host_hash[:12]}")

        self.provenance["overlay_hash"] = host_hash

        return Step(True, f"overlay {host_hash[:12]} verified in both aircraft")

    # -- flying -----------------------------------------------------------

    def wait_for_px4(self):
        """Both autopilots publishing a *global* local position, and /tracks up.

        `xy_global` is the readiness signal that matters: it means EKF2 has an
        origin, so the recorder can write the `ref_lat/ref_lon/ref_alt` header
        the whole measurement depends on. A throwaway recorder is used as the
        probe rather than a topic echo, because it tests the same code path the
        run will use.
        """
        for drone_id in (OWNSHIP, INTRUDER):
            container = aircraft(drone_id)
            started = docker(container,
                             f"ros2 run i3dvo_avoidance i3dvo_record_state {PROBE_CSV} "
                             f"--ros-args -r __ns:=/Drone{drone_id} -p use_sim_time:=true "
                             f"> /tmp/i3dvo_probe.log 2>&1", detach=True)
            if started.returncode != 0:
                return Step(False, f"could not start the probe recorder in {container}: "
                                   f"{started.stderr.strip()}")

        def both_global():
            return all(docker(aircraft(d), f"grep -q ref_lat {PROBE_CSV}").returncode == 0
                       for d in (OWNSHIP, INTRUDER))

        ready = poll_until(both_global, PX4_READY_S, period_s=5.0)
        for drone_id in (OWNSHIP, INTRUDER):
            docker(aircraft(drone_id), "pkill -f i3dvo_record_state")
        if not ready:
            return Step(False, "PX4 never reported a global position reference "
                               "on both aircraft")

        tracks = poll_until(
            lambda: docker(aircraft(INTRUDER),
                           "ros2 topic list | grep -qx /tracks").returncode == 0,
            120.0, period_s=5.0)
        if not tracks:
            return Step(False, "/tracks never appeared: is the ground container up?")

        version = ran(["docker", "exec", SIM_CONTAINER, "git",
                       "-C", "/aas/github_apps/PX4-Autopilot", "describe", "--tags"])
        self.provenance["px4_version"] = version.stdout.strip() or "unknown"

        # And the check that actually decides whether anything can fly.
        # `takeoff_handle_goal` rejects outright when `pre_flight_checks_pass`
        # is false, and the mission node gives up after two rejections -- so
        # starting a mission early does not delay the run, it ends it.
        def both_armable():
            return all("pre_flight_checks_pass: true" in docker(
                aircraft(d),
                f"timeout 15 ros2 topic echo --once --qos-reliability best_effort "
                f"/Drone{d}/fmu/out/vehicle_status_v1").stdout
                for d in (OWNSHIP, INTRUDER))

        armable = poll_until(both_armable, PX4_READY_S, period_s=5.0)
        if not armable:
            console = ran(["docker", "exec", SIM_CONTAINER, "bash", "-c",
                           "tmux capture-pane -p -t sim:px4_sitl_1.0 -S -20"])
            return Step(False, "PX4 preflight checks never passed on both aircraft. "
                               f"PX4 console:\n{console.stdout[-1200:]}")

        return Step(True, "both autopilots have a global origin, pass preflight, "
                          "and /tracks is up")

    def start_recorders(self):
        """Record both aircraft at 100 Hz, from before the ownship takes off.

        Deliberately started *after* the intruder is on station, 76 m away. The
        two quads spawn 2.8 m apart on the ground, which is well inside
        `d_sens`, so a recording that began at takeoff would put "detection" at
        row zero and measure the spawn rather than the encounter.
        """
        for drone_id in (OWNSHIP, INTRUDER):
            container = aircraft(drone_id)
            started = docker(container,
                             f"ros2 run i3dvo_avoidance i3dvo_record_state {RECORD_CSV} "
                             f"--ros-args -r __ns:=/Drone{drone_id} -p use_sim_time:=true "
                             f"> /tmp/i3dvo_record.log 2>&1", detach=True)
            if started.returncode != 0:
                return Step(False, f"could not start the recorder in {container}")

        writing = poll_until(
            lambda: all(docker(aircraft(d), f"grep -q ref_lat {RECORD_CSV}").returncode == 0
                        for d in (OWNSHIP, INTRUDER)),
            60.0)
        if not writing:
            return Step(False, "the recorders never wrote a reference header")

        return Step(True, "recording both aircraft")

    def start_node(self):
        """Start the avoidance node on the ownship, with the scenario's parameters."""
        params = ["-p use_sim_time:=true"]
        for key, value in self.scenario.node_params.items():
            literal = str(value).lower() if isinstance(value, bool) else value
            params.append(f"-p {key}:={literal}")

        started = docker(aircraft(OWNSHIP),
                         f"ros2 run i3dvo_avoidance i3dvo_avoidance --ros-args "
                         f"-r __ns:=/Drone{OWNSHIP} {' '.join(params)} "
                         f"> {NODE_LOG} 2>&1", detach=True)
        if started.returncode != 0:
            return Step(False, f"could not start the avoidance node: {started.stderr.strip()}")

        alive = poll_until(
            lambda: docker(aircraft(OWNSHIP),
                           f"grep -q 'I-3DVO referencing' {NODE_LOG}").returncode == 0,
            60.0)
        if not alive:
            tail = docker(aircraft(OWNSHIP), f"tail -20 {NODE_LOG}")
            return Step(False, f"the avoidance node never announced itself:\n{tail.stdout}")

        return Step(True, "avoidance node up on the ownship")

    def start_mission(self, drone_id, conops):
        started = docker(aircraft(drone_id),
                         f"ros2 run mission mission --conops {conops} --ros-args "
                         f"-r __ns:=/Drone{drone_id} -p use_sim_time:=true "
                         f"> {MISSION_LOG} 2>&1", detach=True)
        if started.returncode != 0:
            return Step(False, f"could not start {conops} on Drone{drone_id}")

        return Step(True, f"{conops} running on Drone{drone_id}")

    def wait_for_line(self, container, path, pattern, deadline_s, what):
        found = poll_until(
            lambda: docker(container, f"grep -q {pattern!r} {path}").returncode == 0,
            deadline_s, period_s=3.0)
        if not found:
            tail = docker(container, f"tail -30 {path}")
            return Step(False, f"never saw {what}:\n{tail.stdout[-1500:]}")

        return Step(True, what)

    def aim(self, append):
        """One `i3dvo_intruder_run`: solve the intercept and reposition onto it."""
        fired = docker(aircraft(INTRUDER),
                       f"ros2 run i3dvo_avoidance i3dvo_intruder_run --ros-args "
                       f"-r __ns:=/Drone{INTRUDER} -p use_sim_time:=true "
                       f"2>&1 | tee {'-a' if append else ''} {INTRUDER_RUN_LOG}")
        output = fired.stdout

        bearing = _BEARING.search(output)
        if bearing is None:
            return Step(False, f"the intruder never solved an intercept:\n{output[-1500:]}")
        if "intruder is running at the ownship" not in output:
            return Step(False, f"the reposition was not accepted:\n{output[-1500:]}")

        return Step(True, "aimed", value=float(bearing.group("bearing")))

    def fire(self):
        """Aim the intruder, then re-aim once from closer in.

        The second aim is the one the encounter is flown on, so its bearing is
        the one the criterion scores -- the branch is selected by the bearing,
        and scoring the discarded aim would score a geometry that was not
        flown.
        """
        self.say(f"arming the encounter in {ARM_DELAY_S:.0f} s")
        time.sleep(ARM_DELAY_S)

        first = self.aim(append=False)
        if not first.ok:
            return first
        self.say(f"aimed: approach bearing {first.value:.1f} deg; "
                 f"re-aiming in {REAIM_DELAY_S:.0f} s")

        time.sleep(REAIM_DELAY_S)
        second = self.aim(append=True)

        # A refused re-aim is not a failed run. The first aim already put the
        # intruder on a collision course; the second only sharpens it. And the
        # refusal is geometric rather than accidental: `intruder_run` will not
        # accept a meeting point closer than `MIN_APPROACH_M`, and a HEAD-ON
        # encounter closes at twice the rate of an oblique one -- with equal
        # speeds the meeting point sits halfway between the two, so it retreats
        # toward the intruder at the full closing rate. Measured 2026-08-01: at
        # bearing 0.1 deg the re-aim lands at 14.7 m against a 15 m guard,
        # every time, while the same delay on the 27 deg station leaves ~20 m.
        # Shortening the delay for one scenario would make the staging differ
        # between them for no reason; falling back does not.
        if not second.ok:
            self.say(f"re-aim refused ({second.detail.splitlines()[-1].strip()}); "
                     f"flying the first aim at {first.value:.1f} deg")
            return Step(True, f"bearing {first.value:.1f} deg (first aim)",
                        value=first.value)

        self.say(f"re-aimed: approach bearing {second.value:.1f} deg "
                 f"(first aim was {first.value:.1f})")

        return Step(True, f"bearing {second.value:.1f} deg", value=second.value)

    def wait_for_encounter(self):
        """Wait until the law has engaged, or the two have simply passed.

        The pass-by test is the *range* one, not D8, and that distinction was a
        defect here. `AvoidanceBridge.update` checks the re-plan gate **before**
        the regime guard, so on a run where the gate never opens -- which is
        precisely what `gate_3axis` predicts -- D8 is never reached and never
        logged. The only reason in the whole log is "settling onto previous
        target". Waiting on D8 would therefore have timed out on the one
        scenario whose predicted outcome it was supposed to catch.

        "Out of range" is checked before the gate, so it is logged whatever
        happens: in range, then out of range again, means the encounter is over.
        """
        def resolved():
            parsed = parse_node_log(docker(aircraft(OWNSHIP), f"cat {NODE_LOG}").stdout)
            if parsed.engaged():
                return "engaged"

            families = [family for family, _, _ in parsed.hold_spans()]
            closed = [f for f in families if f not in ("out of range", "no track")]
            if closed and families[-1] == "out of range":
                return f"passed without engaging (held on: {sorted(set(closed))})"

            return None

        outcome = poll_until(resolved, ENCOUNTER_S, period_s=2.0)
        if outcome is None:
            # Still worth collecting: a run that neither engaged nor cleanly
            # passed is data about why, and discarding it would leave the most
            # interesting outcome the least documented.
            self.say(f"neither engaged nor passed within {ENCOUNTER_S:.0f} s; "
                     "collecting anyway")
            return Step(True, "no engagement and no pass-behind within "
                              f"{ENCOUNTER_S:.0f} s of firing")

        self.say(f"{outcome}; recording {SETTLE_AFTER_S:.0f} s more")
        time.sleep(SETTLE_AFTER_S)

        return Step(True, outcome)

    # -- artifacts --------------------------------------------------------

    def collect(self, directory):
        """Stop the recorders and copy everything the run produced to the host."""
        for drone_id in (OWNSHIP, INTRUDER):
            docker(aircraft(drone_id), "pkill -f i3dvo_record_state")
        time.sleep(2.0)

        wanted = [(aircraft(OWNSHIP), RECORD_CSV, "drone1.csv"),
                  (aircraft(INTRUDER), RECORD_CSV, "drone2.csv"),
                  (aircraft(OWNSHIP), NODE_LOG, "node.log"),
                  (aircraft(INTRUDER), INTRUDER_RUN_LOG, "intruder_run.log"),
                  (aircraft(OWNSHIP), MISSION_LOG, "ownship_mission.log"),
                  (aircraft(INTRUDER), MISSION_LOG, "intruder_mission.log")]

        for container, source, name in wanted:
            copy = ran(["docker", "cp", f"{container}:{source}",
                        os.path.join(directory, name)])
            if copy.returncode != 0:
                return Step(False, f"could not copy {source} from {container}: "
                                   f"{copy.stderr.strip()}")

        return Step(True, f"artifacts in {directory}")


def fly(scenario, directory, harness_log):
    """Run one scenario. Returns (Step, sitl) -- teardown is the caller's."""
    sitl = Sitl(scenario, harness_log, directory)

    stages = [
        ("stack", sitl.start),
        ("overlay", sitl.install_overlay),
        ("autopilots", sitl.wait_for_px4),
    ]
    for name, stage in stages:
        step = stage()
        sitl.say(f"{name}: {step.detail}")
        if not step.ok:
            return step, sitl

    step = sitl.start_mission(INTRUDER, scenario.intruder_mission)
    sitl.say(f"intruder mission: {step.detail}")
    if not step.ok:
        return step, sitl

    step = sitl.wait_for_line(aircraft(INTRUDER), MISSION_LOG, "Hold station",
                              STATION_S, "the intruder take station")
    sitl.say(f"station: {step.detail}")
    if not step.ok:
        return step, sitl

    step = sitl.start_recorders()
    sitl.say(f"recorders: {step.detail}")
    if not step.ok:
        return step, sitl

    step = sitl.start_node()
    sitl.say(f"node: {step.detail}")
    if not step.ok:
        return step, sitl

    step = sitl.start_mission(OWNSHIP, "i3dvo_ownship.yaml")
    sitl.say(f"ownship mission: {step.detail}")
    if not step.ok:
        return step, sitl

    # The node logs nothing until `/offboard_flag` names our controller, so its
    # first `holding:` line is the moment the aircraft became ours to fly.
    step = sitl.wait_for_line(aircraft(OWNSHIP), NODE_LOG, "holding:",
                              OFFBOARD_S, "the ownship enter offboard")
    sitl.say(f"offboard: {step.detail}")
    if not step.ok:
        return step, sitl

    step = sitl.fire()
    sitl.say(f"trigger: {step.detail}")
    if not step.ok:
        return step, sitl
    bearing = step.value

    step = sitl.wait_for_encounter()
    sitl.say(f"encounter: {step.detail}")
    if not step.ok:
        return step, sitl

    step = sitl.collect(directory)
    sitl.say(f"artifacts: {step.detail}")
    if not step.ok:
        return step, sitl

    return Step(True, "flown", value=bearing), sitl


def evaluate(scenario, directory, bearing, provenance):
    """Measure, parse and score what was flown, and write the three JSON files."""
    measurement = measure(os.path.join(directory, "drone1.csv"),
                          os.path.join(directory, "drone2.csv"),
                          window=[-float("inf"), float("inf")],
                          cruise=(scenario.cruise_speed, 0.0, 0.0))
    log = parse_node_log(open(os.path.join(directory, "node.log")).read())

    verdict = score(scenario, measurement, log, provenance.get("overlay_hash") is not None,
                    bearing)

    write_json(os.path.join(directory, "encounter.json"), measurement or {})
    write_json(os.path.join(directory, "decisions.json"), summarise(log))
    write_json(os.path.join(directory, "verdict.json"), verdict.as_dict())

    return verdict


def write_json(path, payload):
    with open(path, "w") as sink:
        json.dump(payload, sink, indent=2)
        sink.write("\n")


def fixture_digest():
    """sha256 over the files that decide the ENCOUNTER, as opposed to the law.

    `overlay_hash.py` pins `i3dvo`, `aas` and `i3dvo_avoidance` -- what flies.
    It does not pin the mission YAMLs or this file, and those are what changed
    three times on 2026-08-01: the re-aim, the tracked-altitude split, the
    100 m head-on station and the re-aim fallback. Every `run.json` records
    `repo_dirty: true`, so the git head does not pin them either, and without
    this a reader cannot tell from `run.json` alone which staging a run flew --
    only by reading its `harness.log` and inferring. That is exactly what the
    overlay hash exists to make unnecessary.
    """
    digest = hashlib.sha256()

    paths = [os.path.join(MISSIONS_SRC, name)
             for name in sorted(os.listdir(MISSIONS_SRC)) if name.endswith(".yaml")]
    paths.append(os.path.abspath(__file__))

    for path in paths:
        digest.update(os.path.basename(path).encode())
        digest.update(open(path, "rb").read())

    return digest.hexdigest()


def git_state():
    head = ran(["git", "-C", REPO_ROOT, "rev-parse", "HEAD"])
    dirty = ran(["git", "-C", REPO_ROOT, "status", "--porcelain"])
    submodule = ran(["git", "-C", REPO_ROOT, "rev-parse", "HEAD:third_party/aerial-autonomy-stack"])

    return {
        "repo_head": head.stdout.strip(),
        "repo_dirty": bool(dirty.stdout.strip()),
        "aas_submodule": submodule.stdout.strip(),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("scenario", choices=sorted(SCENARIOS))
    parser.add_argument("--results", default=os.path.join(REPO_ROOT, "results", "aas", "sitl"),
                        help="where to write the run's artifacts")
    parser.add_argument("--keep-up", action="store_true",
                        help="leave the containers running afterwards (debugging only; "
                             "an ownship left in OFFBOARD cannot be landed)")
    args = parser.parse_args()

    if shutil.which("docker") is None:
        print("docker is not on PATH", file=sys.stderr)
        return 2

    scenario = SCENARIOS[args.scenario]
    directory = os.path.join(args.results, scenario.name)

    # Cleared, not merged. `run.json` is written whether or not the run flew,
    # but the CSVs, the node log and `verdict.json` are only written when it
    # did -- so a failed re-run would otherwise leave `flown: false` sitting
    # beside the *previous* run's data, and `tests/test_sitl.py` would rescore
    # that data happily. Anything worth keeping goes under `superseded/` by
    # hand, which is where the first automated baseline lives.
    if os.path.isdir(directory):
        shutil.rmtree(directory)
    os.makedirs(directory)

    harness_log = open(os.path.join(directory, "harness.log"), "w", buffering=1)
    harness_log.write(f"# {scenario.name}: {scenario.purpose}\n")
    harness_log.write(f"# started {time.strftime('%Y-%m-%d %H:%M:%S')}\n")

    step, sitl = fly(scenario, directory, harness_log)

    record = {
        "scenario": scenario.name,
        "started": time.strftime("%Y-%m-%d %H:%M:%S"),
        "flown": step.ok,
        "detail": step.detail,
        "approach_bearing_deg": step.value,
        "git": git_state(),
        "provenance": {**sitl.provenance, "fixture_hash": fixture_digest()},
        "staging": {
            "intruder_mission": scenario.intruder_mission,
            "node_params": scenario.node_params,
            "cruise_speed_m_s": scenario.cruise_speed,
            "rpz_m": scenario.rpz,
        },
    }
    write_json(os.path.join(directory, "run.json"), record)

    if step.ok:
        verdict = evaluate(scenario, directory, step.value, sitl.provenance)
        sitl.say(f"VERDICT {verdict.outcome}")
        for check in verdict.checks:
            sitl.say(f"  {'ok  ' if check.ok else 'FAIL'} {check.id}: {check.detail}")
    else:
        sitl.say(f"NOT FLOWN: {step.detail}")

    if not args.keep_up:
        sitl.stop()
    else:
        sitl.say("--keep-up: containers left running; "
                 "run `docker rm -f $(docker ps -q)` when done")

    harness_log.close()

    return 0 if step.ok else 1


if __name__ == "__main__":
    sys.exit(main())
