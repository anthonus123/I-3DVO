"""PX4/MAVSDK offboard mission that flies one I-3DVO avoidance scenario.

Thesis Chapter 3. The companion computer runs this; PX4 keeps state estimation
(EKF2) and the velocity controller. We only supply velocity set-points.

Sequence (Section 3.2): the pilot takes off and hands over in offboard mode ->
the ownship accelerates north toward the collision point -> once it holds the
target velocity the scenario clock starts and the virtual intruder is spawned ->
the avoidance law issues velocity set-points until the scenario ends -> hold,
and the pilot lands manually.

No try/except anywhere: MAVSDK failures are detected by asking the vehicle what
state it is in, not by catching.
"""

import asyncio
import time

import numpy as np
from mavsdk import System
from mavsdk.offboard import PositionNedYaw, VelocityNedYaw

from i3dvo import Params, escape_velocity

from .intruder import VirtualIntruder
from .recorder import RunRecorder

TELEMETRY_RATE_HZ = 20


class ScenarioConfig:
    """One flight-test case. Defaults are Table 3.3, test cases 19-23."""

    def __init__(self, intruder_offset, d_sens, speed=2.0,
                 collision_offset=(10.0, 0.0, 0.0), time_to_collision=5.0,
                 scenario_time=7.0, velocity_tolerance=0.25, rpz=1.0,
                 buffer_rate=1.0, output_root="."):
        self.intruder_offset = np.asarray(intruder_offset, dtype=float)
        self.collision_offset = np.asarray(collision_offset, dtype=float)
        self.d_sens = d_sens
        self.speed = speed
        self.time_to_collision = time_to_collision
        self.scenario_time = scenario_time
        self.velocity_tolerance = velocity_tolerance
        self.output_root = output_root
        # buffer_rate defaults to 1.0: that is what reproduces most of the 2021
        # flight logs, even though the archived scripts all said 2.0. See
        # CLAUDE.md, divergence D6.
        self.params = Params(rpz=rpz, d_sens=d_sens, buffer_rate=buffer_rate)

    @property
    def label(self):
        return f"[{' '.join(str(int(v)) for v in self.intruder_offset)}]"


class AvoidanceMission:
    """Flies one scenario against a virtual intruder."""

    def __init__(self, config, server_address="localhost", port=50040):
        self.config = config
        self.drone = System(mavsdk_server_address=server_address, port=port)
        self.recorder = RunRecorder(config.output_root, config.label)

        self.position = np.zeros(3)
        self.velocity = np.zeros(3)
        self.attitude = np.zeros(3)
        # Fixed once the ownship is established on the collision course; the
        # virtual intruder is placed relative to it.
        self.collision_point = None
        self._state_updates = asyncio.Queue()

    # -- connection -------------------------------------------------------

    async def connect(self):
        await self.drone.connect()
        await self.drone.offboard.set_position_ned(PositionNedYaw(0, 0, 0, 0))
        await self.drone.offboard.set_velocity_ned(VelocityNedYaw(0, 0, 0, 0))

    async def start_offboard(self):
        """Enter offboard mode, then confirm we are actually in it.

        `offboard.start()` raises on rejection, so instead of catching we send a
        neutral set-point first (PX4 requires a set-point stream before offboard
        will engage) and then verify with `is_active()`.
        """
        await self.drone.offboard.set_velocity_ned(VelocityNedYaw(0, 0, 0, 0))
        await self.drone.offboard.start()

        active = await self.drone.offboard.is_active()
        if not active:
            print("Offboard mode did not engage; aborting scenario.")
            return False
        return True

    # -- observers --------------------------------------------------------

    async def watch_position_velocity(self):
        await self.drone.telemetry.set_rate_position_velocity_ned(TELEMETRY_RATE_HZ)
        async for s in self.drone.telemetry.position_velocity_ned():
            self.position = np.array([s.position.north_m, s.position.east_m,
                                      s.position.down_m])
            self.velocity = np.array([s.velocity.north_m_s, s.velocity.east_m_s,
                                      s.velocity.down_m_s])
            await self._state_updates.put((self.position, self.velocity))

    async def watch_attitude(self):
        await self.drone.telemetry.set_rate_attitude(TELEMETRY_RATE_HZ)
        async for a in self.drone.telemetry.attitude_euler():
            self.attitude = np.array([a.roll_deg, a.pitch_deg, a.yaw_deg])

    async def next_state(self):
        return await self._state_updates.get()

    # -- scenario ---------------------------------------------------------

    async def accelerate_to_collision_course(self):
        """Fly at the collision point until the velocity settles.

        The collision point is re-referenced to the live position each cycle, so
        the ownship converges on the commanded speed rather than on a fixed
        waypoint that drift would corrupt.
        """
        position, velocity = await self.next_state()
        target = position + self.config.collision_offset
        commanded = (target - position) / self.config.time_to_collision

        while np.linalg.norm(commanded - velocity) > 0.05:
            position, velocity = await self.next_state()
            target = position + self.config.collision_offset
            commanded = (target - position) / self.config.time_to_collision
            await self.drone.offboard.set_velocity_ned(
                VelocityNedYaw(*commanded, 0.0))

        self.collision_point = target
        print(f"Collision point: {target}")
        return commanded

    async def run_avoidance(self, v_target):
        """The avoidance loop: sense, solve, command, log."""
        cfg = self.config
        intruder = VirtualIntruder.offset_from(
            self.collision_point, cfg.intruder_offset, cfg.time_to_collision)

        start = time.time()
        elapsed = 0.0

        while elapsed < cfg.scenario_time:
            elapsed = time.time() - start
            position, velocity = await self.next_state()
            int_pos, int_vel = intruder.state(elapsed)
            d_oi = np.linalg.norm(position - int_pos)

            self.recorder.add(elapsed, position, velocity, self.attitude,
                              int_pos, int_vel, d_oi, cfg.params.rpz, v_target)

            if d_oi > cfg.d_sens:
                continue

            # Only re-solve once the vehicle has settled onto the previous
            # set-point. Section 4.2.3 makes the same argument for the RL agent:
            # otherwise the ownship chases a target it never reaches.
            if np.linalg.norm(v_target - velocity) >= cfg.velocity_tolerance:
                continue

            solution = escape_velocity(position, velocity, int_pos, int_vel,
                                       cfg.params, v_current_target=v_target)
            self.recorder.note_solution(solution)

            if not solution.engaged:
                continue

            v_target = solution.v_target
            await self.drone.offboard.set_velocity_ned(
                VelocityNedYaw(*v_target, 0.0))
            print(f"t={elapsed:5.2f}  d={d_oi:6.2f}  {solution.conic:9s} "
                  f"turn={solution.turn_angle:+.3f}  k={solution.gain}  "
                  f"v_target={np.round(v_target, 3)}")

        await self.drone.action.hold()

    async def run(self):
        await self.connect()
        if not await self.start_offboard():
            return None

        loop = asyncio.get_event_loop()
        observers = [loop.create_task(self.watch_position_velocity()),
                     loop.create_task(self.watch_attitude())]

        v_target = await self.accelerate_to_collision_course()
        await self.run_avoidance(v_target)

        for task in observers:
            task.cancel()

        run_dir = self.recorder.write()
        print(f"Run written to {run_dir}" if run_dir else "Nothing recorded.")
        return run_dir
