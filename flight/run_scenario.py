"""Run one I-3DVO flight-test scenario.

Preflight (Section 3.2): power the vehicle, SSH to the companion computer, start
`mavsdk_server`, then arm in manual and take off in position mode to 3-6 m.
Switch to offboard and run this. Land manually in position mode afterwards.

    python3 -m flight.run_scenario --intruder 13 -2 7 --dsens 15 --speed 2

The intruder offset is relative to the collision point, matching how the 2021
runs were named (`InitPos[13 -2  7]`).
"""

import argparse
import asyncio

from .mission import AvoidanceMission, ScenarioConfig


def parse_args():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--intruder", nargs=3, type=float, required=True,
                   metavar=("N", "E", "D"),
                   help="intruder start, as an offset from the collision point")
    p.add_argument("--dsens", type=float, required=True,
                   help="sensing distance [m]")
    p.add_argument("--speed", type=float, default=2.0,
                   help="ownship speed [m/s] (default: 2)")
    p.add_argument("--time-to-collision", type=float, default=5.0,
                   help="seconds to the conflict; 10 for test cases 1-18")
    p.add_argument("--scenario-time", type=float, default=7.0,
                   help="total scenario duration [s]; 12 for test cases 1-18")
    p.add_argument("--tolerance", type=float, default=0.25,
                   help="velocity error gate [m/s]; 0.04 for test cases 1-18")
    p.add_argument("--rpz", type=float, default=1.0,
                   help="protected-zone radius [m]")
    p.add_argument("--buffer-rate", type=float, default=1.0,
                   help="intruder turn-rate allowance w; 1.0 reproduces most "
                        "2021 logs despite the archived scripts saying 2.0")
    p.add_argument("--output", default=".", help="where to write the run")
    p.add_argument("--server", default="localhost")
    p.add_argument("--port", type=int, default=50040)
    return p.parse_args()


def main():
    args = parse_args()
    config = ScenarioConfig(
        intruder_offset=args.intruder,
        d_sens=args.dsens,
        speed=args.speed,
        time_to_collision=args.time_to_collision,
        scenario_time=args.scenario_time,
        velocity_tolerance=args.tolerance,
        rpz=args.rpz,
        buffer_rate=args.buffer_rate,
        output_root=args.output,
    )
    mission = AvoidanceMission(config, args.server, args.port)
    asyncio.get_event_loop().run_until_complete(mission.run())


if __name__ == "__main__":
    main()
