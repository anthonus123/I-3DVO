# I-3DVO in the aerial-autonomy-stack

Runs the Chapter 3 avoidance law as an offboard reference generator inside
[Jacopo Panerati's aerial-autonomy-stack](https://github.com/JacopoPan/aerial-autonomy-stack)
(AAS), pinned as a submodule at `third_party/aerial-autonomy-stack`. This
replaces the MAVSDK path in `flight/`, which needs a vehicle; AAS brings PX4
SITL, Gazebo and a ground system, so a scenario can be flown on this box.

**AAS is not modified.** No patch, no fork, no edit inside the submodule.

## How it attaches without a patch

AAS's own reference generators are C++ functions in `px4_offboard.cpp`'s
`controller_map_`, chosen by the `controller_name` string in the `Offboard`
action goal. Adding one there would mean a second implementation of the law in
a second language. That is unnecessary, because of three things in AAS's source:

| Fact | Where |
|---|---|
| `/fmu/in/offboard_control_mode` and `/fmu/in/trajectory_setpoint` are both in the uXRCE-DDS bridge's `subscriptions` list, so any DDS participant may publish them | `simulation/simulation_resources/patches/dds_topics.yaml:112,130` |
| A `controller_name` that is not in the map leaves `active_controller_func_` null, and the offboard loop then publishes **nothing** — an explicit failsafe branch, not an accident | `offboard_control/src/px4_offboard.cpp:181-190,338-347` |
| `/offboard_flag` is raised immediately but PX4 is commanded into OFFBOARD only **one second later**, "1sec after the beginning of the reference stream" | `autopilot_interface/src/px4_interface.cpp:598-623` |

So requesting `controller_name: "i3dvo"` silences AAS's generator, and the
one-second grace period is exactly the window our node needs to establish its
setpoint stream before PX4 is asked to accept the mode. `autopilot_interface`
still owns arming, takeoff, the mode switch and landing.

## Layout

- `aas/` (repo root) — the decision layer, pure numpy, no ROS imports:
  `geodesy.py` (WGS84 → local NED), `tracks.py` (`SwarmObs` → intruder state),
  `scenario.py` (preconditions, regime guard, re-plan gate, held target).
  Unit-tested by `tests/test_aas.py` with no ROS 2 installed.
- `ros2/i3dvo_avoidance/` — the ROS 2 node, a thin shell over the above.
- `ros2/missions/` — three behaviour-tree missions: `i3dvo_ownship.yaml`
  (requests the `i3dvo` controller), `i3dvo_intruder.yaml` (an ordinary AAS
  aircraft that never reacts, standing in for Chapter 3's virtual point-mass
  intruder, stationed to cut an **ellipse**) and `i3dvo_intruder_headon.yaml`
  (the same, stationed on the ownship's track to cut a **hyperbola**). They
  carry no timing relationship to each other: `i3dvo_intruder_run` solves the
  intercept from the ownship's live telemetry, which is what removed the
  prediction the first design needed.
- `ros2/install_overlay.sh` — copies the package into the AAS workspace.
- `ros2/sitl_encounter.py` — the harness; `ros2/overlay_hash.py` identifies the
  flown source; `ros2/measure_encounter.py` measures a flown encounter.

The split is the same one `rl/scenario.py` and `rl/env.py` already use, and for
the same reason: everything that can be tested without a simulator is.

## Running it: the harness

```bash
git submodule update --init third_party/aerial-autonomy-stack
(cd third_party/aerial-autonomy-stack/tools_and_docs && ./sim_build.sh)  # ~45 min, once
python3 ros2/sitl_encounter.py baseline        # or gate_3axis, or hyperbola
```

Both lines run **from the repository root** — the subshell around `sim_build.sh`
is not decoration. A sweep was lost on 2026-08-01 to a shell left in
`tools_and_docs`, where every invocation died instantly on `No such file or
directory` and the retry loop simply repeated it.

`ros2/sitl_encounter.py` is the whole run: it refreshes the overlay, brings the
stack up, proves the flown source is this tree, sequences both missions, fires
the encounter, records both aircraft, measures, scores against
`results/aas/SITL_CRITERION.md`, and tears everything down. Artifacts land in
`results/aas/sitl/<scenario>/`. The scenarios are defined in `aas/criterion.py`
and the criterion was committed before any of them was flown.

Three things about it that are not obvious:

- **It must not run headless.** `ground.yml.erb:71` skips QGroundControl when
  `HEADLESS=true`, and PX4 then reports `Preflight Fail: No connection to the
  GCS` indefinitely: `pre_flight_checks_pass` never goes true,
  `px4_interface.cpp:takeoff_handle_goal` rejects every takeoff, and the mission
  node gives up after two rejections. Measured 2026-08-01, and the only symptom
  at mission level is an immediate `Mission Failed!`. So the harness runs with
  the GUI. `AAS_HEADLESS=true` overrides it, and the run will not fly.
- **The overlay in the images is stale, and the harness proves it isn't.**
  `install_overlay.sh` writes the host tree only; `sitl_encounter.py` copies it
  into both aircraft, rebuilds it, and compares `ros2/overlay_hash.py` inside
  each container against the host. A mismatch voids the run (check V1) rather
  than producing a result about unknown code.
- **Teardown is a safety requirement.** A mission node killed mid-`offboard`
  leaves `/offboard_flag` latched, PX4 in OFFBOARD and `land` rejected, with no
  cancel path. `Sitl.stop` is registered with `atexit` and force-removes the
  containers if the polite path does not finish.

To score a run again without re-flying it, or to score an old one:

```bash
python3 ros2/measure_encounter.py results/aas/sitl/baseline/drone{1,2}.csv
python3 -m pytest tests/test_sitl.py     # re-derives every committed verdict
```

## Running it by hand

The harness is the supported path; this is what it does, if you need to drive it
yourself. Note `DEV=true` does *not* start the simulation — see AAS's README.

```bash
./ros2/install_overlay.sh
cd third_party/aerial-autonomy-stack/tools_and_docs
NUM_QUADS=2 DEV=true ./sim_run.sh
```

Then in the aircraft container:

```bash
colcon build --packages-select i3dvo_avoidance && source install/setup.bash
ros2 run i3dvo_avoidance i3dvo_avoidance \
  --ros-args -r __ns:=/Drone$DRONE_ID -p use_sim_time:=true
```

The node runs on the ownship only. Then start one mission per aircraft:

```bash
# Drone 1, the ownship
ros2 run mission mission --conops i3dvo_ownship.yaml \
  --ros-args -r __ns:=/Drone1 -p use_sim_time:=true
# Drone 2, the intruder
ros2 run mission mission --conops i3dvo_intruder.yaml \
  --ros-args -r __ns:=/Drone2 -p use_sim_time:=true
```

Re-run `install_overlay.sh` after editing `i3dvo/` or `aas/`; it vendors both
into the package so `find_packages()` installs them, with no pip step. A
symlink cannot be used: `sim_run.sh` bind-mounts only `aircraft/aircraft_ws/src`,
so anything pointing outside it dangles inside the container.

## Two things that will bite, by design

**The law is only trustworthy in the geometry the 2021 campaign flew.**
`aas.scenario.regime_reason` refuses to turn outside it and logs why. Two
defects the port reproduces faithfully were never exercised by the flight tests
and are common in AAS:

- **D12** — `optimal_plane` divides by `sin(theta)`, so a *level* encounter
  collapses the "optimal" plane to a fixed vertical one regardless of azimuth.
  Level cruise is AAS's normal case.
- **D8** — `elevation_azimuth` uses plain `arctan(dy/dx)`, which loses the
  quadrant once the intruder is not ahead.

Neither is fixed here. Fixing them in `i3dvo/` would break the 47-run bit-exact
reproduction of the recorded logs, so they are **detected and reported**
instead. A run that leaves the validated regime says so rather than quietly
returning a wrong plane.

Two consequences for designing an encounter, both narrower than they look:

- **The ownship must fly roughly north, with the intruder approaching from the
  north.** The guard's "intruder ahead" test is `delta_x > 0`, and under **D1**
  the law runs NED-inertial with no body rotation, so that is *geographic
  north*, not the ownship's heading. A perfectly valid head-on encounter flown
  southbound is rejected. This is a consequence of D1 + D8, not a choice; the
  2021 campaign satisfied it implicitly by always flying north.
- **The elevation offset lives in a narrow band**: above ~2 deg or the guard
  rejects it (D12), below the collision cone's half-angle or the two miss and
  the law never engages. At `rpz = 1 m` that is roughly 0.3-1.0 m of vertical
  separation for an encounter closing from 10 m. The shipped missions use
  0.5 m, which holds the band from 10 m separation down to 3 m. The ownship is
  the higher of the two, because **D2** makes every escape a climb — it has to
  climb away from the intruder rather than into it.
- **The intruder's track is offset 2 m laterally, and that decides the conic.**
  Measured by sweeping `d_sens`, `buffer_rate`, closing speed and offset: a
  perfectly symmetric head-on encounter cuts a **hyperbola** at every setting —
  the branch with no golden-log coverage — while 2 m of lateral offset cuts an
  **ellipse**, which is what all 47 reproducible 2021 runs cut. Nothing else
  changed the branch. This is why the campaign's run names look like
  `InitPos[13 -2 7]`.
- **Keep to a flat world.** Altitudes in the missions are per-drone PX4-local
  (referenced to each vehicle's own home) while tracks arrive as absolute LLA,
  so the 0.5 m split is only real if both aircraft spawn on ground of the same
  elevation. The default world `impalpable_greyness` is a flat `ground_plane`
  with no heightmap; one with terrain relief would break the geometry silently.

**`/tracks` is 1 Hz** (`px4_offboard.cpp:97`), against the 20 Hz telemetry the
Chapter 3 loop ran on. Ownship state is therefore taken from
`fmu/out/vehicle_local_position_v1` at 100 Hz, and intruder tracks are
dead-reckoned forward between updates and clamped at 2 s, as AAS's own
`traj_ref_predictive_rendezvous` does. This is a real degradation of the
sensing assumption and is not something the thesis results cover.

Two smaller notes: `DroneObs.altitude_m` is AMSL for PX4 and ellipsoidal for
ArduPilot (`state_sharing_node.cpp:92,109`), which is harmless because
`escape_velocity` only uses `x_int - x_own` and a common datum offset cancels —
measured in `tests/test_aas.py` — but a mixed-autopilot swarm is not supported.
And the thesis law is strictly pairwise, so with several tracks in range the
nearest is chosen, which the thesis does not validate.

## Status

**Flown.** The AAS images are built on this box, the law has resolved
protected-zone breaches in PX4 SITL by hand (2026-07-31, `results/aas/`) and
through the harness (2026-08-01, `results/aas/sitl/`), and every run is scored
against a criterion committed before the first of them.

**No number in the thesis has been re-measured through this path, and none can
be.** The scope limit above is unchanged: 1 Hz `/tracks` against Chapter 3's
20 Hz, D8 and D12 live and detected-rather-than-fixed, and designed encounters
rather than a sampled population. What this path shows is that the ported law
engages and resolves a conflict inside a loop it was never tuned for.
