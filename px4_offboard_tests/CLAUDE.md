# px4_offboard_tests: SITL, hover test, teleop and Nav2 goal following (notes for Claude)

ROS 2 Offboard control of PX4 over uXRCE-DDS, in a laptop SITL (Gazebo and AirSim / CARLA-Air).
This file covers the cmd_vel teleop and the Nav2 goal follower added on 2026-11-25, and the
SITL setup they run on.

## Status (2026-11-26)

| Piece | State |
|---|---|
| `hover_test` | Flown in SITL by the user: OK. |
| `hover_and_move` | New 2026-11-26 (user: separate file, waypoints on the command line): hover_test's flow plus `-w FORWARD RIGHT` (repeatable) from the take-off point in the start heading's frame; position setpoint slewed at `move_speed_mps`, hold at each, Land at the last. Checked offline (args, config, frame maths). Flown in SITL by the user 2026-11-26: OK. |
| `rate_hover_test` | New 2026-11-27 (user asked for a body-rate + thrust hover test in the same Gazebo SITL). PX4 takes off in position Offboard, then the node flies with `OffboardControlMode.body_rate` + `VehicleRatesSetpoint` (own position/velocity/attitude loops, PX4 v1.17 default gains), hover + 8 setpoint steps, hands back to PX4 position control, Land. Checked offline: compiles, config loads, quaternion round trip, controller signs at several headings. **First SITL run 2026-11-27: completed, no abort.** It showed two problems: rates were sent before PX4 applied the mode switch, and hover_thrust was 0.60 instead of the measured 0.74 (design notes below). **Second run with both fixed (same day): clean.** The handover is smooth (thrust 0.744 to 0.747 at the switch), largest z error in the hover is 0.06 m instead of 0.34 m, and there was no abort. **Split the same day** (user: step 1 of the rate-control roadmap) into `rate_supervisor.py` (safety and flow), `rate_control.py` (controller interface and `px4_cascade`) and `rate_hover_test.py` (step sequence and main), and added `--monitor`. The split was checked offline: `px4_cascade` is identical to the flown controller over 300 random states; the supervisor's logic was driven with fake messages (whole flow, every abort path, output clamping, monitor with invalid xy). **Flown after the split (2026-11-27): clean, same as before.** PX4 switched in 189 ms with a smooth handover (thrust 0.743 to 0.745). Largest hover z error was 0.03 m, steps ended within 0.05 m xy / 0.01 m z, no abort. Timing: inputs ≤ 18 ms old, tick ≤ 11 ms, controller ≤ 0.1 ms. The z offset was gone this run because the EKF's vz bias was small (−0.003 m/s), which fits the vz-bias explanation. `monitor:=true` ran at the same time (it sends nothing): sign check OK, attitude 100 Hz, local position 50 Hz. Its reference stayed on the ground, so the flight checked the signs: lifted gave thrust 0.65, forward gave pitch +, right gave roll −, clockwise gave yaw −, all as expected. |
| `rate_teleop` (cmd_vel -> body rates + thrust) | New 2026-11-27 (user: fly teleop_twist_keyboard through the rate controller). It uses the same supervisor and `px4_cascade`, with a `TwistSource` reference source built from teleop.py's move / brake / hold logic plus soft limits. The session ends on `/rate_teleop/land` (std_msgs/Empty) or after `session.max_s`. The orchard config takes off to 3 m and the soft floor is 2.6 m. Checked offline with a kinematic fake drone (keys, braking, yaw, soft height and fence, land topic, return 8.1 m). **Flown in SITL by the user 2026-11-27: clean.** PX4 switched in 359 ms. 188 s under rate control: 16.6 m flown, up to 4.8 m from take-off, 0.32 m/s top speed, height 3.00–3.06 m. Hold errors ≤ 0.06 m xy / 0.04 m z, tilt ≤ 2.2°. Land topic, then a 1.1 m return, Land, disarm. One laptop-side hiccup at about 221 s: inputs 59 ms old and rate setpoints 36 ms apart in the PX4 log, while PX4 still published attitude every 4 ms and position every 8 ms. That is below the 100 ms abort. |
| `rate_manual` + `rate_keys` (p, q, r, T by hand) | New 2026-11-27 (user: "I want to pass p,q,r,T only"). No controller: the operator's `VehicleRatesSetpoint` on `/rate_manual/cmd` goes to PX4 as it is, through the supervisor (checks, output limits, heartbeat, take-off / handback / Land by PX4). `rate_keys` is a keyboard node (own terminal): taps are 30 deg/s x 0.1 s rate pulses (3 deg each), thrust in sticky 0.01 steps from 0.744. **2026-11-30 (user: arrows + live readout, stay fully manual):** the keys are `keys.layout` in the config. Both configs use Up/Down pitch, Left/Right roll, j/l yaw, i/k thrust, h hover T, c stop turning, x land: no W A S D, Space or P, which do things in the CARLA-Air window. `split_keys` parses arrow escape sequences (ESC [ / ESC O, split reads kept). The status line (`keys.status_hz` 10) adds roll, pitch, height above PX4's origin, vertical and horizontal speed from `vehicle_attitude` / `vehicle_local_position`. It is display only, fed by an executor thread, and shows "--" when the data is older than 0.5 s. Checked offline (key parsing, both layouts, layout errors, status text); not flown. Checked offline with a rigid-body fake drone: waits in the hover for input (lands after `wait_s` without it), forwarding, clamping, stale input / bad message / tilt aborts, land key, dry run; teleop path unchanged. Not flown yet; needs a rebuild (new nodes). |
| `carla_sitl.launch.py` (CARLA-Air instead of Gazebo) | New 2026-11-30 (user: "a similar solution over carlaAir", then chose AirSim's Blacksheep frame over an exact x500). PX4 v1.17 airframe 10016 none_iris + CARLA-Air's AirSim PX4Multirotor in lockstep; same agent and topics. Phase 0 flown by the user through `~/airsim_sim/airsim.sh` (QGC take-off, 3 m hover): clean, see "CARLA-Air SITL" below. **Launch run by the user 2026-11-30 with `hover_test` (hover_test_sitl.yaml): clean** after the `px4_mode` fix (log 08_10_41.ulg). AirSim switched PX4 to Manual again at 0.4 s, and px4_mode set Hold at 2.8 s. hover_test: armed + Offboard in 0.1 s, 1 m climb, 3 s hold, drift 0.09 m, landed, disarmed. **`rate_hover_test_carla.yaml` flown the same day: completed, no abort** (log 08_12_48.ulg).
- Handover took 329 ms. Hover errors: xy ≤ 0.05 m, z ≤ 0.07 m. Mean thrust 0.422, so the config value is right. The up/down step is clean.
- Sideways 0.3 m steps reach the target in about 2 s, then overshoot 0.12–0.19 m in a ~3.5 s swing. They end 0.04–0.12 m off; Gazebo ended within 0.05 m.
- The 30° yaw step overshoots 7° and pushes xy 0.18 m.
- PX4 rate tracking: lag 36–44 ms, error 0.005 rad/s.
- **Suspects:**
  - AirSim's GPS is 0.2 s late by default (`GpsSimpleParams` update_latency), while PX4 assumes `EKF2_GPS_DELAY` 10 ms (px4-rc.mavlinksim). The profile now sets the Gps `UpdateLatency` to 0.01. GPS innovations were small, so this is not proven.
  - AirSim's drag is quadratic with a 0.1 m/s cutoff, so it gives almost no damping at step speeds; Gazebo's rotor drag does damp.
- **Re-run with GPS UpdateLatency 0.01 (log 08_19_07.ulg): the GPS delay was the cause.**
  - Sideways overshoot dropped from 0.12–0.19 m to 0.06–0.07 m, and the steps end within 0.03–0.04 m.
  - The yaw step's xy push dropped from 0.18 m to 0.02 m.
  - Hover spread dropped from 0.05–0.07 m to 0.015–0.023 m.
  - GPS velocity innovations dropped from 0.017 to 0.006 m/s rms.
  - The remaining tail is the slow velocity integrator, as in Gazebo.
  - This handover took 19 ms, because the 2 Hz control-mode publish happened to come right after.
- **First `rate_manual_carla` run (2026-11-30): aborted at the 1.0 m floor, 11 s after the handover.** This was the physics, not a bug.
  - No key was pressed: T stayed 0.420 and the rates stayed 0.
  - T was 0.002 below the real hover thrust (0.422), which gives 0.0295 m/s² down. Measured 0.031: −0.34 m/s and 2 m lost.
  - The 0.2° roll left over at the handover gives g·tan = 0.034 m/s² sideways. Measured 0.030: 0.33 m/s, 1.9 m.
  - `rate_manual_carla.yaml` now sets keys.hover_thrust 0.422 and thrust_step 0.002 (0.03 m/s² per press). A 3° tap is too coarse to trim 0.2°.
  - The user chose to stay fully manual (no assist). After the second run they asked for arrow keys and a live readout in rate_keys (see the status row).
- `rate_teleop_carla.yaml` and `rate_manual_carla.yaml` were made the same day: hover thrust 0.42, beach heights (abort floor 1.0 m, teleop soft floor 1.5 m). They load through the tools' loaders; not flown. |
| `vel_to_rates` (cmd_vel -> p, q, r, T only; QGC takes off and lands) | New 2026-11-30.
- User: "a node which only converts the command velocities to thrust, 3D body rates", take-off and landing from QGC, take-off hover 25 m.
- No supervisor flow. It streams a body_rate-only heartbeat only while ready: telemetry fresh, estimate valid, height inside `abort` min..max above PX4's local origin, inside the fence around it. Otherwise PX4 refuses Offboard.
- When `vehicle_control_mode` (50 Hz) shows armed + Offboard + rates only, it engages: `TwistSource.start(origin=(0,0,0))` holds there, and cmd_vel flies through `px4_cascade`.
- It stops sending rates the tick PX4 leaves Offboard.
- Abort (tilt, held-position errors, band, fence, stale / invalid inputs, controller failure) and `session.land_topic` (x in twist_keys) send DO_SET_MODE Hold (1, AUTO 4, LOITER 3), resent every 0.5 s. It keeps holding with the controller (or Offboard position control if the controller or estimate failed) until PX4 leaves Offboard.
- Ctrl-C: Hold + position control ×3.
- Configs `vel_to_rates_{carla,sitl}.yaml`; `launch/vel_to_rates.launch.py` (default carla config, `dry_run:=`).
- `carla_sitl.yaml` px4.params sets `MIS_TAKEOFF_ALT 25`.
- **QGC's Takeoff button does not use MIS_TAKEOFF_ALT** (log 09_32_00.ulg, 2026-11-30).
  - It sends NAV_TAKEOFF with an explicit altitude: 123.46 m AMSL = home 120.42 + 3.05, apparently QGC's 10 ft default. PX4 obeys it, so the drone hovered at 3.05 m (the Phase 0 flight too).
  - To get 25 m: drag QGC's altitude slider to 25 before confirming, or pick the Takeoff flight mode and arm (no altitude sent, so MIS_TAKEOFF_ALT applies).
  - Already airborne: use QGC's Change Altitude action.
- Checked offline: an isolated-domain run (ROS_DOMAIN_ID 231) with recorder publishers covering ready / engage / forward / leave / abort / hold topic / invalid estimate / band / Ctrl-C / disarm; launch evaluated. Not flown; needs a rebuild. |
| `twist_keys` (numpad cmd_vel keyboard for rate_teleop) | New 2026-11-30 (user: numpad keys, + / - for height). It replaces teleop_twist_keyboard, whose keys are fixed.
- Publishes Twist / TwistStamped on `cmd_vel.topic` at `keyboard.publish_hz`. Each press moves that axis at the set speed for `keyboard.hold_s` (0.7 s), so held keys keep moving through auto-repeat.
- Keys (`keyboard.layout`): 8 / 2 forward / back, 4 / 6 slide, + / - up / down, 7 / 9 turn, 5 stop, * and / scale all speeds by `speed_step`, x land topic.
- Start speeds come from `keyboard.speed_*`, capped by `limits`. The status line is the same as rate_keys' (Telemetry).
- `split_keys` also decodes application-keypad sequences (ESC O p..y, k, m, j, o) and Enter. Arrows arriving give a NumLock hint.
- rate_keys / twist_keys `--config` now take a bare name (package config folder) or a path.
- **Same day, after the first flight** (user: turning and sliding not smooth). The log showed that pressing 4 or 7 while holding 8 stopped the forward motion 0.8 s later: a terminal auto-repeats only the last key.
  - Fix: `keyboard.release: x11` (XQueryKeymap via ctypes; X11 session confirmed). A move key starts when it arrives in the terminal, lasts at least `tap_s` (0.15), then lasts while physically held; several keys at once, and the latest wins per axis.
  - `timing` keeps the old hold_s behaviour (ssh / Wayland).
- Checked offline (fake key states; real keycodes resolve: numpad 8 = 80). Not flown. |
| `teleop` (cmd_vel -> PX4) | Flown in SITL with teleop_twist_keyboard by the user: works. |
| Nav2 goal follower | Written and checked offline (frame maths, parameter names, launch evaluation). **Not run yet.** SITL / Jazzy only. |
| Waypoint follower + `mission.launch.py` (orchard zigzag) | Flown in SITL by the user 2026-11-26 (bag `orchard_2026-11-26-14-02-53`): all 8 waypoints, 51.3 m in 184 s, 3.16-3.25 m high. |
| VIO evaluation (record, sim_bag_to_gt, sim_vio_compare) | record + sim_bag_to_gt ran OK on that bag (PX4 vs ground truth 0.04 m rms xy after the fit; z offset 0.214 m, which fits base_link 0.24 m above the model frame). OpenVINS and sim_vio_compare not run yet. That bag starts hovering (recorder started after take-off): OpenVINS needs `zupt:=start`. |
| `orchard_px4` world (now the sitl.yaml default) | Flown 2026-11-26: real-time factor 1.0 with the camera. |
| D435i camera on the SITL drone (`d435i` in sitl.yaml) | Flown 2026-11-26: bag rates 25.0 / 25.0 / 249.9 Hz (infra1 / infra2 / IMU), ground truth 250 Hz with a 4 ms largest gap. Image content and VIO not checked yet. |
| `carla_d435i` (D435i stereo + IMU in CARLA-Air) | New 2026-12-07 (user: teleop in Town10HD with OpenVINS live, ROS 2 Jazzy). `carla_sitl.yaml` `d435i` section; the launch adds the cameras to AirSim's settings and starts the node's two parts with PX4. Checked offline only (config, settings, TF chain through vio_humble's `realsense_to_vins.frame_pose`, restamp maths); not run. See "CARLA-Air D435i" below. |

## Working rules for this package

- Don't start sims, nodes or launches yourself. Write the files, then give the user the
  commands; they run them and paste the output. Read-only checks are fine: reading files,
  importing modules, evaluating a launch's `setup()` without starting processes, `strings`
  on libraries.
- Use launch files that read YAML. Don't write `.sh` wrappers or lists of terminal commands.
- No defaults in code. Every value comes from YAML, and a missing key stops the program with
  the key's name. Scripts take `--config <yaml>`, plus `--dry-run` where it makes sense.
- Don't commit or push unless asked. Don't write synthetic test data.
- This is an ament_python package in the git repo px4_sitl_simulations (cloned as
  `~/px4_sitl_ws/src/px4_sitl_simulations` with `git clone --recursive`; install steps in its README.md). Everything
  comes from that repo (2026-12-08, user): submodules `px4_msgs` (release/1.17), `Micro-XRCE-DDS-Agent` (v2.4.3) and
  `firmware/PX4-Autopilot` (v1.17.0; `firmware/COLCON_IGNORE` keeps colcon and rosdep out of PX4's own package.xml
  files; PX4 is built with make in px4shell). The package is built with
  `colcon build --symlink-install --packages-select px4_offboard_tests` (the workspace uses
  symlink-install).
  - Edits to existing launch, config or node files are live: the installed files are symlinks
    into `src`.
  - A new file needs a rebuild. setup.py globs `config/*.yaml`, `config/airsim/*.json`, `config/nav2/*.{yaml,rviz}` and
    `launch/*.launch.py`; a new node also needs a `console_scripts` entry.
- Run: `ros2 launch px4_offboard_tests <name>.launch.py`. Nodes: `hover_test`, `teleop`,
  `px4_tf`, `free_map` (`ros2 run px4_offboard_tests <node> --config <yaml>`).
- `config:=<name>.yaml` looks a bare file name up in the package's `config/` (share dir); a path
  is used as given. The launch files run the nodes as `lib/px4_offboard_tests/<node>` with
  `ExecuteProcess` and `--config`.

## Environment (laptop SITL)

| | Laptop SITL |
|---|---|
| PX4 | v1.17.0 at `~/px4_sitl_ws/src/px4_sitl_simulations/firmware/PX4-Autopilot` (build `build/px4_sitl_default`) |
| ROS | Jazzy, domain 0 (`ROS_DOMAIN_ID` unset) |
| px4_msgs | release/1.17: the repo's submodule `px4_msgs/`, built in `~/px4_sitl_ws` (source this; the agent is a submodule too) |
| Agent | started by `sitl.launch.py`, UDP 8888 |
| Status / local position topics | `/fmu/out/vehicle_status_v1`, `/fmu/out/vehicle_local_position_v1` |

- Unversioned, so no suffix: `/fmu/in/offboard_control_mode`,
  `/fmu/in/trajectory_setpoint`, `/fmu/in/vehicle_command`, `/fmu/out/vehicle_odometry`.
  PX4 adds `_v<N>` only when a message's MESSAGE_VERSION is above 0.
- A wrong topic name fails silently: there's no error, just no data.
- Don't source `~/ros2_px4_ws`. Its px4_msgs comes from PX4 main and doesn't match v1.17.
- QGC on the laptop is 5.1.5: `~/Downloads/QGroundControl-x86_64.AppImage`.

## How the pieces connect

QGC doesn't connect to ROS 2, Gazebo or RViz. PX4 is in the middle, with a separate link to each:

```
                 gz-transport                              MAVLink, UDP
  Gazebo  <-------------------->  PX4 SITL  <------------------------------>  QGC
 (gz sim)   sensors, clock ->     (px4 -d)    PX4 port 18570 -> QGC port 14550
            <- motor commands         |
                                      | uXRCE-DDS, UDP 8888
                                      v
                               MicroXRCEAgent
                                      | DDS (ROS_DOMAIN_ID)
                                      v
                    ROS 2: teleop.py, px4_tf.py, Nav2  -->  RViz
```

- **Gazebo <-> PX4: gz-transport** (Gazebo's own messaging, not ROS).
  - PX4's `gz_bridge` module (`src/modules/simulation/gz_bridge/GZBridge.cpp`) subscribes to
    `/world/<world>/clock`, so PX4 runs on sim time. It also reads the IMU, magnetometer,
    barometer, GPS or flow, and odometry topics.
  - It sends motor speeds back to Gazebo.
  - There's no `ros_gz_bridge` here, so Gazebo never appears on ROS 2.
- **PX4 <-> QGC: MAVLink over UDP.**
  - `ROMFS/px4fmu_common/init.d-posix/px4-rc.mavlink` starts the ground-station link on local
    port 18570. With no `-o` option, it sends to port 14550, the default
    (`mavlink_main.h:96`). QGC listens on 14550 by default, so it finds the sim without setup.
  - QGC sends arm, takeoff and mode commands, plus the virtual joystick's MANUAL_CONTROL
    messages. That joystick is why PX4 thinks it has RC.
  - It receives the heartbeat, attitude, position and status text.
  - A second link (14580 -> 14540) is for MAVSDK or MAVROS. Nothing here uses it.
  - MAVLink ignores `ROS_DOMAIN_ID`.
- **PX4 <-> ROS 2: uXRCE-DDS.**
  - `rcS:324` starts `uxrce_dds_client`, which sends to the agent on UDP 8888
    (`PX4_UXRCE_DDS_PORT`).
  - The agent turns uORB topics into `/fmu/out/*` and `/fmu/in/*` on `ROS_DOMAIN_ID`.
  - This is the only link the scripts use.
- **ROS 2 <-> RViz: ordinary ROS topics.**
  - RViz shows `/tf` and `/odom` from px4_tf.py, plus `/map`, `/plan` and the costmaps.
  - The RViz goal goes out on `/goal_pose` to bt_navigator.

QGC and ROS 2 affect each other only through PX4:
- **Offboard in QGC:**
  1. QGC sends a MAVLink command.
  2. The commander sets `nav_state = 14`.
  3. The agent publishes it as `/fmu/out/vehicle_status_v1`.
  4. teleop.py sees it and starts sending setpoints.
- **Nav2 driving:**
  1. Nav2 publishes `cmd_vel`.
  2. teleop.py sends `/fmu/in/trajectory_setpoint`.
  3. PX4 sends motor speeds to Gazebo, and Gazebo sends new sensor data back.
  4. The estimator updates the position.
  5. QGC's map (MAVLink) and RViz (`/odom`) both show the move.

QGC shows the latitude and longitude PX4 reports. RViz shows local coordinates from where the
estimator started. Both come from the same PX4 estimate, not from Gazebo directly.

## Files

| File | Role |
|---|---|
| `launch/sitl.launch.py`, `config/sitl.yaml` | Laptop sim: gz server and gz window (separate processes, clean env, PX4's `rootfs/gz_env.sh`), then `px4 -d` once the world clock exists, `px4.params` set with `px4-param` after start-up, the agent, and QGC. With `d435i.enabled` it also builds and spawns the camera drone, attaches PX4 to it, and runs the camera's bridge and TF. |
| `launch/carla_sitl.launch.py`, `config/carla_sitl.yaml`, `carla_sitl_mountains.yaml`, `carla_sitl_savannah.yaml` | Laptop sim in an AirSim world.
- `world.kind`: `carla_air` (CarlaAir.sh + map / quality) or `airsim` (a packaged Microsoft AirSim 1.8.1 world: its Binaries/Linux executable run directly with `-settings=`, since its .sh doesn't exec).
- The configs are for Town10HD, LandscapeMountains and Africa_Savannah. They have the same PX4 / Blacksheep / Hold setup; the mountain and savannah worlds were added 2026-11-30 and are not flown with PX4.
- Settings profile (2026-12-08): ships in `config/airsim/px4_blacksheep.json`; `world.settings_profile: px4_blacksheep.json` (a bare name) is looked up there, a path is used as given. `~/airsim_sim/settings/` keeps the original for airsim.sh.
- Earlier description: writes the AirSim settings profile (`~/airsim_sim/settings/px4_blacksheep.json`) to `~/Documents/AirSim/settings.json`, starts CARLA-Air, waits for AirSim's RPC port + `settle_s`, then `px4 -d` (10016) in `~/airsim_sim/state/px4`, the agent and QGC. Reuses `Config`, `agent`, `qgc`, `SET_PARAMS` from `sitl.launch.py` (loaded from its folder). |
| `config/rate_hover_test_carla.yaml`, `rate_teleop_carla.yaml`, `rate_manual_carla.yaml` | The `_sitl` configs with the Blacksheep's hover thrust 0.42. Teleop and manual also get the beach heights: abort floor 1.0 m, teleop soft floor 1.5 m, take-off 3 m, fence 8 m. `hover_test` needs no CARLA copy: same topics, no hover thrust. `rate_keys --config` takes a path, not a bare name. |
| `worlds/orchard_px4.sdf` | Clearpath's orchard (terrain, 225 olive trees, Greek GPS origin) with PX4's Gazebo systems and 4 ms physics. |
| `px4_offboard_tests/waypoint_mission.py`, `launch/mission.launch.py`, `config/mission_orchard.yaml` | Fixed waypoint route through Nav2's FollowWaypoints, sent once PX4 is armed + Offboard. |
| `launch/record.launch.py`, `config/record_sitl.yaml` | Bag of a SITL flight for VIO evaluation (camera, IMU, ground truth, plan, PX4). |
| `px4_offboard_tests/sim_bag_to_gt.py`, `sim_vio_compare.py`, `sim_eval_common.py`, `config/sim_eval.yaml` | Bag -> ground truth / PX4 / plans; runs vs ground truth and plan. |
| `px4_offboard_tests/carla_d435i.py` | D435i-style stereo + IMU from AirSim for live VIO (`--part imu` / `--part cameras`, started by carla_sitl.launch.py; `--check` prints the plan). |
| `px4_offboard_tests/stereo_imu_check.py` | Reports the D435i streams' rates and gaps, stereo pairs with equal stamps, and frames with an IMU sample at their stamp. |
| `px4_offboard_tests/hover_test.py`, `config/hover_test_sitl.yaml`, `launch/hover_test.launch.py` | Self-contained arm, take-off, hold, land test. |
| `px4_offboard_tests/hover_and_move.py`, `config/hover_and_move_sitl.yaml` | The same plus waypoints from the command line (`-w FORWARD RIGHT`, metres, start heading frame), lands at the last. No launch file: `ros2 run px4_offboard_tests hover_and_move -w ...`. |
| `px4_offboard_tests/rate_hover_test.py`, `config/rate_hover_test_sitl.yaml`, `launch/rate_hover_test.launch.py` | Body-rate + collective-thrust hover and step test (design below): the StepSequence reference source + main. |
| `px4_offboard_tests/rate_supervisor.py` | Safety supervisor node for body-rate control: take-off, handover, checks, handback, Land, Ctrl-C, dry run / monitor. Controller- and source-independent. |
| `px4_offboard_tests/vel_to_rates.py`, `config/vel_to_rates_{carla,sitl}.yaml`, `launch/vel_to_rates.launch.py` | cmd_vel -> body rates + thrust while PX4 is in Offboard, nothing else (QGC flies the rest). Reuses TwistSource, px4_cascade, the supervisor's MODE_NAMES / _error_text. |
| `px4_offboard_tests/twist_keys.py` | Numpad cmd_vel keyboard for rate_teleop (`keyboard` section of the rate_teleop configs); reuses rate_keys' split_keys, read_layout, config_path, Telemetry. |
| `px4_offboard_tests/rate_teleop.py`, `config/rate_teleop_sitl.yaml`, `launch/rate_teleop.launch.py` | cmd_vel teleop flown with body rates + thrust: `TwistSource` + main (design below). |
| `px4_offboard_tests/rate_manual.py`, `rate_keys.py`, `config/rate_manual_sitl.yaml`, `launch/rate_manual.launch.py` | Manual body rates + thrust: `ManualRateSource` (forwards your p, q, r, T, no controller) + main; `rate_keys` keyboard publisher (needs a terminal: `ros2 run`, not launch). |
| `px4_offboard_tests/rate_control.py` | Controller interface (`State`, `Reference`, `RateCommand`, `OutputLimits`, `Params`), `px4_cascade`, `load_controller`. No ROS. The three rate files also run from one folder without the package. |
| `px4_offboard_tests/teleop.py`, `config/teleop_sitl.yaml`, `launch/teleop.launch.py` | Twist on `/cmd_vel` -> PX4 Offboard setpoints. |
| `px4_offboard_tests/px4_tf.py` | PX4 `vehicle_odometry` -> TF + `/odom` for Nav2 and RViz. |
| `px4_offboard_tests/free_map.py` | Empty latched OccupancyGrid (40 m square) when no map file is given. |
| `launch/nav2.launch.py`, `config/nav2_sitl.yaml` | Nav2 stack: px4_tf, teleop, map, planner, controller, bt_navigator, lifecycle manager, RViz. |
| `config/nav2/nav2_params.yaml` | Nav2 tuning: Regulated Pure Pursuit, costmaps, NavFn, bt_navigator. |
| `config/nav2/drone.rviz` | Top-down view: map, global costmap, `/plan`, lookahead point, footprint, `/odom`, TF, Navigation 2 panel. |
| `package.xml`, `setup.py`, `setup.cfg`, `resource/` | ament_python package files; nodes as `console_scripts`. |

## How to run (SITL)

```bash
# T1: sim
source ~/px4_sitl_ws/install/setup.bash
ros2 launch px4_offboard_tests sitl.launch.py
# with d435i.enabled (the default now), check the camera streams in another terminal:
ros2 run px4_offboard_tests stereo_imu_check --config sitl.yaml

# T2, keyboard teleop
source ~/px4_sitl_ws/install/setup.bash
ros2 launch px4_offboard_tests teleop.launch.py config:=teleop_sitl.yaml [dry_run:=true]
# T3: the keyboard needs its own terminal (launch doesn't pass keys on)
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.3 -p turn:=0.5

# OR T2, Nav2 (it starts teleop itself: don't also run teleop.launch.py or hover_test)
source ~/px4_sitl_ws/install/setup.bash
ros2 launch px4_offboard_tests nav2.launch.py [config:=nav2_sitl.yaml]

# OR T2, hover test
source ~/px4_sitl_ws/install/setup.bash
ros2 launch px4_offboard_tests hover_test.launch.py config:=hover_test_sitl.yaml [dry_run:=true]

# OR T2, body-rate hover test (its default config is the SITL one)
source ~/px4_sitl_ws/install/setup.bash
ros2 launch px4_offboard_tests rate_hover_test.launch.py [dry_run:=true | monitor:=true]

# OR T2, cmd_vel teleop through the rate controller (takes off to 3 m itself); T3: teleop_twist_keyboard as above
ros2 launch px4_offboard_tests rate_teleop.launch.py [dry_run:=true | monitor:=true]
ros2 run px4_offboard_tests twist_keys --config rate_teleop_sitl.yaml   # T3, numpad (instead of teleop_twist_keyboard)

# OR T2, only cmd_vel -> rates + thrust while PX4 is in Offboard (QGC arms, takes off, switches modes, lands)
ros2 launch px4_offboard_tests vel_to_rates.launch.py config:=vel_to_rates_sitl.yaml   # (carla: the default)
ros2 run px4_offboard_tests twist_keys --config vel_to_rates_sitl.yaml               # T3
ros2 topic pub --once /rate_teleop/land std_msgs/msg/Empty    # end: PX4 holds the spot handback_s, lands on it

# CARLA-Air instead of Gazebo (T1); the tools as below, with a _carla config where there is one
ros2 launch px4_offboard_tests carla_sitl.launch.py
ros2 launch px4_offboard_tests rate_hover_test.launch.py config:=rate_hover_test_carla.yaml

# OR T2, manual body rates + thrust (no controller); T3: the keyboard, start it before the handover
ros2 launch px4_offboard_tests rate_manual.launch.py [dry_run:=true | monitor:=true]
ros2 run px4_offboard_tests rate_keys        # arrows pitch/roll, j/l yaw, i/k thrust, h hover T, c stop turning, x land
```

1. In QGC, use Takeoff, which hovers in Hold.
2. Switch to **Offboard**; the node logs "PX4 in Offboard: braking and holding…".
3. Drive with the keys, or give an RViz **2D Goal Pose** (click the position, drag the orientation).
4. Land from QGC.

Keys in teleop_twist_keyboard:
- `i` forward, `,` back, `j` / `l` turn
- Shift `J` / `L` slide sideways
- `t` / `b` up / down, `k` stop
- `q` / `z` change speed

## The PX4 lesson behind all of this (don't regress)

An offboard node that kept publishing `trajectory_setpoint` after it sent NAV_LAND could not land.

- In PX4, `/fmu/in/trajectory_setpoint` goes straight into the uORB `trajectory_setpoint`
  topic. PX4's own modes (Land, Position, Hold) publish on that topic too, and the position
  controller uses the latest message.
- So a node that keeps publishing fights Land and the pilot.
- It also stops landing detection: `MulticopterLandDetector` needs the latest setpoint to be a
  descent. The drone then sits on the ground in Land with the motors spinning ("Disarming
  denied, not landed").

**Rule:** send `TrajectorySetpoint` only while PX4 reports armed and
`nav_state == NAVIGATION_STATE_OFFBOARD` (14). Go quiet the moment it leaves Offboard.

Other facts checked in the PX4 v1.17.0 source:
- **Switching to Offboard** needs only a recent `offboard_control_mode` heartbeat plus a valid
  local position (`offboardCheck.cpp`); it doesn't need a setpoint. The timeout is
  `COM_OF_LOSS_T` (1 s). After it, PX4 goes to `COM_OBL_RC_ACT`: Position with manual control,
  falling back to Hold without it.
- **Yaw:** in `PositionControl.cpp`, NaN `yaw` means "use the current yaw", and `yawspeed` is a
  feed-forward. So "yaw NaN + yawspeed" turns at a rate. A finite `yaw` with NaN `yawspeed`
  holds that heading.
- **Mixing:** each axis may be a position or a velocity, but x and y must both be finite or both
  NaN.
- **Timestamps:** `timestamp = 0` on an input is replaced with PX4 time. These scripts send ROS
  time in microseconds, which works through the agent's time sync.
- **nav_state values:** 2 Position, 4 Hold, 14 Offboard, 17 Takeoff, 18 Land.
  `ARMING_STATE_ARMED` = 2.
- **v1.17 rate limit:** `vehicle_status` is limited to 5 Hz, so a mode change is seen up to
  0.2 s late.

## rate_hover_test.py design (body rates + thrust)

- **Three pieces (split 2026-11-27):**
  - **`rate_supervisor.py`** owns safety and the flight: take-off with PX4, handover, every check below,
    handback, Land, Ctrl-C, dry run and monitor. It stays the same for every controller and reference source.
  - **`rate_control.py`** holds the controller interface:
    `__init__(params: Params, limits: OutputLimits)`, `describe()`, `reset(state)`,
    `update(state, ref, dt) -> RateCommand` (dt 0 = evaluate only), and an optional `tilt_max`.
    - Config: `controller.type` is `px4_cascade` or `"module:Class"` for the user's own controller;
      `controller.params` is passed through as it is.
  - **Reference source** (the `StepSequence` in `rate_hover_test.py` is one):
    `describe(hover, yaw0)`, `start(now, hover, yaw0)`, `reference(now, state) -> (Reference, segment name) | None`.
  - **`Reference`** follows TrajectorySetpoint's NaN convention per axis group: a position with velocity
    feed-forward, or velocity alone; a yaw with yawspeed feed-forward, or yawspeed alone.
    - `px4_cascade` supports both. Velocity alone is PX4's `addIfNotNan`; yawspeed alone turns an internal yaw
      setpoint, with the feed-forward rotated into the body frame as PX4's AttitudeControl does. So a `cmd_vel`
      source needs no change in the controller.
  - **What the supervisor enforces on any controller:**
    - rejects invalid references (`reference_problem`);
    - an exception or a non-finite output gives a handback;
    - output is clamped to `output_limits` (a config section of its own now);
    - status and summary lines report input age, tick interval and controller compute time.
- **Handback (changed 2026-11-27 for teleop):**
  - It starts from where the drone is, so there is no jump.
  - **`return_to_takeoff: false` (both SITL configs):** PX4 holds that spot for `handback_s`, then lands on it.
    The user asked for this: Land should land on the spot. PX4's Land itself lands where it is (`land.cpp`
    `set_land_item` + `preproject_stop_point`).
    - In the orchard most spots are above a canopy, so end teleop over the take-off spot or a gap.
  - **`true`:** the setpoint first moves to the hover altitude, then above the take-off point, at
    `return_speed_mps`.
    - "In place" means within `return_tolerance_m` and `altitude_tolerance_m`; PX4 then holds `handback_s` and lands.
    - Deadline: twice the path at that speed plus 10 s. After it, PX4 lands where the drone is and the node logs
      an error.
  - Aborts use the same path.
  - The first teleop flight still had the return on (1.1 m back before Land); it is off since.
- **rate_teleop / TwistSource:**
  - **Input:** cmd_vel in FLU, as in teleop.py, turned into a NED velocity at the current heading.
  - **Per axis group:** move (velocity-only reference, ramped by `max_accel`); brake (ramp to 0); hold (the
    position latched once slower than `hold.below_speed`, or after `brake_timeout_s`). Yaw: yawspeed while
    turning, then the heading held at release.
  - **Ignored:** commands from before rate control starts.
  - **Soft limits** (`soft_limits`, inside the abort limits): beyond `radius_m` the outward velocity component
    is removed; outside the height band, vertical motion that way stops. So a held key doesn't trip an abort.
  - **Session end:** returning None (the land topic or `session.max_s`) ends rate control, then the handback above runs.
  - **Sources may subscribe:** the supervisor calls the optional `attach(node)`, so a source can create
    subscriptions on the supervisor's node (same single-threaded executor).
  - **Status line:** for velocity-only groups the `[rate]` line shows the velocity error instead of the
    position error. The position and altitude abort checks then don't apply; tilt, height and fence still do.
- **Monitor (`--monitor`, `monitor:=true`):**
  - Runs the dry run's sign check, then evaluates the controller every tick on the live state. The reference is
    the start position and heading, the integrators are off (reset + dt 0), and nothing is sent.
  - Prints a line every `status_period_s`: roll / pitch / heading, displacement, rates and thrust, attitude and
    local-position Hz, timing.
  - With an invalid estimate it substitutes the start position and zero velocity and says so. It also
    runs while armed, since it sends nothing.
- **Sources that give rates directly (rate_manual, 2026-11-27):**
  - `reference()` may return a `RateCommand` instead of a `Reference`. The supervisor then skips the controller
    (`controller` may be None) but still checks it is finite, clamps it to `output_limits`, sends it with the
    heartbeat and runs the abort checks. Position / altitude error checks don't apply (`NO_REFERENCE`, all NaN);
    tilt, height, fence and input age do.
  - `raise SourceAbort(reason)` from a source = abort with that reason (stale manual input).
  - Optional `wait_text(now)` + `wait_s`: after `position_hold_s`, PX4 keeps holding the hover point while
    `wait_text` returns a reason (rate_manual: no fresh command yet), at most `wait_s`, then Land without rate
    control. Optional `monitor_text(now)` fills the monitor line when there is no controller.
  - Status line for direct ticks: roll, pitch, heading, height, speed, distance from take-off.
  - Physics to explain to the user (Claude Doc section "Flying with p, q, r and T only"): n taps = n x 3 deg tilt,
    a = g tan(tilt) with T = H / cos(tilt), v = a t; at T = H a tilt sinks the drone at g (1 - cos tilt): 9.6 deg
    lost 0.5 m in 3 s in the offline check, close to the 2.3 m abort floor from 3 m.
- **What PX4 does in this mode:** `OffboardControlMode` with `body_rate` True and position / velocity /
  acceleration / attitude False. PX4 uses the first true flag in that order (`control_mode.cpp`), so a leftover
  `position=True` silently keeps PX4's own loops. With body_rate only, PX4 runs mc_rate_control (rate PID ->
  torque) and control_allocator (rotor geometry -> per-motor thrust). The node sends `px4_msgs/VehicleRatesSetpoint`
  on `/fmu/in/vehicle_rates_setpoint`: roll/pitch/yaw rates in body FRD [rad/s], `thrust_body = [0, 0, -T]` with T
  normalized 0..1.
- **The node's loops** mirror PX4 v1.17: position P -> velocity PID (D on `lpos.ax/ay/az`) -> acceleration ->
  thrust direction + collective thrust (`PositionControl::_accelerationControl`, decoupled vertical, `limitTilt`)
  -> attitude (`bodyzToAttitude`) -> body rates = P on the quaternion error. No yaw-weight priority (PX4's
  reduced attitude): fine for hover and small yaw steps.
- **Flow:** PX4 position Offboard for take-off and a `position_hold_s` settle; handover to body_rate; rate hover
  `rate_hover_s`, then `steps` (forward / right / up / yaw_deg offsets from the hover point, each `hold_s`);
  handback to position control at the current xy, hover z, current heading for `handback_s`; NAV_LAND.
- **Handover delay:** commander applies a new `OffboardControlMode` only when it next publishes
  `vehicle_control_mode`: at 2 Hz, or at once on a status / nav-state / arming change, and a flag change is none
  of those (`Commander.cpp`). So the switch takes 0–0.5 s; 392 ms in the first SITL run.
  Until then PX4's position and attitude loops still run and mc_att_control publishes `vehicle_rates_setpoint`
  too. The node therefore sends the body_rate heartbeat with the hover-point `TrajectorySetpoint` and **no rates**
  until `vehicle_control_mode` confirms, then starts its controller. After the switch mc_rate_control keeps PX4's
  last rate setpoint until the node's first one arrives, about 10–30 ms later.
- **Checks during rate control** (any -> handback + Land, exit 1): `/fmu/out/vehicle_control_mode` must show
  rates on and attitude/position off within `timeouts_s.rate_mode_switch` (≥ 0.6 s, config 1.0); attitude / local position fresh within
  `timeouts_s.rate_inputs`; estimate valid; valid reference; source / controller not raising; finite output;
  abort limits: tilt, xy / z error from the reference position, height above take-off (min / max), fence radius
  from the take-off point. The config loader refuses steps that would trip the limits themselves
  (`SupervisorConfig.check_offset`).
- **Stale-setpoint danger:** mc_rate_control keeps the last rates + thrust until a new message
  (`MulticopterRateControl.cpp`); Offboard loss is judged on the heartbeat only. So the heartbeat and the rates go
  out in the same tick.
- **Handback:** switching back to position, mc_pos_control ignores setpoints older than the switch and uses its
  own "stop" failsafe setpoint (zero velocity, no warning) until the next one, 10 ms later.
- **Ctrl-C:** `rclpy.init(signal_handler_options=SignalHandlerOptions.NO)` keeps the context alive, so
  `emergency_handback()` can still publish position control at the current position before exiting.
- **Rates in v1.17 SITL:** vehicle_attitude up to 100 Hz (bridge poll 10 ms), vehicle_local_position 50 Hz
  (rate_limit), vehicle_control_mode 50 Hz. Loop `rate_hz` 100. `vehicle_angular_velocity` is bridged in v1.17.
- **Explanation doc (2026-11-27, user asked):** Claude Doc "Body-rate control: from cmd_vel to motor commands",
  https://claude.ai/artifact/6rkprbDAZJTzoEnsxGMgGr: frames, supervisor, TwistSource, every controller formula,
  PX4 rate PID (v1.17 defaults, x500 changes none), control allocation (x500 mixing matrix, desaturation order),
  Gazebo motor model, worked forward-key example with numbers, code map with line numbers.
  Update it when the formulas or line numbers change.
- **Hover thrust from the model:** x500_d435i 2.136 kg, motorConstant 8.54858e-6, rotor speed 150 + 850 u
  (SIM_GZ_EC_MIN/MAX, THR_MDL_FAC 0) gives u = 0.745 per rotor: the measured 0.744. The airframe's CA_ROTOR geometry
  (0.13 x 0.20-0.22 m) is not the model's 0.174 m square; it only scales the torque per unit, the rate gains absorb it.
- **Hover thrust:** config `controller.params.hover_thrust` 0.74, measured on x500_d435i: mean thrust 0.744 and PX4's
  `hover_thrust_estimate` 0.744. The airframe's MPC_THR_HOVER of 0.60 is too low; with it the drone sank 0.31 m
  after the handover before the z integrator caught up. The rate-hover summary prints the mean thrust to put back
  in the config.
- **First SITL run (2026-11-27, before the handover and hover-thrust fixes):** completed, no abort.
  - **xy steps:** 0.3 m steps settle to 0.06 m in 4 s. The tail comes from the slow velocity integrator (PX4's
    gains). Peak tilt 2.6°.
  - **Yaw step:** a 30° step peaks at 38° (8° overshoot) at 1.3 s. The cause is PX4's yaw-rate loop, about
    0.35 s lag, which never reaches the 1.05 rad/s cap. If the overshoot matters, lower `attitude_p.yaw` or slew
    the yaw setpoint.
  - **Roll/pitch rate tracking:** lag 45–85 ms.
  - **Analysis:** PX4 log analysed with ulog2csv from `~/px4_venv`.
- **z offset of 2–5 cm (above the setpoint), second run:** it comes from the EKF, not the controller.
  - **Cause:** `lpos.vz` reads 0.02–0.05 m/s down while z is constant (`z_deriv` about 0). With z_P 1.0, the
    integrator settles where the velocity setpoint equals that bias, so z error = −bias/z_P.
  - **PX4 has it too:** mc_pos_control uses the same `vz` with a position setpoint. It uses `z_deriv` only for
    pure vertical velocity setpoints (`MulticopterPositionControl.cpp`).
  - **Option, not done:** use `z_deriv` in the node's z velocity loop.
- **Direct motor or torque control:** v1.15+ has `thrust_and_torque` and `direct_actuator` (bridged
  `vehicle_thrust_setpoint`, `vehicle_torque_setpoint`, `actuator_motors`), so they work in the v1.17 SITL.

## teleop.py design

- **The node never sends `vehicle_command`:** it doesn't arm, take off, change mode or land.
  The pilot or QGC does that.
- **Heartbeat** (`OffboardControlMode` with position and velocity true): sent whenever telemetry is
  fresh and the estimate is valid, so PX4 accepts a switch to Offboard. **Setpoints** are sent
  only while armed and in Offboard.
- **Frame:** `cmd_vel` is body FLU (REP 103). With PX4 heading ψ (NED, clockwise from north):
  - vN = vx·cosψ + vy·sinψ
  - vE = vx·sinψ − vy·cosψ
  - vD = −vz
  - yawspeed = −ωz
  
  `angular.x` and `angular.y` are ignored, with a warning the first time: a multicopter tilts in
  order to accelerate, so only 4 of the 6 axes can be commanded.
- **Per axis group** (horizontal, vertical, yaw):
  - `move`: the velocity is clamped to the limits and ramped by the acceleration limits.
  - `brake`: when the command goes to zero or stops for `cmd_vel.timeout_s`, the setpoint ramps
    to 0.
  - `hold`: once the drone is slower than `hold.below_speed_*` (or after
    `hold.brake_timeout_s`), the position or altitude is latched and held.
  - Yaw sends NaN + yawspeed while turning, and latches the heading when the turn stops.
- **On entering Offboard:** it brakes from the current measured velocity, then holds. Commands
  that arrived before entering Offboard are ignored.
- **Timeout:** `cmd_vel.timeout_s` is 0.8 s. teleop_twist_keyboard publishes only on key events
  (it reads `stdin` blocking), so a held key relies on keyboard auto-repeat. The repeat delay is
  about 0.5–0.66 s, so a held key keeps flying and a tap moves the drone briefly.
- **Failure:** if telemetry goes stale (`timeouts_s.telemetry`) or the estimate is invalid, it
  stops sending everything, and PX4 leaves Offboard after `COM_OF_LOSS_T`.
- **Limits** (in YAML): 0.5 m/s horizontal, 0.3 m/s vertical, 0.6 rad/s yaw, 1.0 / 0.5 m/s²
  acceleration, deadband 0.01.
- **QoS:** subscriptions are BEST_EFFORT and VOLATILE with depth 1, which matches both
  reliable and best-effort publishers. `cmd_vel.stamped` chooses between Twist and
  TwistStamped.

## Nav2 goal follower design

**Flow:** RViz goal -> Nav2 (NavFn plan, then Regulated Pure Pursuit) -> `/cmd_vel` -> `teleop.py`
-> PX4 Offboard. The drone flies in 2D at the height it had when it entered Offboard.

**TF from `px4_tf.py`** (source `/fmu/out/vehicle_odometry`, published at up to 50 Hz):
- `map -> odom` is a static identity, because PX4's EKF is the localization.
- `odom -> base_footprint` is x, y and yaw at z 0: the 2D pose Nav2 uses (`robot_base_frame`).
- `base_footprint -> base_link` adds height, roll and pitch: the full body in FLU.
- `/odom` (`nav_msgs/Odometry`) has its twist in `base_footprint`.
- `odom` is PX4's local frame in ENU, with its origin where the EKF started. Stamps are the
  receive time, because PX4 timestamps count from its boot.

The conversions use (w, x, y, z) quaternions and were checked numerically:
- q_ENU←NED = (0, √½, √½, 0) and q_FRD←FLU = (0, 1, 0, 0).
- q_ENU←FLU = q_ENU←NED ⊗ q_NED←FRD ⊗ q_FRD←FLU.
- Position: (E, N, U) = (y, x, −z).
- Velocity frame NED or FRD: swap like the position. BODY_FRD: rotate the FLU velocity by
  q_ENU←FLU.
- Yaw rate: rotate the FRD body rates into ENU and take z.

**Nav2 servers** (Jazzy 1.3.13) are started directly, not through nav2_bringup:
- `planner_server`: NavFn `GridBased`, `allow_unknown: false`, so goals off the map are refused.
- `controller_server`: Regulated Pure Pursuit `FollowPath`.
  - Settings: 0.4 m/s, `use_rotate_to_heading`, rotate at 0.5 rad/s, `allow_reversing: false`.
  - Goal checker: 0.2 m / 0.15 rad. Progress checker: 0.3 m in 15 s.
  - Turning in place doesn't count as progress: 180° at 0.5 rad/s takes about 6 s.
  - `cmd_vel` is remapped to teleop's `cmd_vel.topic`.
- `bt_navigator`: only `navigators: ["navigate_to_pose"]`.
  - BT: `navigate_w_replanning_only_if_path_becomes_invalid.xml` (shipped with Nav2). It has no
    recoveries, so there is no `behavior_server`.
  - NavigateThroughPoses is left out on purpose: its default BT uses the spin and back-up
    recoveries, which have no server here.
- `lifecycle_manager_navigation`, with that name so the RViz Navigation 2 panel finds it.
- Costmaps hold only a static layer and inflation (robot radius 0.4, inflation 0.8).
  - Local costmap: rolling, 4 × 4 m, in `odom`. Global costmap: in `map`.
  - No obstacle sensors yet.

**Map:**
- `nav2.map_yaml: ""` starts `free_map.py`: an empty map, so every plan is a straight line.
- A map_server `.yaml` (walls drawn in, or a SLAM map) makes NavFn plan around obstacles.
- `free_map.py` exists because map_server is a lifecycle node, and a lost lifecycle reply has
  left Nav2 with no map before (2026-11-24).

**The launch rewrites the Nav2 params with `nav2_common.launch.RewrittenYaml`:**
- The rewritten keys are `robot_base_frame`, `odom_topic`, `default_nav_to_pose_bt_xml`,
  `enable_stamped_cmd_vel` (taken from teleop's `cmd_vel.stamped`) and `map_topic`.
- RewrittenYaml only replaces keys that already exist, so the params file keeps placeholder
  values for them.
- The launch also checks that the `map` / `odom` names in the params file match
  `px4_tf.frames`.

**Gotchas:**
- Nav2 silently ignores parameter names it doesn't know. Before relying on a new one, check
  it's in the plugin library, e.g.
  `strings /opt/ros/jazzy/lib/libnav2_regulated_pure_pursuit_controller.so | grep <name>`.
- In Jazzy, `enable_stamped_cmd_vel` defaults to false (Twist), and teleop's config must match it.
- RViz's "2D Goal Pose" publishes `/goal_pose`, which bt_navigator takes as a NavigateToPose
  goal. The Navigation 2 panel can cancel a goal.
- Give a goal only after switching to Offboard. Otherwise the drone can't move, and the progress
  checker aborts the goal after 15 s.
- A keyboard teleop publishing on the same `/cmd_vel` mixes with Nav2. `twist_mux` is installed
  (ros-jazzy-twist-mux) if a keyboard override is wanted.

## D435i stereo camera on the SITL drone

Asked for on 2026-11-26: a front-facing D435i-style camera giving infra1, infra2 and an IMU that
is in sync with the images. Everything lives in `sitl.yaml` `d435i` and `sitl.launch.py`
(`D435i` class). PX4-Autopilot is not changed.

- **Model.** On every launch, the launch writes `~/.ros/px4_offboard_tests/<model_name>.sdf`:
  `model://<px4.model>` (merged) plus `d435i_link`, fixed to `base_link` at `mount_xyz_m` /
  `mount_rpy_rad`. That link carries a 72 g, 25 × 90 × 25 mm case and three sensors.
  - `infra1`: L8 camera at the link origin. camera_link is infra1, as in realsense-ros.
  - `infra2`: the same camera, `baseline_m` to the right (−y).
  - `imu`: at `offset_xyz_m` (realsense2_description nominal), rotated into the optical axes.
- **Spawn.** After the world clock appears, `spawn_d435i` runs `gz service .../create` with
  `sdf_filename`. It then waits for the model's base_link IMU topic.
  - PX4 starts with `PX4_SIM_MODEL=gz_<px4.model>` (the airframe) and
    `PX4_GZ_MODEL_NAME=<model_name>`. In `px4-rc.gzsim` that's the attach branch, not spawn.
  - PX4 only spawns models from its own models folder, and each needs an airframe file, which
    is why the launch spawns the model itself.
- **Sync.** The world's physics step is 4 ms (`max_step_size` in every PX4 world except
  kthspacelab 6 ms and rover 2 ms). A sensor fires on the step its period falls on.
  - The launch reads the step from the world file. It refuses an IMU period that isn't a whole
    number of steps, and a frame period that isn't a whole number of IMU periods.
  - The default is IMU 250 Hz, one sample per step, and cameras 25 Hz, every 10th step. So the
    IR pair always has equal stamps, and every frame has an IMU sample with exactly its stamp.
  - 30 Hz is impossible with 4 ms steps. 31.25 or 50 Hz work.
  - All stamps are Gazebo simulation time.
- **Noise.**
  - IMU white noise is a D435i's Allan values (the commented values in vio_humble's
    `openvins_realsense/kalibr_imu_chain.yaml`) × sqrt(rate). The turn-on bias stddev defaults
    to 0. There is no bias random walk: sdformat parses `dynamic_bias_*`, but I didn't confirm
    that gz-sensors uses it.
  - Pixel noise is 0.007. There's no lens distortion or rolling shutter, and no emitter dots.
- **ROS side.**
  - `d435i_bridge` (ros_gz_bridge `parameter_bridge`, `GZ_IP` from gazebo.ip) remaps the
    gz topics `/<model_name>/{infra1,infra2}/{image,camera_info}`, `/<model_name>/imu` and
    `/<model_name>/ground_truth/odometry` to `/camera/infra{1,2}/image_rect_raw`,
    `/camera/infra{1,2}/camera_info`, `/camera/imu` and `/ground_truth/odom`. With `ros.clock`
    it also publishes `/clock`.
  - The camera topics are your RealSense bags' names, so vio_humble's launches read a sim bag
    unchanged. They were `/camera/camera/...` until 2026-11-26.
  - infra2's `camera_info` P has Tx = −fx·baseline (`<lens><projection><tx>` in the SDF), as
    realsense-ros publishes it. vio_humble's `realsense_to_vins.camera_setup` stops if
    `/tf_static` and that disagree.
  - `d435i_state_publisher` (robot_state_publisher, generated URDF) publishes static TF:
    `base_link -> camera_link -> camera_{depth,infra1,infra2}_frame -> *_optical_frame`, and
    `camera_gyro_frame -> camera_imu_optical_frame`.
  - Images carry `camera_infra{1,2}_optical_frame` via `gz_frame_id`. The IMU carries
    `camera_imu_optical_frame`.
- **Calibration** for VIO configs, printed at launch start. Pinhole, fx = fy =
  (w/2)/tan(hfov/2) = 446.8 at 848 px and 87°, cx = 424, cy = 240. Check the published
  `camera_info`: gz may differ by half a pixel. Kalibr T_cam_imu has identity rotation,
  cam0 t = [0.00552, −0.0051, −0.01174] and cam1 t = [−0.04448, −0.0051, −0.01174].
- **Clocks.** The camera and its IMU use simulation time. px4_tf, teleop and Nav2 use wall time
  (px4_tf stamps with the receive time). The static camera TF is timeless, so it works with
  both. A VIO node should use the message stamps, or `use_sim_time` with the `/clock` bridge.
- **Worlds.** `default` is a bare ground plane, so stereo VIO has almost nothing to track.
  `orchard_px4` (below) is the default now.
- **Cost.** Two rendered 848 × 480 cameras at 25 Hz. Watch the real-time factor in the Gazebo
  window. The `-s` server renders on the GPU with the NVIDIA offload variables.
- **Ground truth.** Gazebo's `OdometryPublisher` sits in the generated model at
  `ground_truth.rate_hz` (250), with `odom_frame` gazebo_world and `robot_base_frame`
  x500_d435i_model.
  - It reports the **model frame**, which is 0.24 m below `base_link` in the x500. The launch
    resolves that offset with the sdformat14 Python bindings, through the merged includes, and
    publishes `base_link -> x500_d435i_model` on `/tf_static`.
  - Its gz topics are `/<model>/ground_truth/{odometry, odometry_with_covariance, tf}`, never
    `/model/<name>/odometry_with_covariance`. PX4's gz_bridge reads that topic as external
    vision (it's how x500_vision works), so it would put ground truth into PX4's EKF.
  - I assumed the odometry is the model frame's world pose (not relative to the start).
    `sim_bag_to_gt` reports `base_link_at_start_m`: about z 0.24 on the ground confirms it.
- **Not done:** depth and colour streams.

## Waypoint missions (turns)

Asked for on 2026-11-26: "make some turns". The empty map gives straight plans, so turns come
from waypoints.

- **`nav2.launch.py` runs `nav2_waypoint_follower`** (FollowWaypoints on `follow_waypoints`,
  lifecycle-managed). Settings in `nav2_params.yaml`:
  - `stop_on_failure: true`, `global_frame_id: map` (in check_frames).
  - `wait_at_waypoint` pause 500 ms (`.waypoint_pause_duration` in ms; 0 turns the plugin off).
  - Names checked in `libwaypoint_follower_core.so` / `libwait_at_waypoint.so`.
- **From RViz:** the Navigation 2 panel's waypoint mode, then "Start Waypoint Following".
  `drone.rviz` shows `/waypoints` (the panel's markers; topic not confirmable with `strings`)
  and `/mission/waypoints`.
- **`mission.launch.py` [config:=mission_orchard.yaml] [dry_run:=true]**: the
  `waypoint_mission` node.
  - It publishes the route as latched markers, waits for armed + Offboard (vehicle_status),
    then sends one FollowWaypoints goal and logs each waypoint.
  - Leaving Offboard, disarming or Ctrl+C cancels the goal. rclpy runs with
    `SignalHandlerOptions.NO`, so the cancel can still be sent.
  - It never sends `vehicle_command`.
  - Waypoints are `[x, y]` or `[x, y, yaw_deg]` in map (ENU). Without a yaw, a waypoint faces
    along the next leg, so RPP turns at the corner and starts the next leg straight.
  - `bounds_m` refuses waypoints off the orchard ground or the free_map.
- **Orchard mission:** a zigzag over the rows, (8,0) (8,3) (0,3) (0,6) (8,6) (8,−3) (0,−3)
  (0,0,0°). That's 50 m with 90° and 180° turns, about 3 minutes, and a ~3.5 GB bag.
- **Orchard geometry** (measured from the meshes 2026-11-26):
  - 198 trunks in rows along x, about 1.6 m apart within a row, rows 3.0 m apart
    (y ≈ −6.2, −3.2, −0.2, 2.8, 5.8 …).
  - Canopy radius about 1.15 m from 0.4 m up to 1.5 m, 0.5 m at the 2.0 m top.
  - Lanes are 0.1–0.7 m free, and the x500 is 0.6 m across: **no flying between rows**. Fly
    at 2.6 m or more (legs 0.24 m below base_link): take off to about 3 m
    (`MIS_TAKEOFF_ALT` default 2.5 m).
- **Next, offered:**
  - PX4's `forest` world at about 1.5 m (30 trees 2.2–8.6 m apart), with a map built from
    the world's tree poses and mesh sizes, so plans bend around trees.
  - A depth-camera obstacle layer, which first needs the ROS nodes on sim time.

## VIO evaluation in SITL (record -> OpenVINS -> compare)

Asked for on 2026-11-26: OpenVINS on the sim's stereo + IMU, compared against the Nav2 global
path. The plan alone mixes VIO error with path-following error, so the comparison uses Gazebo's
ground truth as the reference and shows the plan alongside. None of it has run yet.

1. **Record.** `ros2 launch px4_offboard_tests record.launch.py [dry_run:=true]`
   (`config/record_sitl.yaml`).
   - It records the camera, IMU and ground-truth topics, `/tf_static` and `/clock` from
     sitl.yaml, plus `extra_topics` (`/plan`, `/goal_pose`, `/odom`, `/tf`,
     `/fmu/out/vehicle_odometry`, `/fmu/out/vehicle_status_v1`).
   - Output is MCAP, `~/px4_sitl_ws/src/px4_sitl_simulations/vio_humble/data/sim/<prefix>_<date>` (the container's
     `/root/data/sim`), about 1.2 GB a minute.
   - Start it before take-off: OpenVINS initialises on the take-off motion.
2. **Convert.** `ros2 run px4_offboard_tests sim_bag_to_gt --config sim_eval.yaml` (set `bag:`).
   It writes `<bag>_gt/`:
   - `gt_imu.txt` (TUM, IMU pose, sim time: the OpenVINS launch's `gt:=`) and `gt_base.txt`.
   - `px4_base.txt` (map frame) and `px4_base_world.txt`.
   - `plans.csv`, `goals.csv` and `report.yaml`.
   - Wall-stamped messages are put on sim time through `/clock`'s receive time against its
     value. PX4's `timestamp_sample` is used if it is wall-clock (timesync), else the receive
     time.
   - **map -> world:** the map frame is PX4's local frame. It differs from Gazebo's world by
     PX4's start position and heading error, and wanders with the simulated GPS (gz_bridge
     noise: Gauss-Markov, amplitude 0.8 m). `rigid_2d` fits yaw + xy + a z offset of PX4's
     estimate to the ground truth (yaw only if the flight spans `fit_yaw_min_extent_m`). The
     fitted yaw also shows any SITL heading error: the world's `<magnetic_field>` versus
     PX4's WMM.
   - It prints the container commands:
     `VIO_DOMAIN_ID=20 VIO_LOCALHOST_ONLY=1 docker compose run --rm --name vio_humble_sim vio_humble_sim`,
     then `humble_metadata.py <bag>`, then
     `openvins_realsense.launch.py bag:=... stereo:=true gt:=.../gt_imu.txt acc_n gyr_n acc_w gyr_w`.
     The white noise is the sim's; the random walk is the D435i's Allan values, because the sim
     has none and OpenVINS needs some.
3. **OpenVINS** in vio_humble, on the bag (offline: Humble talking to Jazzy over DDS has failed
   before). Results go to `<bag's folder>/results/<bag>_ov_stereo_klt_openvins.txt`.
4. **Compare.** `ros2 run px4_offboard_tests sim_vio_compare --config sim_eval.yaml`.
   - For each `compare.runs` TUM file (`{bag}` placeholder; a missing file is skipped):
     - Alignment: `first_pose`, the user's rule, or `se3`.
     - ATE of base_link and of the IMU, the SE3-best ATE, the Sim3 scale, the final error and
       the drift.
     - RMS, mean and max distance of base_link xy to the plan in force (the latest plan before
       each moment).
   - The ground truth's own distance to the plan is how closely the drone followed it.
   - PX4's estimate (`compare.px4`) goes through map_to_world without re-alignment.
   - Output: `<bag>_gt/compare.png` (top view plus bars, in the user's plot style) and
     `compare_summary.yaml`.
- Files: `px4_offboard_tests/{sim_eval_common, sim_bag_to_gt, sim_vio_compare}.py`,
  `config/{record_sitl, sim_eval}.yaml`, `launch/record.launch.py`.
- Checked statically only: imports, `--help`, the pose maths numerically, `gz sdf -k`,
  `check_urdf`, launch evaluation. No synthetic bag (user rule): the first real recording is
  the test.
- For the flight: fly Nav2 at 3 m or higher (the trees are 2 m and unknown to `free_map`).
  Consider tilting the camera down (`mount_rpy_rad: [0, 0.35, 0]`) so it sees ground texture
  from that height.
- **First run, 2026-11-26 (bag orchard_2026-11-26-14-02-53, level camera, zupt:=start):**
  OpenVINS initialised in the hover, then drifted on the IMU alone, at a constant ~0.23 m/s²:
  23 m in 17 s while the drone hovered. The user stopped it there.
  - The sim IMU is right. The gyro matches the ground truth in the optical axes to 0.002 rad/s
    rms. The accelerometer reads (0, −9.80, 0) in the hover.
  - Cause: OpenVINS refuses to triangulate a feature whose depth is more than
    `fi_max_baseline` (default 40) times the largest distance between the cameras that saw it.
    With no motion that distance is the 5 cm stereo baseline, so features beyond 2 m are
    refused. From 3.2 m with a level camera everything is ≥3 m away (canopy, clouds), so there
    are no visual updates. The timing file shows ~0 time in the updates.
  - The same will happen wherever the mission stops translating: turns on the spot (up to
    ~6 s) and the 0.5 s waypoint pauses. Starting the bag at the first motion doesn't fix it,
    and it removes the still start that the static initialisation needs. The first leg is
    straight, so dynamic init (≥10° turn) would also wait.
  - The front propellers (rotors at (0.174, ±0.174, 0.06) from base_link, r 0.14 m) sweep the
    top of the image about 15° above the axis, about 0.15 m away.
  - Fixes: tilt the camera down about 30° (`mount_rpy_rad: [0, 0.52, 0]`), which also takes
    the propellers out of view. Raise `fi_max_baseline`: a template copy with the line works,
    because `--set` needs the key in the template. Keep `zupt:=start`.
- **Second bag, 2026-11-26 (orchard_2026-11-26-14-32-51, camera 30° down):** OpenVINS stayed within
  1.7 cm rms (3.6 cm max) of the ground truth over the first 36 s (take-off, hover, start of the
  mission). The tilt fixed the hover drift. It takes ~7 ms per frame (max 18), so `rate:=1.0` is
  fine. To skip the ground and take-off, use `bag_start:=` about 3-4 s before the motion. With
  `zupt:=start` OpenVINS initialises when still, with no jerk needed (`wait_for_jerk` is false
  when ZUPT is on), but it needs about 2 s of stillness (`init_window_time`).
- **First comparison, 2026-11-26** (that bag, `bag_start:=34`, `rate:=1.0`, first_pose):
  - LET-VINS stereo (GFTT on LET-NET2's maps, VINS default noise): ATE 0.092 m, SE3-best
    0.067 m, drift 0.34 % of 51.6 m.
  - OpenVINS stereo: ATE 0.286 m, SE3-best 0.134 m. It initialised 3.6 s after the start,
    just as the motion began.
  - PX4: 0.047 m, through the whole-flight fit, with GPS.
  - The sim is optimistic: no IMU bias or random walk, exact calibration and sync, no blur.

## Worlds (gazebo.world / world_file / resource_paths)

- `gazebo.world` is the world's name. It must match `<world name>` inside the file, because
  PX4 (`PX4_GZ_WORLD`), the spawn service and the clock topic use it.
- `gazebo.world_file`:
  - `""` means PX4's `Tools/simulation/gz/worlds/<world>.sdf`.
  - A bare file name is looked up in this package's `worlds/`, installed to share.
  - Anything else is a path.
- `gazebo.resource_paths`: folders put in front of `GZ_SIM_RESOURCE_PATH` for the server and the
  window. PX4's `gz_env.sh` then appends PX4's models and worlds.
- **A world for PX4 needs PX4's systems.** A world with no `<plugin>` gets them from PX4's
  `server.config`. A world that names any plugin must list them all: physics, user commands
  (spawning), scene broadcaster, contact, IMU, air pressure, air speed, apply link wrench,
  NavSat, magnetometer, sensors (ogre2), plus PX4's `libOpticalFlowSystem.so` and
  `libGstCameraSystem.so`. Without air pressure and magnetometer, PX4 has no baro or mag and
  won't arm.
- **Use PX4's physics:** 4 ms steps (the d435i sync check refuses others with 250 Hz), and
  default.sdf's gravity, `magnetic_field` and atmosphere.
- **`orchard_px4.sdf`** is Clearpath's `orchard.sdf` (clearpath_gz,
  `/opt/ros/jazzy/share/clearpath_gz/worlds`) with those systems and physics. Clearpath's
  original uses 3 ms steps and only 6 systems.
  - Its meshes are `model://orchard/...` and `model://accessories/...` in
    `/opt/ros/jazzy/share/clearpath_gz/meshes` (Clearpath's own launch sets that path).
  - Measured from the meshes: the ground covers x −10..38 m and y −10..28 m and is flat to
    ±0.1 m. "Off-road" here means textures (forest floor, moss, tyre tracks) and trees, not
    hills. Beyond the mesh there is nothing.
  - 225 olive trees, trunks up to 1.5 m and leaves 0.4–2.0 m. Rows are about 3 m apart.
  - The nearest trunk is 2.75 m in front (+x) of the spawn point at the origin. Take off to
    about 3 m before flying forward.
  - GPS origin: 39.512152 N, 22.426669 E, 344 m.
  - Nav2's `free_map` doesn't know the trees. Fly Nav2 goals above about 3 m (teleop keeps the
    Offboard-entry height), or give it a map.
- **Other Clearpath worlds** (`pipeline`, `solar_farm`, `construction`, `office`, `warehouse`)
  can be converted the same way: copy, replace the plugins and physics, keep their meshes on
  `resource_paths`.
- **PX4's own:** `forest` and `baylands` (both download from Gazebo Fuel the first time),
  `lawn`, `walls`.

## CARLA-Air SITL (2026-11-30)

`ros2 launch px4_offboard_tests carla_sitl.launch.py`, then the tools as with Gazebo (a `_carla` config where the
vehicle matters). The plan and the x500 options are in Claude's memory (`carlaair-px4-plan.md`).

- **Vehicle.** AirSim's physics can't be set from settings.json: mass, inertia and rotors are hard-coded per frame
  (AirSim v1.8.1 `MultiRotorParams.hpp`); settings only pick `"Model"`. We use **Blacksheep**: 2.0 kg, rotors at
  0.22 m / ±55° (front) and 0.255 m / ±125° (rear), CCW CCW CW CW, ~9.2 N each, inertia ≈ half the x500's.
  - PX4 gets the matching `CA_ROTOR0..3` positions, (0.126, 0.180) (−0.146, −0.209) (0.126, −0.180)
    (−0.146, 0.209), and `MPC_THR_HOVER 0.42` from the profile's `Parameters`. AirSim sends them once PX4
    reports GPS / home; a failed one is logged and skipped.
  - AirSim maps PX4's motor command u to a rotor signal 0.2 + 0.8 u (armed idle 0.2), thrust linear in the signal.
    Hover thrust 0.42, not 0.744.
  - Exact x500 physics would need a rebuilt AirSim plugin (Cosys: feasible; CARLA-Air: a full CARLA UE4.26 source
    build), or Gazebo physics with CARLA-Air rendering only (`ExternalPhysicsEngine`, compiled into CARLA-Air).
- **Phase 0 flight (user, via `~/airsim_sim/airsim.sh px4` + `run town10 px4_blacksheep`, Epic).**
  - Log: `~/airsim_sim/state/px4/log/2026-11-30/07_39_17.ulg`.
  - Real-time factor 1.00, measured with the AirSim client's `getMultirotorState().timestamp` against wall time.
    PX4's DDS timestamps can't show it: with `UXRCE_DDS_SYNCT` they are shifted into agent time.
  - DDS rates match Gazebo (attitude 100 Hz, local position 50 Hz). Inside PX4, IMU / attitude run at 333 Hz,
    AirSim's 3 ms physics step.
  - QGC take-off, 3.05 m hover: tilt ≤ 1.3°, xy drift 0.16 m, rate integrators ≈ 0, hover_thrust_estimate 0.422.
  - Motors at hover: front 0.472, rear 0.373. With 0.2 + 0.8 u that is a 1.160 ratio, against the arm ratio of
    1.159, which confirms the motor order and geometry.
- **Spawn drop.** CARLA-Air puts the drone about 28 m above the beach in Town10HD, and it falls. It's CARLA-Air's
  doing: AirSim's NED origin is about 1.6 m above the sand.
  - With PX4 started first, AirSim connected at once and the EKF set its origin mid-fall: local z read +9.1 on the
    ground, and preflight showed GPS drift warnings for ~20 s.
  - The launch therefore starts CARLA-Air first and PX4 `settle_s` after AirSim's RPC port answers. AirSim waits
    for PX4 on its own thread and nothing pauses physics before that (MavLinkMultirotorApi.hpp).
  - Not yet confirmed in a run. Check: the log's first baro altitude should be the ground's (~120.3 m).
  - The tools only use heights relative to the take-off point (`origin`), so the offset is harmless to them either way.
  - **Confirmed in the first launch run (log 08_02_04.ulg):** the first baro samples read 120.2 m (ground), local
    z was 0, and "Ready for takeoff" came 2.8 s after PX4's start with no drift warnings.
- **AirSim's connect-time mode change** (`MavLinkMultirotorApi::setHILMode`). At PX4's second heartbeat AirSim
  sends one MAV_CMD_DO_SET_MODE: PX4's own heartbeat base_mode plus the HIL flag, custom mode 0. It does this once
  per connection, and no setting turns it off.
  - The result depends on timing. In the Phase 0 flight it carried PX4's Hold flags (61) and nothing changed.
    In the first launch run it was 224 (manual input), so PX4 went to Manual at 0.8 s.
  - In Manual, arming needs the throttle low. QGC's virtual joystick sends a centred throttle (0), so hover_test's
    Offboard + arm, sent in the same tick, failed with "Arming denied: high throttle". The arm was judged in the old
    mode.
  - Fix: the launch's `px4_mode` step runs `px4-commander mode auto:loiter` (`px4.start_mode`)
    `start_mode_delay_s` after PX4's start-up, retries until vehicle_status shows nav_state 4, and prints the
    result. The tools are unchanged.
- **"MavLinkVehicle: confirmed offboard mode"** floods the carla_air output while PX4 is in Offboard. It is
  harmless: AirSim logs every PX4 heartbeat with custom main mode Offboard and sends nothing. AirSim only sends
  setpoints after its own `enableApiControl`, which CARLA-Air's key controller calls.
- **Start spot (Town10HD):** the beach. Open flat sand, a low promenade railing about 13 m ahead (estimated from the
  chase view), palms beyond.
- **Second `rate_manual_carla` run (2026-11-30, log 08_41_17.ulg): no key reached the drone.**
  - In 31 s of manual control, T stayed 0.422 and no rate pulse was sent. The user said they used "p/q/r/t keys". Those keys aren't bound in rate_keys (w/s pitch, a/d roll, j/l yaw, i/k thrust), or the keys went to another window.
  - At 0.422 the drone still sank, at about 0.0035 m/s², so manual height control has to be active.
  - It aborted at the 1.0 m floor. PX4 then landed at 0.7 m/s and **the drone went through the beach**: baro and GPS fell with it, 56 m below the take-off point after 80 s. So PX4 never detected landing ("Disarming denied: not landed").
  - Earlier landings at the same spot were fine. **Likely cause: P pressed in the CARLA-Air window, which toggles its physics / invincible mode** (CarlaAir.sh help). Recovery: restart carla_sitl.launch.py.
  - rate_keys used w/a/s/d then, exactly the keys that wake CARLA-Air's controller when its window has focus. It uses arrows since.
- **Third `rate_manual_carla` run (2026-11-30, log 08_51_31.ulg): keys reached the drone, then it aborted at the 4.5 m ceiling.**
  - With nothing pressed for 7 s, the height held at 2.96–2.99 m (hover thrust 0.422 is right). Horizontal speed grew to 0.19 m/s from a leftover 0.3° tilt.
  - One `i` tap, then `i` held: auto-repeat added 11 steps in 0.4 s (T 0.422 → 0.444, +0.32 m/s²). It climbed at 0.65 m/s and hit 4.51 m 2.6 s later.
  - No arrow pulses were in the log.
  - Landing and disarm were normal.
  - `rate_manual_carla.yaml` abort ceiling is now 8 m (nothing overhead on the beach).
- **TwistSource smoothing (2026-11-30, from the first twist_keys flight log).**
  - Turns used to snap back: the heading was held while the drone still turned (−6.8° at −14°/s).
  - The yaw rate now ramps by `limits.max_yaw_accel_radps2` (carla 0.7, sitl 1.2), and the heading is held only once it is back to 0.
  - Soft limits now cut the target velocity before the acceleration ramp, to what can still stop at the edge (`sqrt(2 a (edge - r))`), instead of a step at the edge.
  - Offline kinematic check: snap-back 0.01°, forward speed steady while turning, fence stop 0.43 m past 40 m at ≤ 2 m/s², ceiling 40.14 m.
  - `start()` takes an optional origin (vel_to_rates: PX4's local origin).
  - **Yaw recoil fixed (second step, same day).** After a turn the drone still swung back 3–11° at up to 20°/s (log 09_54_32.ulg).
    - Cause: the heading was latched when the yaw-rate *reference* reached 0. PX4's yaw lags about 0.3 s, so the drone kept turning past the latched heading and was pulled back. In yawspeed-only mode, px4_cascade's own integrated yaw setpoint did the same.
    - Now, while moving and braking a turn, the reference is yaw = the current heading plus yawspeed feed-forward: a pure rate, with nothing to pull toward.
    - The heading is held once the yaw rate, measured from the heading (filter 0.05 s), is below `hold.below_yaw_rate_dps` (2, in all four teleop configs), or after `brake_timeout_s`.
    - Offline, with a 0.25 s yaw-lag drone model: 0.24° back at 0.4°/s, holding 0.7 s after the key. The drone coasts about 5° on in the turn direction.
  - `rate_teleop_carla` height band 5..40 m (soft), abort 3..45 m since 2026-11-30, for the mountain / savannah worlds (user).
  - `rate_teleop_carla` take-off is now 25 m and `session.max_s` 1800; no horizontal fence (soft 10000 m / abort 10010 m, user: "remove the fence" after hitting the 40 m one). Then, at the user's request, the tilt, held-position and stale-input aborts are off too (tilt 180 deg, position / altitude error 10000 m, rate_inputs 10000 s). Still on: height band 15..45 m, invalid estimate, PX4 rate-mode switch, controller exception / non-finite output, PX4 leaving Offboard. User's chosen CarlaAir flow (2026-11-30):
    T1 carla_sitl.launch.py, T2 rate_teleop.launch.py config:=rate_teleop_carla.yaml (takes off to 25 m, then cmd_vel),
    T3 twist_keys --config rate_teleop_carla.yaml. vel_to_rates stays for the QGC-takes-off flow.
- **`rate_teleop_carla.yaml` changed 2026-11-30 at the user's request** (30 m hover, faster linear, slower yaw). Loads and validates; not flown.
  - Take-off 30 m at 1.5 m/s. Soft band 20–40 m within 40 m; abort 15–45 m and 45 m.
  - Speed caps 3 m/s horizontal, 1 m/s vertical; accelerations 2 / 1 m/s².
  - Yaw cap 0.35 rad/s; controller velocity_max 3 / 1.
  - Timeouts: takeoff 40 s, disarm_after_land 70 s.
  - Radius and floor are guesses from the start view. The handback still lands on the spot.
- **CARLA-Air's own drone controller** wakes on W A S D Space Shift in its window and would fly PX4 over MAVLink
  (AirSim's control link, UDP 14540/14580). Never press them; fly from QGC / ROS 2.
- **PX4 time is epoch-based** (AirSim's SteppableClock): the log start reads 498895 h. The DDS timesync handles
  it (offset 38 ms).
- **PX4 commands** under the launch (`-d`, no pxh): `~/px4_sitl_ws/src/px4_sitl_simulations/firmware/PX4-Autopilot/build/px4_sitl_default/bin/px4-<cmd> ...`
  from any folder (socket `/tmp/px4-sock-0`).

## SITL and QGC gotchas found this session

- **QGC 5.1.5 hides Offboard** from the flight-mode menu by default. Its default hidden list
  (`px4HiddenFlightModesMultiRotor`) is "Manual,Offboard,Rattitude,Precision Land".
  - To show it: click the mode name at the top left, expand the panel, turn on **Edit Displayed
    Flight Modes**, tick Offboard. QGC remembers this.
  - Mode changes need click-and-hold to confirm.
  - PX4 v1.17 itself reports Offboard as selectable all the time; QGC is doing the hiding.
- **QGC's virtual joystick is on** (`virtualJoystick=true` in
  `~/.config/QGroundControl/QGroundControl.ini`). PX4 therefore has manual control in SITL:
  - Offboard loss or Ctrl-C falls back to **Position** (Hold only if there's no manual control).
  - Position mode can be selected from QGC.
  - Keep the virtual throttle centred when taking over.
- **Saved parameters:** `rootfs/parameters.bson` already holds
  `NAV_DLL_ACT 0`. `sitl.yaml` sets it again on every start, so arming doesn't need QGC (gz_x500's
  own default is 2). `COM_RC_IN_MODE` is 1 in SITL (rcS sets it); never set it to 0 there, there's no RC.
- **PX4 runs with `-d`** (there's no `pxh>` under launch). Run commands from
  `~/px4_sitl_ws/src/px4_sitl_simulations/firmware/PX4-Autopilot/build/px4_sitl_default/rootfs` as `../bin/px4-param show X`,
  `../bin/px4-commander status`, `../bin/px4-listener vehicle_status`. Flight logs are in
  `rootfs/log/<date>/`.
- **Logs:**
  - Launch logs: `~/.ros/log/<date-time>/launch.log`.
  - Output of `output='log'` processes (QGC, RViz) also goes there.
  - Python node logs: `~/.ros/log/python3_<pid>_*.log`.
- **QGC shutdown:** QGC ignored SIGINT and SIGTERM on launch shutdown and was SIGKILLed after
  about 15 s. That's harmless.
- **Other airframes** via `px4.model`:
  - `x500_flow`: GPS off, optical flow plus range sensor.
  - `px4vision`: Holybro PX4 Vision shape and tuning, but GPS position, and its model has no flow or range sensor.
- **Disarm delay after landing:** 2 s on the SITL x500.
- **QGC stays in the workflow for both simulators (2026-12-08, user: "the workflow is better when PX4 communicates
  with it"; README step 5, common to both).** `qgc.start: false` still works, but it isn't documented as a setup and
  hasn't been flown. Why it would work, from the v1.17 source:
  - `rcAndDataLinkCheck.cpp`: no GCS blocks arming only if `NAV_DLL_ACT` > 0.
  - Manual control is a mode requirement (modeCheck), so Offboard, Hold, Takeoff and Land arm without it, and
    `failsafe.cpp` `_manual_control_lost_at_arming` ignores RC loss for that flight.
  - Offboard loss without QGC's joystick: the `COM_OBL_RC_ACT` Position fallback has no manual control, so PX4
    flies Return.
  - The self-arming tools (hover_test, hover_and_move, rate_*) don't need QGC; vel_to_rates, teleop, Nav2 and the
    mission do. With `qgc.start: true` and no AppImage, the launch stops and points to README step 5. Readiness
    without QGC: PX4's "Ready for takeoff!" in T1.

## CARLA-Air D435i (carla_d435i, 2026-12-07)

Asked for on 2026-12-07: fly in Town10HD by teleop and run OpenVINS live on a stereo + IMU stream, in ROS 2 Jazzy.
The bridge that recorded the user's earlier CarlaAir D435i bags (`airsim_ros1_bridge`, `write_settings.py`) is not
on this laptop, so this is new. Not run yet.

- **Settings.** `carla_sitl.yaml` `d435i.cameras` gives camera_link (= infra1) in base_link FLU, as sitl.yaml does.
  The launch turns it into two AirSim cameras (`airsim_names`, body FRD: y, z, pitch and yaw change sign) and adds
  them to the profile's vehicle in the settings it writes; the profile file itself is unchanged. Default: 0.40 m
  ahead, 0.10 m below, 30 deg down, 848x480, 87 deg, 5 cm baseline.
- **IMU.** AirSim's default IMU, the one PX4 flies on (AirSim 1.8.1 has no IMU noise settings). Polled over RPC
  in its own process, each new `time_stamp` published once: 333 Hz with 3 ms physics steps. Frame `imu_link` =
  base_link (AirSim's body origin), FLU. Noise measured on CarlaAir's default IMU earlier: OpenVINS acc_n 0.0056,
  gyr_n 0.00048, acc_w 0.00018, gyr_w 0.000014 (x2 white, x10 walk; see memory carlaair-stereo-vio).
- **Images.** One `simGetImages` call for both cameras (one render, one pose), Scene BGR -> mono8, up to `rate_hz`.
  `camera_info` fx from the FOV AirSim reports (`simGetCameraInfo`), infra2 P[3] = -fx * baseline.
- **Restamping.** AirSim's image `time_stamp` is taken after read-back, a varying time after the game tick the image
  shows. The cameras part matches the reply's `camera_orientation` (times the inverse mount) against the IMU part's
  per-sample body orientation (`/carla_d435i/body_orientation`, raw NED/FRD) and uses that sample's time
  (interpolated between samples if one was missed). Ill-posed at rest (turn rate < `min_rate_rad_s`) or ambiguous:
  AirSim's stamp minus the running median lag. Offline check with a synthetic orientation history: 40/40 matched,
  36 on a sample exactly, the rest within 0.7 us.
- **Ground truth.** `/ground_truth/odom` = base_link (the IMU point itself, no lever arm) in `carla_world` (NWU),
  every 3rd sample, only when an IMU read before and after `simGetGroundTruthKinematics` shows the same step.
- **Start-up check (log).** The cameras part compares each camera's AirSim pose with the body pose times the mount
  and the FOV with the config, and warns if they differ (> 0.5 deg, 3 cm, 0.05 deg FOV).
- **Status lines** every `check.report_s`: IMU Hz, missed samples, ground truth Hz; stereo Hz, grab time,
  repeated frames dropped, matched fraction, lag median and range, and why the rest fell back.
- **Process handling.** The parts don't end the launch when they stop (the drone may be flying). They need the
  airsim 1.8.1 client: `d435i.airsim_python` goes on PYTHONPATH (with PYTHONNOUSERSITE).
- **Live OpenVINS** in vio_humble with `live:=true` (the launches read the sim's topics as
  `config/live_sim.yaml` names them), container `VIO_DOMAIN_ID=0` (the sim's domain). Sim terminal `export FASTDDS_BUILTIN_TRANSPORTS=UDPv4`: the root container's
  shared memory and the user's processes may not mix.

- **First run (2026-12-07, Town10HD, log ~/.ros/log/2026-12-07-16-02-07-*).** IMU 333 Hz with ~0 missed, GT
  111 Hz, mount check within tolerance, stereo 13-16 Hz (grab 63-70 ms). Matched residuals 2-6e-7 rad, lag median
  ~50 ms (42-75). Most hover frames fell back (turn rate under 0.02 rad/s), so `min_rate_rad_s` is now 0.002 and
  `match_tol_rad` 5e-6. CarlaAir 0.1.7 ignores `FOV_Degrees`: it reported 89.904 deg for 87, so `hfov_deg` is now
  90 and the FOV warning tolerance 0.2 deg (camera_info always uses the reported FOV). The cameras part died with
  -6 at Ctrl-C (node destroyed under the spin thread): it now joins the thread first. None of this re-run yet.
- **Slow teleop in that run** was two publishers on /cmd_vel (two empty python3 logs started during the flight;
  rate_teleop logged "cmd_vel active" / "stopped or zero" alternating every 20-50 ms for 20 s): the idle keyboard
  sent zeros between the other's commands. twist_keys now refuses to start next to another /cmd_vel publisher (and
  warns if one appears later); rate_teleop's TwistSource warns when the topic has more than one publisher.
- **Second run (2026-12-07 16:14):** restamp matched 60-90 % of hover frames (residual ~2e-7 rad, lag ~50 ms);
  0 % only while landed (turn rate 0). Teleop didn't move: NumLock was off (xset q), so the numpad typed arrows /
  Home / PgUp, which have no action; only `x` (land) reached rate_teleop. twist_keys (release x11) now takes the
  move keys physically down from X (TwistKeys.held, numpad keycodes 79-89 here) whenever anything arrives in the
  terminal, so NumLock doesn't matter; main-keyboard arrows still do nothing. Checked offline (key logic only).
  The cameras part again ignored SIGINT/SIGTERM (blocked in an AirSim call as the sim stopped) and was killed:
  Stopper now hard-exits 2 s after the first signal.

- **User runbooks:** `GAZEBO_SIM.md` (2026-12-08: orchard, live VIO, bag evaluation, other tools, worlds) and
  `CARLA_VIO.md` (2026-12-07): the 4 terminals, VIO choices (OpenVINS / SuperVINS / LET-VINS / mixes), keys, ending a
  run, and the post-run plot. Keep it in step with changes here.
- **Post-run plot (2026-12-08, user: one plotter for both sims, the files from the run's folder):**
  `plot_compare.py --run-dir <live run folder> [...]` takes gt.txt and every estimator file from the folder(s);
  settings in vio_bringup `config/compare_plot_live.yaml`. The per-sim `compare_plot_{gazebo,carla}_live.yaml`
  (file names typed per run) were removed.
