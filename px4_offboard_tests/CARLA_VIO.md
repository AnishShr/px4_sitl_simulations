# Live VIO in CARLA-Air: run it, then plot it

Fly the simulated drone by keyboard in a CARLA town while a VIO estimator runs live on its D435i-style stereo + IMU
stream, then plot the estimate against the simulator's ground truth. For the Gazebo orchard see `GAZEBO_SIM.md`.

## What runs where

```
 CARLA-Air (Unreal 4.26: a CARLA town + the AirSim 1.8.1 plugin, on the RTX)
   ├─ AirSim physics: the drone (Blacksheep frame), 3 ms steps = 333 Hz
   ├─ TCP 4560  ◄── lockstep MAVLink HIL ──►  PX4 v1.17 SITL (airframe 10016 none_iris)
   └─ RPC 41451 ◄── carla_d435i ──► /camera/infra1|infra2/image_rect_raw, /camera/imu, /ground_truth/odom
                                    PX4 ── UDP 8888 ── uXRCE agent ── ROS 2 /fmu/...   (host, Jazzy, domain 0)
                                    PX4 ── UDP 14550 ── QGroundControl
 vio_humble container (Humble, domain 0): OpenVINS / SuperVINS / LET-VINS read the D435i topics directly
 twist_keys ─► /cmd_vel ─► rate_teleop ─► body rates + thrust ─► PX4 rate controller ─► motors (AirSim)
```

- **Lockstep:** AirSim advances physics only after PX4 replies, and PX4's clock is AirSim's. Heavy load slows the whole
  sim down; it doesn't break it.
- **Clocks:** all stamps (PX4, IMU, images, ground truth) are AirSim's clock.
- **Ground truth:** `/ground_truth/odom` is the true pose of the IMU point at 111 Hz. The VIO launches record it next
  to the estimate.
- **Domain:** everything is on ROS domain **0**: the host's default, the container's `VIO_DOMAIN_ID=0`. Keep the sim
  off any domain other ROS 2 robots on your network use, so its arm and Offboard commands reach only the sim.

## Run

Use four terminals, started in this order.

### T1: simulator (CARLA-Air + PX4 + agent + QGC + D435i)

```bash
source ~/px4_sitl_ws/install/setup.bash
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4      # the container runs as root: no shared memory between them
ros2 launch px4_offboard_tests carla_sitl.launch.py
```

Wait for these:
- QGC says the drone is ready to fly.
- Two `mount check infra1/infra2` lines appear. A warning there means the camera placement is off.
- `d435i_imu` and `d435i_cameras` status lines appear every 5 s: IMU ~333 Hz, stereo ~13–16 Hz, missed samples ~0.

To check the streams (optional, in another host terminal):

```bash
ros2 run px4_offboard_tests stereo_imu_check --config carla_sitl.yaml
```

The town is `world.map` in `config/carla_sitl.yaml` (default Town10HD). The installed config is a symlink, so an edit
needs no rebuild.

### T2: VIO, started while the drone is still on the ground

Every estimator here initialises from a still start, so don't start one after take-off.

```bash
cd ~/px4_sitl_ws/src/px4_sitl_simulations/vio_humble && VIO_DOMAIN_ID=0 docker compose run --rm --name vio_humble_sim vio_humble_sim
```

Inside the container:

```bash
L="live:=true gt:=/ground_truth/odom"     # live: the sim's topics, as config/live_sim.yaml names them
```

Then pick one estimator:

| Estimator | Command | Live in the sim |
|---|---|---|
| OpenVINS (stereo) | `ros2 launch vio_bringup openvins_realsense.launch.py $L zupt:=start acc_n:=0.0056 gyr_n:=0.00048 acc_w:=0.00018 gyr_w:=0.000014` | run 2026-12-07, ATE 1.08 m over 341 m |
| SuperVINS (SuperPoint + LightGlue, VINS back end) | `ros2 launch vio_bringup supervins_realsense.launch.py $L acc_n:=0.10 gyr_n:=0.0088 acc_w:=0.0033 gyr_w:=0.00026` | not yet (bags only) |
| LET-VINS (LET-NET2 + VINS-Fusion) | `ros2 launch vio_bringup letvins_realsense.launch.py $L with_mono:=false acc_n:=0.10 gyr_n:=0.0088 acc_w:=0.0033 gyr_w:=0.00026` | not yet (bags only) |
| Plain VINS-Fusion | the LET-VINS line plus `flow_type:=0` | not yet |
| Front-end / back-end mixes | `ros2 launch vio_bringup vio_realsense.launch.py $L back_end:=openvins front_end:=let` (see that file's docstring) | not yet |

- **IMU noise:** the OpenVINS values are the ones measured on CarlaAir's IMU, as Kalibr densities. The VINS values are
  the same noise in VINS-Fusion's per-sample convention: density × √333 Hz.
- **Waiting:** each launch waits for the camera topics and `/tf_static` before it starts, so with T1 not up yet it just
  waits.
- **Live window:** each launch opens one, with the tracking image and a top view against the ground truth.

**Two estimators on the same flight:** open a second shell in the same container and run another line from the table.

```bash
docker exec -it vio_humble_sim bash
```

- Start them a few seconds apart: results are named by start time (to the second).
- They share the CPU and GPU, which affects real-time results.

### T3: teleop controller (takes off to 10 m by itself)

```bash
source ~/px4_sitl_ws/install/setup.bash
ros2 launch px4_offboard_tests rate_teleop.launch.py config:=rate_teleop_carla.yaml
```

Height limits are relative to the take-off point: soft 5–40 m, abort below 3 m or above 45 m. There is no
horizontal fence and no obstacle avoidance.

### T4: keyboard (only one)

```bash
source ~/px4_sitl_ws/install/setup.bash
ros2 run px4_offboard_tests twist_keys --config rate_teleop_carla.yaml
```

Keep this terminal focused while flying. Keys are on the numpad (NumLock on or off):

| Key | Action |
|---|---|
| 8 / 2 | forward / back |
| 4 / 6 | slide left / right |
| 7 / 9 | turn left / right |
| + / − | up / down |
| 5 | stop (brake and hold) |
| * / / | all speeds faster / slower (start 1.5 m/s, 0.5 m/s up, 15 °/s) |
| x | land on the spot and end the session |

**Flying for VIO:**
- Come down to about 5–6 m with `−`. From 10 m the 5 cm stereo sees little depth.
- Keep moving, towards textured buildings.
- Avoid long hovers and turns on the spot.

**Never type in the CARLA window:**
- W A S D, Space and Shift wake CARLA-Air's own drone controller, which then fights PX4.
- P turns off collisions; the drone once landed through the beach.

### Ending a run

1. Press `x` in T4. The drone lands.
2. Ctrl+C T2, the VIO. It writes the files below and logs the ATE.
3. Ctrl+C T4 and T3.
4. Ctrl+C T1. The simulator closes; QGC may take ~15 s.

## Post-run plot: ground truth vs VIO

Each VIO launch writes its files into a folder of its own, `live_<stamp>_<setup>/`, in
`~/px4_sitl_ws/src/px4_sitl_simulations/vio_humble/data/live/results/` (`/root/data/live/results` in the container). `<stamp>` is `YYYYMMDD_HHMMSS`, the start
time of that VIO launch, and `<setup>` the estimator's setup (e.g. `ov_stereo_klt`). In the folder:

| File | Contents |
|---|---|
| `<estimator>.txt` | the estimate, TUM format, IMU pose |
| `gt.txt` | the ground truth recorded with it (`/ground_truth/odom`), TUM |
| `<estimator>_summary.txt` | the ATE logged at Ctrl+C |
| `view.mp4` | the live window as a video |
| `timing.txt` | the estimator's per-frame timing |
| `ov/` (OpenVINS), `vins.yaml`, `vins_cam*.yaml`, `vins_out/` (SuperVINS, LET-VINS) | the estimator's config, written at the start |

Trajectory files per estimator:

| Estimator | Trajectory file |
|---|---|
| OpenVINS | `live_<stamp>_ov_stereo_klt/openvins.txt` |
| SuperVINS | `live_<stamp>_stereo/supervins.txt` |
| LET-VINS | `live_<stamp>_letvins_stereo/letvins.txt` |
| VINS-Fusion (`flow_type:=0`) | `live_<stamp>_vinsklt_stereo/vinsfusion.txt` |

Runs from before this layout (2026-12-08) have the same files side by side in `live/results/`, each name prefixed
with `live_<stamp>_<setup>_` (e.g. `live_<stamp>_ov_stereo_klt_openvins.txt`).

### 1. Find the run

```bash
R=~/px4_sitl_ws/src/px4_sitl_simulations/vio_humble/data/live/results
ls -t $R | head                          # the newest runs first
ls $R/live_<stamp>_*/                    # a run's files
cat $R/live_<stamp>_*/*_summary.txt      # the numbers only
```

### 2. Point the plot config at it

Edit `~/px4_sitl_ws/src/px4_sitl_simulations/vio_humble/vio_humble_ws/src/vio_bringup/config/compare_plot_carla_live.yaml`. Only these lines change:

```yaml
ground_truth: live_<stamp>_ov_stereo_klt/gt.txt
output: ~/px4_sitl_ws/src/px4_sitl_simulations/vio_humble/data/carlaAir/live_plots/live_<stamp>.png
title: "CARLA-Air Town10HD live, <date time>"      # keep it short: the figure is one narrow panel
runs:
  - {label: "OpenVINS",  trajectory: live_<stamp>_ov_stereo_klt/openvins.txt,  color: "#E377C2"}  # pink
  - {label: "SuperVINS", trajectory: live_<stamp2>_stereo/supervins.txt,       color: "#8C564B"}  # brown
  - {label: "LET-VINS",  trajectory: live_<stamp3>_letvins_stereo/letvins.txt, color: "#D62728"}  # red
```

- **Runs:** keep one `runs:` line per estimator you ran.
- **Ground truth with several estimators on one flight:** each wrote its own `gt.txt` of the same ground truth. Use
  the one from the estimator started first and stopped last, since it covers the whole flight. Every run is cropped to
  its time span.
- **Unchanged settings:**
  - `folder` is the results folder above.
  - `align: se3` fits each run to the ground truth (Umeyama).
  - `panels: [top]` and `ate_bars: se3` give the top view only, with ATE and max error in the legend.
  - `show: true` opens the figure after saving.

### 3. Plot (host terminal, not the container)

```bash
P=~/px4_sitl_ws/src/px4_sitl_simulations/vio_humble/vio_humble_ws/src/vio_bringup
python3 $P/scripts/plot_compare.py --config $P/config/compare_plot_carla_live.yaml --dry-run   # check: files, overlap, ATE table
python3 $P/scripts/plot_compare.py --config $P/config/compare_plot_carla_live.yaml
```

The second command does three things:
- writes the PNG at `output`;
- writes an ATE table (`.txt`) next to it: SE(3) and Sim(3) ATE, max error, scale;
- opens the figure in a window. The script ends when you close it.

Run it on the host: the results folder belongs to root, so the figure goes to `data/carlaAir/live_plots` instead.

## Troubleshooting

| Symptom | Cause / fix |
|---|---|
| Teleop slow or jerky, drone keeps stopping | Two `/cmd_vel` publishers, e.g. two twist_keys. twist_keys refuses to start next to another one, and rate_teleop warns. Check: `ros2 topic info -v /cmd_vel` |
| Keys do nothing | T4 isn't the focused window, or a key went to the CARLA window. |
| No VIO output / it waits forever | T1's D435i parts aren't up, or the container isn't on domain 0 (`VIO_DOMAIN_ID=0`), or T1 lacks `FASTDDS_BUILTIN_TRANSPORTS=UDPv4`. Check `ros2 topic hz /camera/imu` in the container: ~333 Hz. |
| OpenVINS never initialises | It was started after take-off. Restart it with the drone on the ground. |
| Sim slower than real time | Lower `world.quality` in `config/carla_sitl.yaml` (Epic ran at 1.00 in Town10HD). |
| `d435i_cameras` matched fraction ~0 while hovering | Expected only while landed (no rotation to match). Those frames use the running median lag. |
| Drone sinks through the ground | P was pressed in the CARLA window. Restart T1. |

Background and history: `CLAUDE.md`, sections "CARLA-Air SITL" and "CARLA-Air D435i".
