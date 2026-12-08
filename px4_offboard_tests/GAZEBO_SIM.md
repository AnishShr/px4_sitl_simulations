# Gazebo simulation (orchard): fly, run VIO, plot

Fly PX4's x500 with a D435i-style camera over the orchard in Gazebo, by keyboard. Run a VIO estimator live on its
stereo + IMU stream, then plot the estimate against Gazebo's ground truth. For CARLA-Air worlds see `CARLA_VIO.md`.
The VIO commands and plots are the same; T1, the teleop config and the IMU noise differ.

## What runs where

```
 Gazebo Harmonic (orchard_px4 world, 4 ms physics = 250 Hz, sim time)
   ├─ gz-transport ◄──► PX4 v1.17 SITL (airframe 4001_gz_x500): sensors + clock in, motor speeds out
   └─ ros_gz_bridge ──► /camera/infra1|infra2/image_rect_raw, /camera/imu, /ground_truth/odom, /clock
                        PX4 ── UDP 8888 ── uXRCE agent ── ROS 2 /fmu/...   (host, Jazzy, domain 0)
                        PX4 ── UDP 14550 ── QGroundControl
 vio_humble container (Humble, domain 0): OpenVINS / SuperVINS / LET-VINS read the D435i topics directly
 twist_keys ─► /cmd_vel ─► rate_teleop ─► body rates + thrust ─► PX4 rate controller ─► motors (Gazebo)
```

- **Drone:** PX4's x500 (hover thrust 0.744) plus a D435i-style camera. The launch writes the model
  (`~/.ros/px4_offboard_tests/x500_d435i.sdf`) and spawns it; PX4 attaches to it.
- **Camera:** 0.12 m ahead of base_link, 30° down. Two IR cameras, 848×480, 87°, 5 cm baseline, 25 Hz,
  pixel noise 0.007, no distortion.
- **IMU:** the camera's own IMU at 250 Hz, one sample per physics step, so every frame has an IMU sample with exactly
  its stamp. White noise is a D435i's measured Allan values; there is no bias random walk.
- **Ground truth:** `/ground_truth/odom` at 250 Hz is Gazebo's exact pose of the **model frame**, 0.24 m below
  base_link; see [the ground-truth note](#ground-truth-note).
- **Clocks:** all camera, IMU and ground-truth stamps are Gazebo sim time. `/clock` is published too.
- **Domain:** everything is on ROS domain **0**: the host's default, the container's `VIO_DOMAIN_ID=0`. Keep the sim
  off any domain other ROS 2 robots on your network use, so its arm and Offboard commands reach only the sim.
- **Settings:** in `config/sitl.yaml`: `gazebo` for the world, `px4`, and `d435i` for the camera, IMU and ground
  truth.

### The orchard

- Flat ground covering x −10..38 m and y −10..28 m. Nothing exists beyond it.
- 225 olive trees in rows along x, 3 m apart. Canopy from 0.4 m up to 2.0 m; trunks 1.6 m apart within a row.
- **No flying between the rows:** the lanes are 0.1–0.7 m free and the x500 is 0.6 m across.
- The nearest trunk is 2.75 m in front (+x) of the spawn point. Take off to about 3 m before flying forward.
- The GPS origin is in Greece (39.51 N, 22.43 E), so QGC's map shows the drone there.

## Run

Use four terminals, started in this order.

### T1: Gazebo + PX4 + agent + QGC + D435i

```bash
source ~/px4_sitl_ws/install/setup.bash
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4      # the container runs as root: no shared memory between them
ros2 launch px4_offboard_tests sitl.launch.py
```

Wait for these:
- The Gazebo window shows the orchard with the drone.
- QGC says the drone is ready to fly.
- The launch has printed the camera's calibration (fx = fy ≈ 446.8, cx 424, cy 240).

To check the streams (optional, another host terminal): IR pairs at 25 Hz with equal stamps, the IMU at 250 Hz, and
an IMU sample at every frame's stamp.

```bash
ros2 run px4_offboard_tests stereo_imu_check --config sitl.yaml
```

Watch the real-time factor in the Gazebo window: two rendered cameras cost GPU time. A factor below 1 slows the whole
sim down evenly; it doesn't break it.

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

| Estimator | Command |
|---|---|
| OpenVINS (stereo) | `ros2 launch vio_bringup openvins_realsense.launch.py $L zupt:=start acc_n:=0.00103825 gyr_n:=0.000102721 acc_w:=4.13279e-05 gyr_w:=1.11062e-06` |
| SuperVINS (SuperPoint + LightGlue, VINS back end) | `ros2 launch vio_bringup supervins_realsense.launch.py $L` |
| LET-VINS (LET-NET2 + VINS-Fusion) | `ros2 launch vio_bringup letvins_realsense.launch.py $L with_mono:=false` |
| Plain VINS-Fusion | the LET-VINS line plus `flow_type:=0` |
| Front-end / back-end mixes | `ros2 launch vio_bringup vio_realsense.launch.py $L back_end:=openvins front_end:=let` (see that file's docstring) |

- **OpenVINS noise:** the white noise is the sim's (`sitl.yaml` `d435i.imu`). The random walks are a D435i's: the
  sim has no bias walk, but OpenVINS needs some.
- **ZUPT:** `zupt:=start` lets OpenVINS initialise at rest, after about 2 s of stillness on the ground. Its
  zero-velocity updates stop at the first motion; `zupt:=always` keeps them whenever the drone is still. The launch
  stops on any other value, `true` included.
- **VINS launches:** they keep their default noise. LET-VINS got 0.09 m ATE with it on an orchard bag on 2026-11-26.
- **Waiting:** each launch waits for the camera topics and `/tf_static` before it starts.
- **Live window:** each launch opens one, with the tracking image and a top view against the ground truth.

**Two estimators on the same flight:** open a second shell in the same container and run another line from the table.

```bash
docker exec -it vio_humble_sim bash
```

- Start them a few seconds apart: results are named by start time (to the second).
- They share the CPU and GPU with Gazebo's rendering.

### T3: teleop controller (takes off to 3 m by itself)

```bash
source ~/px4_sitl_ws/install/setup.bash
ros2 launch px4_offboard_tests rate_teleop.launch.py config:=rate_teleop_sitl.yaml
```

`rate_teleop_sitl.yaml` is also the launch's default. Never use it in CARLA-Air: its hover thrust is the x500's
0.744.

Limits, all relative to the take-off point:

| | Soft (braked smoothly) | Abort (hands back to PX4) |
|---|---|---|
| Height | 2.6–4.0 m | below 2.3 m or above 4.5 m |
| Horizontal | 7 m radius | 8 m radius |
| Session | | 300 s, then PX4 lands |

### T4: keyboard (only one)

```bash
source ~/px4_sitl_ws/install/setup.bash
ros2 run px4_offboard_tests twist_keys --config rate_teleop_sitl.yaml
```

Keep this terminal focused while flying. Keys are on the numpad (NumLock on or off):

| Key | Action |
|---|---|
| 8 / 2 | forward / back |
| 4 / 6 | slide left / right |
| 7 / 9 | turn left / right |
| + / − | up / down |
| 5 | stop (brake and hold) |
| * / / | all speeds faster / slower (start 0.3 m/s, 0.2 m/s up, 20 °/s; caps 0.5, 0.3, 35 °/s) |
| x | land on the spot and end the session |

**Flying for VIO:**
- Keep translating. With 5 cm stereo, OpenVINS needs motion to triangulate the canopy. A long hover or a turn on the
  spot gives it few visual updates.
- Stay above the rows: teleop keeps you above 2.6 m.
- Before `x`, move over a gap or back over the take-off spot: the drone lands where it is.

### Ending a run

1. Press `x` in T4. The drone lands.
2. Ctrl+C T2, the VIO. It writes the files below and logs the ATE.
3. Ctrl+C T4 and T3.
4. Ctrl+C T1. Gazebo, PX4 and the agent stop; QGC may take ~15 s.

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

Edit `~/px4_sitl_ws/src/px4_sitl_simulations/vio_humble/vio_humble_ws/src/vio_bringup/config/compare_plot_gazebo_live.yaml`: replace each
`YYYYMMDD_HHMMSS` with that run's stamp, and set the title. The paths are relative to `folder`, the results folder
above.

```yaml
ground_truth: live_<stamp>_ov_stereo_klt/gt.txt
output: ~/px4_sitl_ws/src/px4_sitl_simulations/vio_humble/data/sim/live_plots/live_<stamp>.png
title: "Gazebo orchard live, <date time>"
runs:
  - {label: "OpenVINS",  trajectory: live_<stamp>_ov_stereo_klt/openvins.txt,  color: "#E377C2"}  # pink
  - {label: "SuperVINS", trajectory: live_<stamp2>_stereo/supervins.txt,       color: "#8C564B"}  # brown
  - {label: "LET-VINS",  trajectory: live_<stamp3>_letvins_stereo/letvins.txt, color: "#D62728"}  # red
```

- **Runs:** keep one `runs:` line per estimator you ran; delete the others.
- **Ground truth with several estimators on one flight:** each wrote its own `gt.txt` of the same ground truth. Use
  the one from the estimator started first and stopped last, since it covers the whole flight.
- **Unchanged settings:**
  - `align: se3` fits each run to the ground truth (Umeyama).
  - `panels: [top]` and `ate_bars: se3` give the top view only, with ATE and max error in the legend.
  - `show: true` opens the figure after saving.

### 3. Plot (host terminal, not the container)

```bash
P=~/px4_sitl_ws/src/px4_sitl_simulations/vio_humble/vio_humble_ws/src/vio_bringup
python3 $P/scripts/plot_compare.py --config $P/config/compare_plot_gazebo_live.yaml --dry-run   # check: files, overlap, ATE table
python3 $P/scripts/plot_compare.py --config $P/config/compare_plot_gazebo_live.yaml
```

The second command does three things:
- writes the PNG at `output`;
- writes an ATE table (`.txt`) next to it: SE(3) and Sim(3) ATE, max error, scale;
- opens the figure in a window. The script ends when you close it.

### Ground-truth note

The live recorder compares each estimator's IMU pose with `/ground_truth/odom`, which is the model frame:
- base_link is 0.24 m above the model frame;
- the camera IMU is about 0.11 m ahead of it and 0.27 m above it.

The SE(3) fit absorbs the constant part. The ~0.11 m horizontal part turns with the heading, so turns can add up to
~0.1–0.2 m to the live ATE. That matters here, where good runs are at 0.1–0.3 m.

For exact numbers, use the recorded-bag path below, which moves the ground truth to the IMU.

## Exact evaluation: record a bag, run VIO on it

This path takes its ground truth at the IMU and also compares against PX4's own estimate and the Nav2 plan. Details
are in `CLAUDE.md`, "VIO evaluation in SITL".

1. **Record** in another host terminal, with T1 up and before take-off. Then fly with T3 / T4 (or Nav2 / a mission,
   below).

   ```bash
   source ~/px4_sitl_ws/install/setup.bash
   ros2 launch px4_offboard_tests record.launch.py
   ```

   - It records the camera, IMU, ground truth, `/tf_static`, `/clock`, the plan and PX4's odometry.
   - Output is MCAP, `~/px4_sitl_ws/src/px4_sitl_simulations/vio_humble/data/sim/orchard_<date-time>`, about 1.2 GB a minute.
   - Ctrl+C it after landing.

2. **Ground truth at the IMU.** Set `bag:` in `config/sim_eval.yaml` to the new bag, then run:

   ```bash
   ros2 run px4_offboard_tests sim_bag_to_gt --config sim_eval.yaml
   ```

   It writes `<bag>_gt/` (`gt_imu.txt` and more) and prints the container commands for step 3.

3. **VIO on the bag** in the container. Use the printed commands: a separate domain
   (`VIO_DOMAIN_ID=20 VIO_LOCALHOST_ONLY=1`), `humble_metadata.py <bag>`, then e.g.
   `openvins_realsense.launch.py bag:=... stereo:=true gt:=.../gt_imu.txt` with the noise values.
   - Results go to `<bag's folder>/results/`.
   - `bag_start:=` about 3–4 s before the first motion skips the ground and take-off.

4. **Compare** on the host:

   ```bash
   ros2 run px4_offboard_tests sim_vio_compare --config sim_eval.yaml
   ```

   - `compare.runs` in `sim_eval.yaml` lists the result files.
   - It writes `<bag>_gt/compare.png` (top view, your plot style) and `compare_summary.yaml`: the ATE, the
     SE(3)-best ATE, the Sim(3) scale, drift, and distance to the plan.

**Earlier result (2026-11-26 bag, camera 30° down, 52 m mission):** LET-VINS stereo ATE 0.092 m, OpenVINS stereo
0.286 m, PX4 with GPS 0.047 m. The sim is optimistic: no IMU bias walk, exact calibration and sync, no blur.

## Other things to fly in Gazebo

All of these run with T1 up, each in its own terminal, with `source ~/px4_sitl_ws/install/setup.bash`.

| What | Command |
|---|---|
| Hover test (arm, take off, hold, land) | `ros2 launch px4_offboard_tests hover_test.launch.py config:=hover_test_sitl.yaml` |
| Body-rate hover + step test | `ros2 launch px4_offboard_tests rate_hover_test.launch.py config:=rate_hover_test_sitl.yaml` |
| Manual body rates + thrust | `ros2 launch px4_offboard_tests rate_manual.launch.py config:=rate_manual_sitl.yaml`, plus `ros2 run px4_offboard_tests rate_keys` (its default config is `rate_manual_sitl.yaml`) |
| cmd_vel → rates only; QGC arms, takes off and lands | `ros2 launch px4_offboard_tests vel_to_rates.launch.py config:=vel_to_rates_sitl.yaml`, plus `ros2 run px4_offboard_tests twist_keys --config vel_to_rates_sitl.yaml` |
| Nav2 goals from RViz (starts teleop itself) | `ros2 launch px4_offboard_tests nav2.launch.py config:=nav2_sitl.yaml` |
| Zigzag mission over the rows (with Nav2 up) | `ros2 launch px4_offboard_tests mission.launch.py config:=mission_orchard.yaml` |

- **Dry runs:** most take `dry_run:=true`, which sends nothing to PX4. The rate tools also take `monitor:=true`.
- **Nav2:** it doesn't know the trees (empty map), so fly its goals at 3 m or higher.
- **Mission:** the zigzag is 50 m long, about 3 minutes, with 90° and 180° turns. Record it for the bag evaluation.

## Other Gazebo worlds

Set the world in `config/sitl.yaml`. The installed config is a symlink to the source, so no rebuild is needed.

- `gazebo.world` is the world's name. It must match `<world name>` inside the file.
- `gazebo.world_file` is where the file is: `""` = PX4's worlds folder, a bare name = this package's `worlds/`.
- `orchard_px4` (`worlds/orchard_px4.sdf`) is the default.
- **PX4's own worlds:** `default` (a bare plane: nothing for VIO to track), `forest`, `baylands` (both download from
  Gazebo Fuel the first time), `lawn`, `walls`.
- **Clearpath worlds:** `pipeline`, `solar_farm`, `construction`, `office` and `warehouse` would need converting first,
  as the orchard was: PX4's systems and 4 ms physics.
- **A new world needs new limits:** `rate_teleop_sitl.yaml`'s heights and fence are set for the orchard. Lower or
  raise them for the new world's obstacles.

## Troubleshooting

| Symptom | Cause / fix |
|---|---|
| Teleop slow or jerky, drone keeps stopping | Two `/cmd_vel` publishers, e.g. two twist_keys. twist_keys refuses to start next to another one, and rate_teleop warns. Check: `ros2 topic info -v /cmd_vel` |
| Keys do nothing | T4 isn't the focused window. |
| Teleop aborts soon after take-off | It hit a limit: 8 m from the take-off point, or the 2.3 / 4.5 m height band. Its log says which. |
| No VIO output / it waits forever | T1's camera bridge isn't up, or the container isn't on domain 0 (`VIO_DOMAIN_ID=0`), or T1 lacks `FASTDDS_BUILTIN_TRANSPORTS=UDPv4`. Check `ros2 topic hz /camera/imu` in the container: ~250 Hz. |
| OpenVINS never initialises | It was started after take-off, or the drone never sat still for ~2 s. Restart it on the ground. |
| OpenVINS drifts away while hovering | Too little translation to triangulate (5 cm stereo). Keep moving. |
| Gazebo slower than real time | GPU load from the two cameras: close other GPU programs. Everything stays in sync, just slower. |
| Offboard missing from QGC's mode menu | QGC 5.1.5 hides it by default: click the mode name, expand the panel, turn on "Edit Displayed Flight Modes", tick Offboard. |

## Status

- **Flown in Gazebo SITL:** hover tests, `rate_teleop` (2026-11-27), and the Nav2 mission over the orchard
  (2026-11-26, recorded).
- **VIO on recorded orchard bags (2026-11-26):** OpenVINS and LET-VINS.
- **Live VIO in the orchard (T2 above):** not run yet.

Background and history: `CLAUDE.md`, sections "D435i stereo camera on the SITL drone", "Waypoint missions",
"VIO evaluation in SITL" and "Worlds".
