# px4_sitl_simulations

PX4 software-in-the-loop (SITL) simulations with ROS 2. The same PX4 v1.17 firmware flies a simulated drone in one of
two kinds of world:

- **Gazebo Harmonic:** PX4's x500 with a simulated D435i stereo camera + IMU, in an olive orchard (default) or one of
  PX4's own worlds.
- **AirSim worlds (Unreal Engine):** CARLA-Air towns (Town01–05, Town10HD) or Microsoft AirSim 1.8.1's
  LandscapeMountains and Africa_Savannah. PX4 runs in lockstep with AirSim's physics over MAVLink, and a D435i-style
  stereo + IMU stream comes from AirSim.

Both kinds give the same ROS 2 interface: PX4's topics on `/fmu/...` through the uXRCE-DDS agent, and RealSense-style
camera topics (`/camera/infra1|infra2/...`, `/camera/imu`) plus `/ground_truth/odom`. The same controllers, keyboard
teleop and VIO evaluation tools work in both.

The VIO estimators (OpenVINS, SuperVINS, LET-VINS) run live on that camera stream in a ROS 2 Humble Docker container,
`vio_humble_sim` (folder `vio_humble/`), whose Dockerfile and workspace are in this repository too.

Everything comes from this repository: the ROS 2 package, and as git submodules px4_msgs, the uXRCE-DDS agent,
PX4-Autopilot itself and the VIO estimators. It is meant to be cloned into the `src/` folder of the workspace
`~/px4_sitl_ws`. **Clone it with `--recursive`**, so all submodules (and PX4's own) come with it:

```bash
mkdir -p ~/px4_sitl_ws/src && cd ~/px4_sitl_ws/src
git clone --recursive https://github.com/AnishShr/px4_sitl_simulations.git
```

The full installation is [below](#installation).

## Contents

```
~/px4_sitl_ws/src/px4_sitl_simulations/
├── README.md
├── px4_offboard_tests/               the ROS 2 package (ament_python)
│   ├── launch/                       sitl.launch.py (Gazebo), carla_sitl.launch.py (AirSim worlds), controllers, Nav2 …
│   ├── config/                       one YAML per launch; *_sitl.yaml = Gazebo, *_carla.yaml = AirSim worlds
│   │   └── airsim/px4_blacksheep.json   AirSim settings profile: PX4 vehicle, Blacksheep frame, lockstep
│   ├── worlds/orchard_px4.sdf        Clearpath's olive orchard, made PX4-ready (PX4's Gazebo systems, 4 ms physics)
│   ├── px4_offboard_tests/           the nodes
│   ├── GAZEBO_SIM.md                 runbook: Gazebo orchard, live VIO, plots, bag evaluation
│   ├── CARLA_VIO.md                  runbook: CARLA-Air, live VIO, plots
│   └── CLAUDE.md                     design notes and history of every tool
├── px4_msgs/                         submodule: PX4/px4_msgs, branch release/1.17 (PX4's ROS 2 message types)
├── Micro-XRCE-DDS-Agent/             submodule: eProsima's agent, v2.4.3 (PX4 <-> ROS 2 over UDP 8888)
├── firmware/                         COLCON_IGNORE: colcon and rosdep skip everything in here
│   └── PX4-Autopilot/                submodule: PX4 v1.17.0, built with make (not colcon)
├── tools/                            COLCON_IGNORE: not ROS packages
│   ├── px4shell.sh                   a ROS-free shell for building PX4
│   └── examples/                     two standalone position-control scripts (offboard_demo.py, keyboard_teleop.py)
└── vio_humble/                       COLCON_IGNORE: the VIO container (ROS 2 Humble), not built by the host's colcon
    ├── Dockerfile                    the image: Humble, CUDA 12.8, cuDNN 9, ONNX Runtime 1.22, Ceres 2.1
    ├── docker-compose.yml            build and run: host network, GPU, X11, the two mounts below
    ├── setup.yaml, setup_workspace.py   apply vio_bringup's patches to the estimator submodules (run once, on the host)
    ├── vio_humble_ws/src/            mounted as /root/vio_humble_ws, built inside the container
    │   ├── vio_bringup/              VIO launches (live and bags), plot_compare.py, plot configs, patches, LET-NET2 model
    │   ├── open_vins/                submodule: rpng/open_vins v2.7
    │   ├── SuperVINS/                submodule: luohongk/SuperVINS (SuperPoint + LightGlue)
    │   └── LET-NET2/                 submodule: linyicheng1/LET-NET2 (LET-NET2 + VINS-Fusion)
    └── data/                         not in git: results, recordings, plots; mounted as /root/data
```

The host's colcon builds three packages from this repo: `px4_offboard_tests`, `px4_msgs` and `microxrcedds_agent`.
The container's colcon builds `vio_humble_ws` (vio_bringup, OpenVINS, SuperVINS, LET-VINS).

## Tested setup

| Part | Version |
|---|---|
| OS | Ubuntu 24.04 |
| ROS 2 | Jazzy |
| PX4-Autopilot | v1.17.0, submodule `firmware/PX4-Autopilot` (airframes 4001_gz_x500 in Gazebo, 10016_none_iris in AirSim worlds) |
| px4_msgs | branch `release/1.17`, submodule `px4_msgs` (must match the PX4 version) |
| Micro XRCE-DDS Agent | v2.4.3, submodule `Micro-XRCE-DDS-Agent`, built by colcon |
| Gazebo | Harmonic (gz-sim 8) |
| CARLA-Air | 0.1.7 (Unreal Engine 4.26 + AirSim 1.8.1 plugin) |
| AirSim worlds | Microsoft AirSim 1.8.1 releases: LandscapeMountains, Africa_Savannah |
| AirSim Python client | `airsim` 1.8.1 on `rpc-msgpack` |
| QGroundControl | v5.1.5 AppImage |
| Docker | Docker Engine 29 with the Compose plugin, NVIDIA Container Toolkit 1.20 |
| VIO container | ROS 2 Humble (`osrf/ros:humble-desktop`), CUDA 12.8, cuDNN 9, ONNX Runtime 1.22, Ceres 2.1 |
| GPU | NVIDIA RTX, 8 GB, on a hybrid-graphics laptop (PRIME render offload). CARLA Town10HD at Epic quality uses about 8 GB of VRAM |

## Installation

Steps 1–5 are common to both simulators. Then add the step for your simulator: 6 for Gazebo, 7 for the AirSim
worlds, or both. The VIO container (8) is optional and works the same with either.

| You want | Steps |
|---|---|
| Gazebo (the orchard, PX4's worlds) | 1–5, then 6 |
| AirSim worlds (CARLA-Air, LandscapeMountains, Africa_Savannah) | 1–5, then 7 |
| Live VIO (OpenVINS, SuperVINS, LET-VINS), with either simulator | 8 |

The configs assume these paths (see [Paths the configs use](#paths-the-configs-use) to change them):

| What | Where |
|---|---|
| ROS 2 workspace | `~/px4_sitl_ws`, this repo in `src/px4_sitl_simulations` |
| PX4-Autopilot | `~/px4_sitl_ws/src/px4_sitl_simulations/firmware/PX4-Autopilot` (the submodule) |
| PX4's Python venv | `~/px4_venv` |
| QGroundControl | `~/Downloads/QGroundControl-x86_64.AppImage` |
| AirSim worlds (only for AirSim worlds) | `~/airsim_sim/envs/` |
| AirSim Python client (only for AirSim worlds) | `~/airsim_ros_venv` |
| VIO container (only for VIO) | `~/px4_sitl_ws/src/px4_sitl_simulations/vio_humble` (image `vio_humble_sim`) |

### 1. ROS 2 Jazzy and build tools

Install ROS 2 Jazzy Desktop from the [official guide](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)
(`ros-jazzy-desktop`). Then add the build tools:

```bash
sudo apt install git python3-colcon-common-extensions python3-rosdep
sudo rosdep init        # once per machine; skip if it says the file already exists
rosdep update
```

The other ROS packages (ros_gz, Nav2, Clearpath's Gazebo meshes, teleop_twist_keyboard, rosbag2 MCAP …) are installed
by `rosdep` in step 4.

### 2. Clone this repository into the workspace

```bash
mkdir -p ~/px4_sitl_ws/src && cd ~/px4_sitl_ws/src
git clone --recursive https://github.com/AnishShr/px4_sitl_simulations.git
```

- **`--recursive` is required.** It clones the three submodules and PX4's own submodules (NuttX, MAVLink, the Gazebo
  models …). PX4 with its submodules is about 3 GB.
- **Cloned without it?** The submodule folders are then empty. Fetch them with
  `git -C ~/px4_sitl_ws/src/px4_sitl_simulations submodule update --init --recursive`.
- **After a `git pull`**, run the same `submodule update --init --recursive`, so the submodules move to the commits
  the repo pins.

### 3. PX4 toolchain and the PX4 build

PX4's setup script (from the submodule) installs the compilers, Gazebo Harmonic (from packages.osrfoundation.org)
and PX4's Python packages (empy, kconfiglib, pyulog …). The Python packages go into their own venv, `~/px4_venv`. On
Ubuntu 24.04 the script runs pip with `--break-system-packages`, so without an active venv they would land in
`~/.local`, where every Python program of yours, ROS 2 nodes included, loads them too. `tools/px4shell.sh` and the
sim launches use this venv (`paths.px4_venv`).

```bash
sudo apt install python3.12-venv   # Ubuntu's Python can't make a venv without it (also used for step 7's venv)
python3 -m venv ~/px4_venv
source ~/px4_venv/bin/activate
bash ~/px4_sitl_ws/src/px4_sitl_simulations/firmware/PX4-Autopilot/Tools/setup/ubuntu.sh --no-nuttx   # SITL only: no flight-controller toolchain
deactivate
```

Only the Gazebo simulations use Gazebo. The script's `--no-sim-tools` would skip it on a machine for AirSim worlds
only, but that setup isn't tested. PX4 builds its Gazebo bridge only if Gazebo is installed at build time, so
adding Gazebo later also means rebuilding PX4 from clean.

Build PX4's SITL binary in a shell **without ROS** (a sourced ROS environment can mix its own libraries into the
build). `tools/px4shell.sh` opens one, with `~/px4_venv` active:

```bash
~/px4_sitl_ws/src/px4_sitl_simulations/tools/px4shell.sh
cd ~/px4_sitl_ws/src/px4_sitl_simulations/firmware/PX4-Autopilot && make px4_sitl
exit
```

The launch files only start PX4; they don't build it. Rebuild with the same three lines after PX4 changes. The build
stays inside the submodule (`build/px4_sitl_default`, ignored by git), as do PX4's parameters and flight logs from
Gazebo runs (`build/px4_sitl_default/rootfs`).

### 4. Build the workspace

```bash
cd ~/px4_sitl_ws
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install
```

- `rosdep` installs everything `px4_offboard_tests/package.xml` and px4_msgs list, including
  `ros-jazzy-clearpath-gz`. The orchard world takes its meshes from that package
  (`/opt/ros/jazzy/share/clearpath_gz/meshes/orchard`).
- `firmware/COLCON_IGNORE` keeps colcon and rosdep out of PX4-Autopilot, which contains `package.xml` files of its own.
- The agent's build downloads its own Fast-DDS libraries, so it needs internet the first time. px4_msgs takes a few
  minutes to build.
- `--symlink-install` makes the installed launch and config files links to `src`: later edits to them need no
  rebuild. A new file does.
- Don't put another px4_msgs into `~/px4_sitl_ws/src`: colcon stops on two packages with the same name.

Each new terminal then needs:

```bash
source ~/px4_sitl_ws/install/setup.bash
```

### 5. QGroundControl

QGroundControl (QGC) is the ground station, for both simulators. It shows the drone's mode, arming state, position
and PX4's messages, and it is where you take over by hand (Hold, Land). With `vel_to_rates`, `teleop`, Nav2 and the
waypoint mission you also arm, take off and switch to Offboard in QGC; the other tools do that themselves. The sim
launches start QGC from `~/Downloads/QGroundControl-x86_64.AppImage` (`paths.qgc`). Tested with QGC
[v5.1.5](https://github.com/mavlink/qgroundcontrol/releases/tag/v5.1.5).

**5.1 Install it** as in QGC's
[Ubuntu install guide](https://docs.qgroundcontrol.com/Stable_V5.1/en/qgc-user-guide/getting_started/download_and_install.html):
its system packages, then the x86_64 AppImage, made executable. Keep the AppImage in `~/Downloads` as
`QGroundControl-x86_64.AppImage`, the path in the configs' `paths.qgc`, or set `paths.qgc` to where you put it. The
simulations connect over UDP only, so the guide's serial-port steps (dialout group, ModemManager) can be skipped.

**5.2 Start it once by hand** to check that it opens, then close it: `~/Downloads/QGroundControl-x86_64.AppImage`.
In the simulations, let the launch start it, and don't open a second QGC next to it.

**5.3 Show the Offboard mode.** QGC 5.1 hides it from the flight-mode menu. The tools that fly by themselves switch
PX4 to Offboard on their own, but `vel_to_rates`, `teleop`, Nav2 and the mission wait for you to pick it in QGC.
Click the mode name in the toolbar, expand the panel, turn on "Edit Displayed Flight Modes", and tick Offboard.

### 6. Gazebo

Nothing more to install. Step 3 installed Gazebo Harmonic, and step 4 installed Clearpath's meshes for the orchard
world (`ros-jazzy-clearpath-gz`). To check both:

```bash
gz sim --versions                                     # 8.x: Harmonic
ls /opt/ros/jazzy/share/clearpath_gz/meshes/orchard   # the orchard's meshes
```

`gazebo.nvidia_offload: true` in `px4_offboard_tests/config/sitl.yaml` renders on the NVIDIA GPU of a hybrid-graphics
laptop. Set it to false on a machine without an NVIDIA GPU.

Then [run it](#gazebo-orchard).

### 7. AirSim worlds (only for CARLA-Air and the AirSim 1.8.1 worlds)

**Worlds.** Each world is a packaged Unreal game: download and unzip. CARLA-Air is 6.4 GB; the AirSim worlds are about
1 GB each.

```bash
mkdir -p ~/airsim_sim/envs
cd ~/Downloads
wget https://huggingface.co/tianlezeng/CarlaAIr-v0.1.7/resolve/main/CarlaAir-v0.1.7.zip
unzip CarlaAir-v0.1.7.zip -d ~/airsim_sim/envs/CarlaAir-v0.1.7
# optional, Microsoft AirSim 1.8.1 worlds:
wget https://github.com/microsoft/AirSim/releases/download/v1.8.1/LandscapeMountains.zip
unzip LandscapeMountains.zip -d ~/airsim_sim/envs/LandscapeMountains
wget https://github.com/microsoft/AirSim/releases/download/v1.8.1/Africa_Savannah.zip
unzip Africa_Savannah.zip -d ~/airsim_sim/envs/Africa_Savannah
```

The launchers then sit where the configs expect them:

| Config | `world.launcher` |
|---|---|
| `carla_sitl.yaml` | `~/airsim_sim/envs/CarlaAir-v0.1.7/CarlaAir-v0.1.7/CarlaAir.sh` |
| `carla_sitl_mountains.yaml` | `~/airsim_sim/envs/LandscapeMountains/LandscapeMountains/LinuxNoEditor/LandscapeMountains/Binaries/Linux/LandscapeMountains` |
| `carla_sitl_savannah.yaml` | `~/airsim_sim/envs/Africa_Savannah/Africa_Savannah/LinuxNoEditor/Africa_001/Binaries/Linux/Africa_001` |

**Vulkan on the NVIDIA GPU.** Unreal renders with Vulkan. On a hybrid-graphics laptop it would otherwise pick the
integrated GPU, so the launch passes the NVIDIA driver file (`world.vulkan_driver`) to it:

```bash
sudo apt install vulkan-tools
ls /usr/share/vulkan/icd.d/nvidia_icd.json     # comes with the NVIDIA driver
vulkaninfo --summary                           # the NVIDIA GPU should be listed
```

**AirSim's Python client.** The D435i node (`carla_d435i`) talks to AirSim over RPC with the `airsim` 1.8.1 client.
That client's own RPC dependency, `msgpack-rpc-python`, doesn't install on Python 3.12, so install `airsim` without
dependencies, and `rpc-msgpack` (a compatible fork) in its place:

```bash
python3 -m venv --system-site-packages ~/airsim_ros_venv
~/airsim_ros_venv/bin/pip install rpc-msgpack
~/airsim_ros_venv/bin/pip install --no-deps airsim==1.8.1
```

The launch puts `~/airsim_ros_venv/lib/python3.12/site-packages` on the node's `PYTHONPATH` (`d435i.airsim_python`);
you never activate this venv.

**AirSim's settings.** Nothing to install. AirSim's vehicle is set by `px4_offboard_tests/config/airsim/px4_blacksheep.json`:
a PX4 multirotor in lockstep on TCP 4560, AirSim's "Blacksheep" frame, and the PX4 parameters AirSim sends at
connect (rotor positions, hover thrust 0.42). On every start the launch adds the two D435i cameras and writes the
result to `~/Documents/AirSim/settings.json`, the only file CarlaAir.sh reads. A different file already there is
kept as `settings.json.bak-<time>`.

Then [run it](#airsim-worlds-carla-air-towns-landscapemountains-africa_savannah).

### 8. The VIO container (`vio_humble_sim`, only for VIO)

The estimators run in Docker with ROS 2 Humble and the GPU; the simulation stays on the host. The image holds only
the dependencies. The workspace (`vio_humble/vio_humble_ws`) is mounted into the container and built there, so its
build stays on the host between containers.

**8.1 Docker, Compose and GPU access** (once per machine). Docker Engine with the Compose plugin, from Docker's apt
repository ([Docker's guide](https://docs.docker.com/engine/install/ubuntu/)):

```bash
sudo apt-get install ca-certificates curl
sudo install -m 0755 -d /etc/apt/keyrings
sudo curl -fsSL https://download.docker.com/linux/ubuntu/gpg -o /etc/apt/keyrings/docker.asc
sudo chmod a+r /etc/apt/keyrings/docker.asc
echo "deb [arch=$(dpkg --print-architecture) signed-by=/etc/apt/keyrings/docker.asc] https://download.docker.com/linux/ubuntu $(. /etc/os-release && echo "$VERSION_CODENAME") stable" \
    | sudo tee /etc/apt/sources.list.d/docker.list > /dev/null
sudo apt-get update
sudo apt-get install docker-ce docker-ce-cli containerd.io docker-buildx-plugin docker-compose-plugin
```

**Docker without sudo.** Every `docker` command in this README runs as your user, so add your user to the `docker`
group ([Docker's post-install guide](https://docs.docker.com/engine/install/linux-postinstall/)). Membership in the
group is as good as root on this machine:

```bash
sudo groupadd -f docker                 # docker-ce normally makes the group; -f: no error if it exists
sudo usermod -aG docker "$(id -un)"
```

The change applies only to new logins: log out and back in (or reboot). `newgrp docker` applies it to the current
shell only. Then check, without sudo:

```bash
groups | grep -w docker                 # docker is in the list
docker run --rm hello-world             # prints "Hello from Docker!"
```

The NVIDIA Container Toolkit gives containers the GPU. The host needs the NVIDIA driver (`nvidia-smi` works)
([NVIDIA's guide](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html)):

```bash
curl -fsSL https://nvidia.github.io/libnvidia-container/gpgkey \
    | sudo gpg --dearmor -o /usr/share/keyrings/nvidia-container-toolkit-keyring.gpg
curl -s -L https://nvidia.github.io/libnvidia-container/stable/deb/nvidia-container-toolkit.list \
    | sed 's#deb https://#deb [signed-by=/usr/share/keyrings/nvidia-container-toolkit-keyring.gpg] https://#g' \
    | sudo tee /etc/apt/sources.list.d/nvidia-container-toolkit.list
sudo apt-get update
sudo apt-get install nvidia-container-toolkit
sudo nvidia-ctk runtime configure --runtime=docker
sudo systemctl restart docker
docker run --rm --runtime=nvidia --gpus all ubuntu nvidia-smi    # prints the GPU table from inside a container
```

**The container's CUDA and the host's.** They don't interfere, in either direction. The container uses only the
host's NVIDIA driver:

- **In the image:** CUDA 12.8 runtime libraries, cuDNN 9 and ONNX Runtime 1.22, in `/usr/local/cuda-12.8` and
  `/opt/onnxruntime`. The image's `PATH` and `LD_LIBRARY_PATH` apply only to processes inside the container. Nothing
  is installed on the host.
- **Host to container:** Docker passes only the variables listed in `docker-compose.yml` (`ROS_DOMAIN_ID`,
  `ROS_LOCALHOST_ONLY`, `DISPLAY`, `QT_X11_NO_MITSHM`, `CUDA_CACHE_*`). A CUDA toolkit on the host, with its `PATH`
  and `LD_LIBRARY_PATH`, never reaches the container. The tested laptop has CUDA 13.2 in `/usr/local/cuda`.
- **Shared:** the NVIDIA driver. The Container Toolkit mounts the host's driver library (`libcuda.so`) into the
  container at start. A driver runs programs built for its own CUDA version or older, so the only requirement is a
  host driver new enough for CUDA 12.8: 570 or later (`nvidia-smi` shows it). The tested laptop has driver 595
  (CUDA 13.2).
- **Changed on the host:** only Docker's `/etc/docker/daemon.json`, where `nvidia-ctk` adds the `nvidia` runtime.
- **GPU compile cache:** the container's cache is in `vio_humble_ws/cuda_cache` (`CUDA_CACHE_PATH`), apart from the
  host's own `~/.nv/ComputeCache`.

So the host's CUDA toolkit can be updated, or several versions kept, without touching the container. Only a driver
older than 570 would break it.

**8.2 Patch the estimators** (host terminal, as your user; once after cloning). OpenVINS, SuperVINS and LET-NET2 are
upstream submodules; this applies `vio_bringup`'s patches to them (the ROS 2 ports, LET-NET2 tracking, timing and
real-time fixes) in the order `setup.yaml` lists, and adds the LET-NET2 ONNX model:

```bash
cd ~/px4_sitl_ws/src/px4_sitl_simulations/vio_humble
python3 setup_workspace.py --config setup.yaml        # --dry-run: only print what it would do
```

Running it again does nothing ("patched already"). After a `git pull` that changes a patch, it says which submodule
to reset, and how.

**8.3 Build the image** (host terminal; once, and again only when the `Dockerfile` changes). It downloads the
Humble base image, CUDA 12.8, cuDNN and ONNX Runtime and compiles Ceres: the image is about 11 GB.

```bash
cd ~/px4_sitl_ws/src/px4_sitl_simulations/vio_humble
docker compose build
docker image ls vio_humble_sim    # the result
```

**8.4 Build the workspace in the container** (once, and again after changing its sources). Start a container from
a host terminal:

```bash
cd ~/px4_sitl_ws/src/px4_sitl_simulations/vio_humble
VIO_DOMAIN_ID=0 docker compose run --rm --name vio_humble_sim vio_humble_sim
```

The prompt changes to `root@<host>:~/vio_humble_ws#`. **Inside the container:**

```bash
colcon build --symlink-install
exit
```

Every new shell in the container sources `install/setup.bash` by itself. The first SuperVINS or LET-VINS start
compiles the GPU kernels (about 40 s); they are cached in `vio_humble_ws/cuda_cache` for later containers.

**8.5 Windows from the container.** The estimators open a live window (tracking image, top view against the ground
truth). The container's root user needs your X server's permission, once per login session (host terminal):

```bash
xhost +SI:localuser:root
```

**About the container:**
- `--rm` removes the container when its first shell exits; the image, the workspace build and `data/` stay.
- `VIO_DOMAIN_ID=0` is the simulation's ROS domain (also the default). Bag replays use their own:
  `VIO_DOMAIN_ID=20 VIO_LOCALHOST_ONLY=1`.
- Files the container writes (`vio_humble_ws/build`, `install`, `log`, `cuda_cache`, and `data/`) belong to root;
  delete them with `sudo`. Git ignores them.
- More shells in the running container: `docker exec -it vio_humble_sim bash` (host terminal).

### Models

| Model | Where it comes from |
|---|---|
| x500 (Gazebo) | PX4-Autopilot's Gazebo models (`firmware/PX4-Autopilot/Tools/simulation/gz`, one of PX4's own submodules) |
| x500 + D435i (Gazebo) | Written by `sitl.launch.py` on every start, from the x500 and `d435i` in `config/sitl.yaml`, to `~/.ros/px4_offboard_tests/x500_d435i.sdf`. PX4-Autopilot isn't modified |
| Orchard world | `px4_offboard_tests/worlds/orchard_px4.sdf` (this repo) + Clearpath's meshes from `ros-jazzy-clearpath-gz` |
| PX4's own worlds (`default`, `forest`, `baylands`, `lawn`, `walls`) | PX4-Autopilot's `Tools/simulation/gz/worlds`. `forest` and `baylands` download from Gazebo Fuel on first use |
| Blacksheep drone (AirSim) | Built into AirSim; picked by `"Model": "Blacksheep"` in the settings profile |
| CARLA towns | Inside the CARLA-Air package. Loadable: Town01–05, Town10HD and their `_Opt` variants (Town06/07 aren't packaged) |

### Paths the configs use

All of these are in `px4_offboard_tests/config/`. `~` is expanded.

| Key | Default | In |
|---|---|---|
| `paths.px4_root` | `~/px4_sitl_ws/src/px4_sitl_simulations/firmware/PX4-Autopilot` (the submodule) | `sitl.yaml`, `carla_sitl*.yaml` |
| `paths.px4_venv` | `~/px4_venv` | same |
| `paths.agent` | `~/px4_sitl_ws/install/microxrcedds_agent/bin/MicroXRCEAgent` (built from the submodule) | same |
| `paths.qgc` | `~/Downloads/QGroundControl-x86_64.AppImage` | same |
| `gazebo.resource_paths` | `[/opt/ros/jazzy/share/clearpath_gz/meshes]` | `sitl.yaml` |
| `world.launcher` | see the table in step 7 | `carla_sitl*.yaml` |
| `world.settings_profile` | `px4_blacksheep.json` (a bare name: `config/airsim/`) | `carla_sitl*.yaml` |
| `world.settings_file` | `~/Documents/AirSim/settings.json` (written by the launch) | `carla_sitl*.yaml` |
| `px4.workdir` | `~/airsim_sim/state/px4` (PX4 parameters and logs in AirSim worlds; created if missing) | `carla_sitl*.yaml` |
| `d435i.airsim_python` | `~/airsim_ros_venv/lib/python3.12/site-packages` | `carla_sitl*.yaml` |
| `record.out_dir` | `~/px4_sitl_ws/src/px4_sitl_simulations/vio_humble/data/sim` (bags for VIO evaluation; `/root/data/sim` in the container) | `record_sitl.yaml` |

With a workspace other than `~/px4_sitl_ws`, change `paths.px4_root` and `paths.agent` in `sitl.yaml` and the three
`carla_sitl*.yaml`.

`gazebo.nvidia_offload` and `world.nvidia_offload` (true) render on the NVIDIA GPU of a hybrid-graphics laptop. On a
desktop with a single NVIDIA GPU they are harmless; without an NVIDIA GPU set them to false.

## Running

Rules for every run:

- **ROS domain.** Everything runs on domain 0: the host's default (`ROS_DOMAIN_ID` unset) and the VIO container's
  `VIO_DOMAIN_ID=0`. Keep the simulation off any domain that other ROS 2 robots on your network use, so its arm and
  Offboard commands reach only the simulated drone.
- **Host terminals.** Each one first runs `source ~/px4_sitl_ws/install/setup.bash`. The VIO terminal is the
  exception: it runs a container.
- **Config names.** `config:=` / `--config` take a bare file name from this package's `config/` folder, or a path.
  Use `*_sitl.yaml` in Gazebo and `*_carla.yaml` in AirSim worlds: the hover thrust differs (x500 0.744, Blacksheep
  0.42), so a Gazebo config makes the drone climb or sink in an AirSim world.
- **PX4 shell and logs.** The docstrings of `sitl.launch.py` and `carla_sitl.launch.py` show how to reach PX4's shell
  (`pxh>` commands) and where the flight logs go.

### Gazebo (orchard)

Four terminals, in this order. T2 (VIO) is optional: leave it out to just fly.

**T1 (host): the simulator.** Gazebo, PX4, the uXRCE-DDS agent, QGroundControl, and the D435i camera bridge.

```bash
source ~/px4_sitl_ws/install/setup.bash
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4    # needed when the VIO container runs too (it runs as root)
ros2 launch px4_offboard_tests sitl.launch.py
```

Wait until QGroundControl says the drone is ready to fly. Check the camera streams (optional, another host terminal):
`ros2 run px4_offboard_tests stereo_imu_check --config sitl.yaml`.

**T2: VIO in the container**, started while the drone is still on the ground: every estimator here initialises from
a still start. On the host:

```bash
xhost +SI:localuser:root                   # once per login session: lets the container open its live window
cd ~/px4_sitl_ws/src/px4_sitl_simulations/vio_humble
VIO_DOMAIN_ID=0 docker compose run --rm --name vio_humble_sim vio_humble_sim
```

**Inside the container** (prompt `root@<host>:~/vio_humble_ws#`):

```bash
L="live:=true gt:=/ground_truth/odom"      # the sim's camera + IMU topics; the ground truth for the live plot and ATE
```

then one estimator, still inside the container:

| Estimator | Command (inside the container) |
|---|---|
| OpenVINS (stereo) | `ros2 launch vio_bringup openvins_realsense.launch.py $L zupt:=start acc_n:=0.00103825 gyr_n:=0.000102721 acc_w:=4.13279e-05 gyr_w:=1.11062e-06` |
| SuperVINS (SuperPoint + LightGlue) | `ros2 launch vio_bringup supervins_realsense.launch.py $L` |
| LET-VINS (LET-NET2 + VINS-Fusion) | `ros2 launch vio_bringup letvins_realsense.launch.py $L with_mono:=false` |
| Plain VINS-Fusion | the LET-VINS line plus `flow_type:=0` |

- The OpenVINS noise is the sim's IMU (`sitl.yaml` `d435i.imu`); the VINS launches keep their default noise.
- Each launch waits for the camera topics and `/tf_static`, then opens a live window: the tracking image and a top
  view against the ground truth.
- **A second estimator on the same flight:** open another shell in the same container from a host terminal,
  `docker exec -it vio_humble_sim bash`, and run another line of the table there (inside the container). Start them a
  few seconds apart: results are named by start time.

**T3 (host): the teleop controller.** It arms, switches to Offboard and takes off to 3 m by itself, then flies
`/cmd_vel` through PX4's rate controller. It keeps within 2.6–4.0 m height and 7 m of the take-off point, and aborts
at 2.3 / 4.5 m or 8 m.

```bash
source ~/px4_sitl_ws/install/setup.bash
ros2 launch px4_offboard_tests rate_teleop.launch.py config:=rate_teleop_sitl.yaml
```

**T4 (host): the keyboard.** Keep this terminal focused. Run only one.

```bash
source ~/px4_sitl_ws/install/setup.bash
ros2 run px4_offboard_tests twist_keys --config rate_teleop_sitl.yaml
```

| Key (numpad, NumLock on or off) | Action |
|---|---|
| 8 / 2 | forward / back |
| 4 / 6 | slide left / right |
| 7 / 9 | turn left / right |
| + / − | up / down |
| 5 | stop (brake and hold) |
| * / / | all speeds faster / slower |
| x | land on the spot and end the session |

For VIO, keep translating: with a 5 cm stereo baseline a long hover or a turn on the spot gives it little to
triangulate.

**To stop:**
1. Press `x` in T4 and wait for the landing.
2. Ctrl+C the estimator in T2 (inside the container). It writes its result files and logs the ATE. Then `exit`, which
   also removes the container (`--rm`).
3. Ctrl+C T4, T3, then T1.

The orchard's rows run along x, 3 m apart, with trees up to 2 m. The gaps between the rows are too narrow to fly
through. The nearest tree is 2.75 m ahead of the spawn point.

**Other worlds:** set `gazebo.world` and `gazebo.world_file` in `config/sitl.yaml`. `world_file: ""` loads a world from PX4's
worlds folder (`default`, `forest`, `baylands`, `lawn`, `walls`). Adjust `rate_teleop_sitl.yaml`'s height limits and
fence to the new world.

### AirSim worlds (CARLA-Air towns, LandscapeMountains, Africa_Savannah)

The same four terminals, with the AirSim configs and IMU noise.

**T1 (host): the simulator.** The world, PX4 (once AirSim answers and the drone has landed from its spawn drop), the
agent, QGroundControl, and the D435i node.

```bash
source ~/px4_sitl_ws/install/setup.bash
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4    # needed when the VIO container runs too
ros2 launch px4_offboard_tests carla_sitl.launch.py                                      # CARLA-Air, Town10HD
ros2 launch px4_offboard_tests carla_sitl.launch.py config:=carla_sitl_mountains.yaml    # or LandscapeMountains
ros2 launch px4_offboard_tests carla_sitl.launch.py config:=carla_sitl_savannah.yaml     # or Africa_Savannah
```

- **First start:** it compiles shaders, which can take minutes (`world.start_timeout_s` is 300 s).
- **CARLA town:** `world.map` in `carla_sitl.yaml` (Town01–05, Town10HD, or an `_Opt` variant).
- **Slower than real time:** lower `world.quality` (Low, Medium, High, Epic). PX4 is in lockstep with AirSim, so a
  slow world only slows the whole simulation down; it doesn't break it.

**T2: VIO in the container**, on the ground before take-off. On the host, as in Gazebo:

```bash
xhost +SI:localuser:root
cd ~/px4_sitl_ws/src/px4_sitl_simulations/vio_humble
VIO_DOMAIN_ID=0 docker compose run --rm --name vio_humble_sim vio_humble_sim
```

**Inside the container:**

```bash
L="live:=true gt:=/ground_truth/odom"
```

then one estimator, with AirSim's IMU noise:

| Estimator | Command (inside the container) |
|---|---|
| OpenVINS (stereo) | `ros2 launch vio_bringup openvins_realsense.launch.py $L zupt:=start acc_n:=0.0056 gyr_n:=0.00048 acc_w:=0.00018 gyr_w:=0.000014` |
| SuperVINS | `ros2 launch vio_bringup supervins_realsense.launch.py $L acc_n:=0.10 gyr_n:=0.0088 acc_w:=0.0033 gyr_w:=0.00026` |
| LET-VINS | `ros2 launch vio_bringup letvins_realsense.launch.py $L with_mono:=false acc_n:=0.10 gyr_n:=0.0088 acc_w:=0.0033 gyr_w:=0.00026` |

The OpenVINS values are Kalibr densities measured on CARLA-Air's IMU; the VINS values are the same noise per sample
(density × √333 Hz).

**T3 and T4 (host):** as in Gazebo, with the `_carla` config. Teleop takes off to 10 m and keeps within 5–40 m height,
aborting at 3 or 45 m. It has no horizontal fence and no obstacle avoidance.

```bash
source ~/px4_sitl_ws/install/setup.bash
ros2 launch px4_offboard_tests rate_teleop.launch.py config:=rate_teleop_carla.yaml     # T3
ros2 run px4_offboard_tests twist_keys --config rate_teleop_carla.yaml                  # T4
```

**To stop:** as in Gazebo (`x` in T4, then the estimator, then T4, T3, T1).

**Never type in the CARLA-Air window:**
- W A S D, Space and Shift wake CARLA-Air's own drone controller, which then fights PX4.
- P turns off collisions, and the drone falls through the ground.

The window keys F, B, / and \ switch the camera view; Tab frees the mouse.

### VIO results and plots

Each live VIO launch writes its files into a folder of its own, `live_<stamp>_<setup>/`, in
`vio_humble/data/live/results/` (`/root/data/live/results` inside the container). `<stamp>` is the launch's start time
(`YYYYMMDD_HHMMSS`), `<setup>` the estimator's setup (e.g. `ov_stereo_klt`). In the folder:

| File | Contents |
|---|---|
| `<estimator>.txt` | the estimate (IMU pose, TUM), e.g. `openvins.txt` |
| `gt.txt` | the ground truth recorded with it, TUM |
| `<estimator>_summary.txt` | the ATE logged at Ctrl+C |
| `view.mp4` | the live window as a video |
| `timing.txt` | the estimator's per-frame timing |
| `ov/` or `vins*.yaml`, `vins_out/` | the estimator's config, written at the start |

To plot the estimate against the ground truth:

Give the script the run's folder: it takes `gt.txt` and every estimator file (`openvins.txt`, `supervins.txt`,
`letvins.txt` …) from it, the same for Gazebo and the AirSim worlds. Run it in the container, where the run folders
are writable: the figure goes into the run's folder as `plot.png`, with the ATE table as `plot.txt`.

```bash
docker exec -it vio_humble_sim bash        # host terminal: a shell in the running container (or start one as in T2)
```

Inside the container:

```bash
P=~/vio_humble_ws/src/vio_bringup/scripts/plot_compare.py
python3 $P --run-dir /root/data/live/results/live_<stamp>_<setup> --dry-run   # check: files, overlap, ATE table
python3 $P --run-dir /root/data/live/results/live_<stamp>_<setup>
```

- **Several estimators on one flight:** give all their folders, `--run-dir <first> <second> …`, in one figure. The
  ground truth is the first folder's `gt.txt`: put first the estimator started first and stopped last.
- **On the host instead:** the run folders are root's there, so give the figure a path of yours:
  `--output ~/vio_plots/<name>.png`.
- **Settings** (alignment, panels, labels and colours per estimator, the output and title templates) are in
  `vio_bringup/config/compare_plot_live.yaml`, shared by both simulators. `--config <yaml>` uses another file.
- The second command also opens the figure in a window; the script ends when you close it.

The runbooks have the details:

- [`px4_offboard_tests/GAZEBO_SIM.md`](px4_offboard_tests/GAZEBO_SIM.md): the orchard, the plot config, and the exact
  evaluation from a recorded bag (`record.launch.py` → `sim_bag_to_gt` → VIO on the bag in the container →
  `sim_vio_compare`).
- [`px4_offboard_tests/CARLA_VIO.md`](px4_offboard_tests/CARLA_VIO.md): CARLA-Air.

### What else to run

Start T1 (a simulator) first in every case. These run in host terminals.

| Task | Gazebo | AirSim worlds |
|---|---|---|
| Hover test: arm, take off, hold, land | `ros2 launch px4_offboard_tests hover_test.launch.py` | same |
| Body-rate hover and step test | `ros2 launch px4_offboard_tests rate_hover_test.launch.py config:=rate_hover_test_sitl.yaml` | `… config:=rate_hover_test_carla.yaml` |
| Manual body rates + thrust | `ros2 launch px4_offboard_tests rate_manual.launch.py config:=rate_manual_sitl.yaml` + `ros2 run px4_offboard_tests rate_keys` | `… config:=rate_manual_carla.yaml` + `ros2 run px4_offboard_tests rate_keys --config rate_manual_carla.yaml` |
| `/cmd_vel` → rates; QGC arms, takes off and lands | `ros2 launch px4_offboard_tests vel_to_rates.launch.py config:=vel_to_rates_sitl.yaml` + `ros2 run px4_offboard_tests twist_keys --config vel_to_rates_sitl.yaml` | `… config:=vel_to_rates_carla.yaml`, twist_keys likewise |
| Position-setpoint teleop (teleop_twist_keyboard) | `ros2 launch px4_offboard_tests teleop.launch.py` | — |
| Waypoints from the command line | `ros2 run px4_offboard_tests hover_and_move -w 2 0 -w 0 0` | — |
| Nav2 goals from RViz (starts its own teleop) | `ros2 launch px4_offboard_tests nav2.launch.py config:=nav2_sitl.yaml` | — |
| Zigzag mission over the orchard rows (Nav2 running) | `ros2 launch px4_offboard_tests mission.launch.py config:=mission_orchard.yaml` | — |
| Record a bag for VIO evaluation | `ros2 launch px4_offboard_tests record.launch.py config:=record_sitl.yaml` | — |
| Check the camera + IMU streams | `ros2 run px4_offboard_tests stereo_imu_check --config sitl.yaml` | `… --config carla_sitl.yaml` |

`hover_test`, `teleop` and `hover_and_move` default to their `_sitl` configs (Gazebo); in an AirSim world give a
config with the right topics and limits. Most launches take `dry_run:=true`, which prints the plan and checks the
config without flying. Each launch file's docstring lists its arguments.

With `vel_to_rates`, `teleop`, Nav2 and the mission you arm, take off and switch to Offboard in QGC. The other
tools do that themselves.

**Without the launches:** `tools/examples/offboard_demo.py` (flies a square) and `tools/examples/keyboard_teleop.py`
(WASD position teleop) are single-file examples for a plain PX4 run (`make px4_sitl gz_x500` in px4shell, in `firmware/PX4-Autopilot`). They need the agent
(`MicroXRCEAgent udp4 -p 8888`) and QGroundControl; their docstrings show how to start them.

## Troubleshooting

| Symptom | Cause / fix |
|---|---|
| colcon: `Duplicate package names not supported` (px4_msgs, microxrcedds_agent, px4_offboard_tests) | Something else in `~/px4_sitl_ws/src` provides the same package. Only this repo belongs there. |
| `package 'px4_msgs' not found`, colcon lists fewer than three packages, or `firmware/PX4-Autopilot` is empty | The repo was cloned without `--recursive`: `git -C ~/px4_sitl_ws/src/px4_sitl_simulations submodule update --init --recursive`, then build again. |
| `PX4 build (build it once in px4shell ...) not found` | Build PX4 once (step 3): `~/px4_sitl_ws/src/px4_sitl_simulations/tools/px4shell.sh`, then `cd ~/px4_sitl_ws/src/px4_sitl_simulations/firmware/PX4-Autopilot && make px4_sitl`. |
| `QGroundControl (paths.qgc) not found` | QGC isn't installed at `paths.qgc`: see [step 5](#5-qgroundcontrol). |
| `PX4 did not arm and switch to Offboard within ...` | PX4 refused to arm: QGC shows why. Usually it wasn't ready yet: wait until QGC says the drone is ready to fly. |
| `... not found` for a path at launch | A path in the config doesn't exist on this machine: see [Paths the configs use](#paths-the-configs-use). |
| `gazebo.resource_paths: no folder ...` | Clearpath's meshes are missing: `sudo apt install ros-jazzy-clearpath-gz`. |
| The AirSim world renders slowly or on the integrated GPU | `world.vulkan_driver` must name the NVIDIA ICD file, with `world.nvidia_offload: true`. |
| `d435i.airsim_python (the airsim 1.8.1 client) not found` | Make `~/airsim_ros_venv` as in step 7. |
| Offboard missing from QGC's mode menu | QGC 5.1 hides it; see step 5.3. |
| Teleop slow or jerky, drone keeps stopping | Two `/cmd_vel` publishers, e.g. two twist_keys. Check: `ros2 topic info -v /cmd_vel`. |
| Keys do nothing | The keyboard terminal isn't focused, or a key went to the simulator's window. |
| `docker`: `permission denied while trying to connect to the Docker daemon socket` | Your user isn't in the `docker` group yet, or this login started before you added it: see "Docker without sudo" in step 8.1, then log out and back in. |
| A VIO container sees no topics | It isn't on domain 0, or T1 lacks `FASTDDS_BUILTIN_TRANSPORTS=UDPv4` (no shared memory between root and your user). |
| "Arming denied: high throttle" in an AirSim world | PX4 is in Manual. The launch switches to Hold 3 s after start-up; if that failed, pick Hold in QGC before arming. |

Design notes, measurements and the history of each tool: `px4_offboard_tests/CLAUDE.md`.
