"""
Laptop SITL in an AirSim world (CARLA-Air, or a Microsoft AirSim 1.8.1 world) instead of Gazebo, in one
launch. PX4, the agent and the ROS 2 topics are the same as with sitl.launch.py, so this package's tools run
unchanged (with a _carla config where the vehicle matters, e.g. the hover thrust).

  world            world.kind carla_air: CARLA-Air (Unreal 4.26 + Microsoft AirSim 1.8.1), world.launcher is
                   CarlaAir.sh, with world.map and world.quality.
                   world.kind airsim: a packaged Microsoft AirSim 1.8.1 world (Unreal 4.27), world.launcher
                   is its Binaries/Linux/<Name> executable (LandscapeMountains, Africa_001 ...).
                   Both have the same AirSim plugin: AirSim's settings come from world.settings_profile, a
                   PX4Multirotor vehicle (AirSim's frame "Model"), lockstep over TCP 4560, and the PX4
                   parameters AirSim sends when PX4 connects
  wait_for_airsim  waits until AirSim's RPC port answers, then world.settle_s more
  px4              PX4 v1.17 SITL, airframe px4.autostart (10016 none_iris: simulator_mavlink connects
                   to AirSim on TCP 4560), parameters and logs in px4.workdir
  px4_mode         puts PX4 in px4.start_mode (Hold) once AirSim has made its connect-time mode change
  px4_params       px4.params once PX4 is up (if any)
  agent            the uXRCE-DDS agent, which puts PX4's topics on ROS 2 (/fmu/...)
  d435i_imu, d435i_cameras
                   (d435i.enabled) a D435i-style stereo camera + IMU for live VIO, started with PX4: the launch
                   adds the two cameras to the vehicle in AirSim's settings, and the carla_d435i node publishes
                   them with the IMU under the Gazebo D435i's topic names (/camera/infra1|2/..., /camera/imu,
                   /tf_static, /ground_truth/odom), stamped on AirSim's clock. See px4_offboard_tests/carla_d435i.py
  qgc              QGroundControl (qgc.start)

    source ~/px4_sitl_ws/install/setup.bash
    ros2 launch px4_offboard_tests carla_sitl.launch.py [config:=carla_sitl.yaml]
    ros2 launch px4_offboard_tests carla_sitl.launch.py config:=carla_sitl_mountains.yaml   # LandscapeMountains
    ros2 launch px4_offboard_tests carla_sitl.launch.py config:=carla_sitl_savannah.yaml    # Africa_Savannah

Then, in a second terminal (same source line), a test, e.g.:
    ros2 launch px4_offboard_tests hover_test.launch.py config:=hover_test_sitl.yaml
    ros2 launch px4_offboard_tests rate_hover_test.launch.py config:=rate_hover_test_carla.yaml
and, with d435i.enabled, the camera streams:
    ros2 run px4_offboard_tests stereo_imu_check --config carla_sitl.yaml

Ctrl+C stops all of it. If the world, PX4 or the agent stops, the rest stops too. Closing QGC
stops nothing, and neither does a d435i node stopping (the drone may be flying: the launch keeps PX4).

Why CARLA-Air starts first: its drone appears about 28 m above the ground and falls. Started
first, PX4 connected at once and its estimator set the local origin during the fall (local z read
+9.1 m on the ground, 2026-11-30). AirSim waits for PX4 on a thread of its own and doesn't pause
the physics before PX4 connects, so the drone lands first and PX4 starts on the ground.

Why px4_mode: at PX4's second heartbeat AirSim sends one MAV_CMD_DO_SET_MODE, PX4's own base mode
plus the HIL flag with no custom mode (MavLinkMultirotorApi::setHILMode, once per connection). Just
after PX4's start that base mode said "manual input", so PX4 went to Manual (2026-11-30, nav_state
0 at 0.8 s). In Manual PX4 arms only with the throttle low, and QGC's virtual joystick holds it at
the centre: "Arming denied: high throttle" when a tool sent Offboard + arm together. Gazebo SITL
starts in Hold, so px4_mode puts PX4 there.

The "MavLinkVehicle: confirmed offboard mode" lines CARLA-Air prints while PX4 is in Offboard are
harmless: AirSim logs PX4's heartbeat and sends nothing because of it.

In the CARLA-Air window never press W A S D Space Shift (nor M): CARLA-Air's own drone controller
wakes up on them and would try to fly PX4 over MAVLink. Fly from QGC and ROS 2 only.

PX4 runs without its pxh> shell (-d). Its commands work from any folder (they find PX4 by its
socket, /tmp/px4-sock-0), e.g.:
    ~/px4_sitl_ws/src/px4_sitl_simulations/firmware/PX4-Autopilot/build/px4_sitl_default/bin/px4-listener hover_thrust_estimate
    ~/px4_sitl_ws/src/px4_sitl_simulations/firmware/PX4-Autopilot/build/px4_sitl_default/bin/px4-param show CA_ROTOR0_PX
Flight logs: <px4.workdir>/log/<date>/

The Config class, agent and QGC come from sitl.launch.py (same keys), loaded from this folder.
This does not build PX4 (the Gazebo build is the same): cd ~/px4_sitl_ws/src/px4_sitl_simulations/firmware/PX4-Autopilot && make px4_sitl
"""

import datetime
import importlib.util
import json
import os
import shutil
import socket

from ament_index_python.packages import get_package_prefix

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction,
                            RegisterEventHandler, Shutdown)
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration

from px4_offboard_tests import carla_d435i

_spec = importlib.util.spec_from_file_location(
    'px4_offboard_tests_sitl_launch', os.path.join(os.path.dirname(os.path.realpath(__file__)), 'sitl.launch.py'))
sitl = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(sitl)

# Waits until AirSim's RPC port takes a connection (exit 1 after $3 s), then $4 s more.
WAIT_FOR_AIRSIM = '''
host=$1; port=$2; timeout=$3; settle=$4
end=$((SECONDS + timeout))
until (exec 3<>"/dev/tcp/$host/$port") 2>/dev/null; do
    [ "$SECONDS" -lt "$end" ] || exit 1
    sleep 1
done
echo "AirSim answers on $host:$port: PX4 starts in $settle s, once the drone has landed"
sleep "$settle"
'''

# Waits until PX4 has finished start-up, then $2 s more (AirSim's one set-mode comes at PX4's second
# heartbeat), then asks commander for mode $3 until vehicle_status shows nav_state $4 (10 tries, 1 s apart).
SET_START_MODE = r'''
bin=$1; delay=$2; mode=$3; want=$4
for _ in $(seq 240); do
    sleep 0.25
    "$bin/px4-uxrce_dds_client" status 2>/dev/null | grep -q Running && break
done
sleep "$delay"
for _ in $(seq 10); do
    "$bin/px4-commander" mode "$mode" >/dev/null 2>&1
    sleep 1
    now=$("$bin/px4-listener" vehicle_status -n 1 2>/dev/null | sed -n 's/^ *nav_state: *\([0-9]*\).*/\1/p' | head -n 1)
    if [ "$now" = "$want" ]; then
        echo "PX4 is in $mode (nav_state $want)"
        exit 0
    fi
done
echo "PX4 did not switch to $mode (nav_state ${now:-unknown}): set Hold in QGC before arming"
exit 1
'''

# px4.start_mode -> the nav_state that shows it (vehicle_status.msg)
START_MODES = {'auto:loiter': 4, 'posctl': 2}

# AirSim spawns every camera listed under a vehicle at its own pose; a missing pose becomes NaN and
# crashes Unreal.
CAMERA_POSE = ('X', 'Y', 'Z', 'Pitch', 'Roll', 'Yaw')

KEYS_HINT = {
    'carla_air': ('CARLA-Air window: never press W A S D Space Shift (nor M). They wake CARLA-Air\'s own drone '
                  'controller, which would try to fly PX4 over MAVLink. F B / \\ switch views, Tab frees the mouse.'),
    'airsim': ('AirSim window: fly from QGC / ROS 2 only. F B / \\ switch views; never Backspace (it resets the '
               'vehicle under PX4).'),
}
WORLD_KINDS = tuple(KEYS_HINT)


def port_answers(host, port):
    try:
        with socket.create_connection((host, port), timeout=0.5):
            return True
    except OSError:
        return False


def settings_profile_path(cfg):
    """world.settings_profile: a bare file name = this package's config/airsim/ folder, anything else = a path."""
    path = os.path.expanduser(str(cfg.get('world.settings_profile')))
    if os.sep not in path:
        path = os.path.join(sitl.CONFIG_DIR, 'airsim', path)
    return os.path.abspath(path)


def airsim_settings(cfg, api_port, extra_cameras):
    """world.settings_profile with ApiServerPort set, checked for a PX4 vehicle on TCP
    4560 + instance 0, with extra_cameras (d435i) added to the vehicle's "Cameras".
    Returns (settings text, one line about the vehicle, the vehicle's name)."""
    profile = settings_profile_path(cfg)
    sitl.require(profile, 'world.settings_profile')
    with open(profile, encoding='utf-8') as f:
        settings = json.load(f)
    vehicles = settings.get('Vehicles', {})
    px4 = {name: v for name, v in vehicles.items() if str(v.get('VehicleType', '')).lower() == 'px4multirotor'}
    if len(vehicles) != 1 or len(px4) != 1:
        raise RuntimeError(f'{profile}: needs exactly one vehicle, with "VehicleType": "PX4Multirotor"')
    name, vehicle = next(iter(px4.items()))
    if vehicle.get('UseTcp') is not True or vehicle.get('TcpPort') != 4560 or vehicle.get('UseSerial') is not False:
        raise RuntimeError(f'{profile}: Vehicles.{name} needs "UseSerial": false, "UseTcp": true, "TcpPort": 4560 '
                           f'(PX4 instance 0 connects to 4560)')
    if vehicle.get('LockStep') is not True or settings.get('ClockType') != 'SteppableClock':
        raise RuntimeError(f'{profile}: needs "LockStep": true in Vehicles.{name} and "ClockType": "SteppableClock", '
                           f'so AirSim steps with PX4')
    bad = [f'Vehicles.{name}.Cameras.{c} lacks {", ".join(k for k in CAMERA_POSE if k not in cam)}'
           for c, cam in vehicle.get('Cameras', {}).items() if any(k not in cam for k in CAMERA_POSE)]
    if bad:
        raise RuntimeError(f'{profile}: give each camera X Y Z Pitch Roll Yaw: ' + '; '.join(bad))
    clash = sorted(set(extra_cameras) & set(vehicle.get('Cameras', {})))
    if clash:
        raise RuntimeError(f'{profile}: Vehicles.{name}.Cameras already has {", ".join(clash)}, which d435i adds: '
                           f'rename them in d435i.cameras.airsim_names or in the profile')
    if extra_cameras:
        vehicle.setdefault('Cameras', {}).update(extra_cameras)
    settings['ApiServerPort'] = api_port
    params = vehicle.get('Parameters', {})
    about = (f'AirSim vehicle "{name}": PX4Multirotor, frame {vehicle.get("Model", "Generic")}, lockstep on TCP '
             f'4560; PX4 parameters AirSim sends on connect: '
             + (', '.join(f'{k} {v}' for k, v in params.items()) or 'none'))
    return json.dumps(settings, indent=2), about, name


def install_settings(cfg, text):
    """Writes the settings to world.settings_file (CarlaAir.sh reads only that file; airsim worlds get -settings=). A different
    file there is kept as <file>.bak-<time>. Returns a line about it."""
    dest = cfg.path_of('world.settings_file')
    if os.path.isfile(dest):
        with open(dest, encoding='utf-8') as f:
            if f.read() == text:
                return f'AirSim settings unchanged: {dest}'
        backup = f'{dest}.bak-{datetime.datetime.now():%Y%m%d-%H%M%S}'
        shutil.move(dest, backup)
        note = f' (the previous file is now {backup})'
    else:
        note = ''
    os.makedirs(os.path.dirname(dest), exist_ok=True)
    with open(dest, 'w', encoding='utf-8') as f:
        f.write(text)
    return f'AirSim settings written to {dest}{note}'


def base_env():
    """A ROS-free environment for CARLA-Air and PX4."""
    env = {key: os.environ[key] for key in
           ('HOME', 'USER', 'DISPLAY', 'WAYLAND_DISPLAY', 'XAUTHORITY', 'XDG_RUNTIME_DIR',
            'DBUS_SESSION_BUS_ADDRESS') if key in os.environ}
    env.update({'LANG': os.environ.get('LANG', 'C.UTF-8'),
                'TERM': os.environ.get('TERM', 'xterm-256color'),
                'PATH': '/usr/local/bin:/usr/bin:/bin'})
    return env


def world_kind(cfg):
    kind = str(cfg.get('world.kind'))
    if kind not in WORLD_KINDS:
        raise RuntimeError(f'{cfg.path}: "world.kind" must be one of {", ".join(WORLD_KINDS)}, got {kind!r}')
    return kind


def world_process(cfg, env, kind):
    """The simulator: CarlaAir.sh (carla_air) or a packaged Microsoft AirSim world's executable (airsim)."""
    launcher = cfg.path_of('world.launcher')
    sitl.require(launcher, 'world.launcher')
    width, height = (int(v) for v in cfg.numbers('world.res', 2))
    if kind == 'carla_air':
        quality = str(cfg.get('world.quality'))
        if quality not in ('Low', 'Medium', 'High', 'Epic'):
            raise RuntimeError(f'{cfg.path}: "world.quality" must be Low, Medium, High or Epic, got {quality!r}')
        # --fg: CarlaAir.sh execs the Unreal binary, so Ctrl+C and launch's signals reach it.
        cmd = [launcher, str(cfg.get('world.map')), '--fg', '--res', f'{width}x{height}', '--quality', quality]
    else:
        # The executable itself, not the world's .sh (which runs it without exec, so launch's signals would stop
        # only the shell). Its first argument is the project name, as the .sh passes it.
        cmd = [launcher, os.path.basename(launcher), f'-settings={cfg.path_of("world.settings_file")}', '-windowed',
               f'-ResX={width}', f'-ResY={height}']
    carla_env = dict(env)
    if cfg.flag('world.nvidia_offload'):
        # CarlaAir.sh offers Vulkan every installed driver, and Unreal 4.26 took the Intel iGPU;
        # VK_DRIVER_FILES wins over that (checked 2026-11-03).
        driver = cfg.path_of('world.vulkan_driver')
        sitl.require(driver, 'world.vulkan_driver')
        carla_env.update({'__NV_PRIME_RENDER_OFFLOAD': '1', '__VK_LAYER_NV_optimus': 'NVIDIA_only',
                          '__GLX_VENDOR_LIBRARY_NAME': 'nvidia', 'VK_DRIVER_FILES': driver})
    return ExecuteProcess(
        name='world', env=carla_env, output='screen', emulate_tty=True,
        sigterm_timeout=str(int(cfg.number('world.close_timeout_s', positive=True))),
        cmd=cmd, on_exit=Shutdown(reason='the world (simulator) closed'))


def px4(cfg, env, build, api_host, api_port, with_px4):
    """Waits for AirSim, then PX4 SITL, the step that sets px4.params, and with_px4 (the d435i nodes)."""
    bin_dir = os.path.join(build, 'bin')
    etc = os.path.join(build, 'etc')
    autostart = int(cfg.number('px4.autostart', positive=True))
    airframes = os.path.join(etc, 'init.d-posix', 'airframes')
    sitl.require(airframes, 'PX4 SITL airframes folder')
    if not any(n.split('_', 1)[0] == str(autostart) for n in os.listdir(airframes)):
        raise RuntimeError(f'px4.autostart {autostart}: no such airframe in {airframes}')
    workdir = cfg.path_of('px4.workdir')
    os.makedirs(workdir, exist_ok=True)
    params = cfg.get('px4.params')
    if not isinstance(params, dict):
        raise RuntimeError(f'{cfg.path}: "px4.params" must be a map (use {{}} for none)')

    venv = cfg.path_of('paths.px4_venv')
    sitl.require(os.path.join(venv, 'bin', 'activate'), 'paths.px4_venv')
    px4_env = dict(env)
    px4_env.update({'PATH': f'{venv}/bin:{env["PATH"]}', 'VIRTUAL_ENV': venv,
                    'PX4_SYS_AUTOSTART': str(autostart),
                    'PX4_UXRCE_DDS_PORT': str(int(cfg.get('px4.agent_port')))})
    # PX4 sets UXRCE_DDS_DOM_ID from ROS_DOMAIN_ID, so PX4 joins the domain of this shell.
    if os.environ.get('ROS_DOMAIN_ID'):
        px4_env['ROS_DOMAIN_ID'] = os.environ['ROS_DOMAIN_ID']

    timeout_s = cfg.number('world.start_timeout_s', positive=True)
    settle_s = cfg.number('world.settle_s', minimum=0)
    wait = ExecuteProcess(
        name='wait_for_airsim', output='screen',
        cmd=['bash', '-c', WAIT_FOR_AIRSIM, '_', api_host, str(api_port), str(int(timeout_s)), str(settle_s)])
    px4_process = ExecuteProcess(
        name='px4', cwd=workdir, env=px4_env, output='screen', emulate_tty=True, sigterm_timeout='10',
        cmd=[os.path.join(bin_dir, 'px4'), '-d', '-w', workdir, etc],
        on_exit=Shutdown(reason='PX4 stopped'))
    start_mode = str(cfg.get('px4.start_mode'))
    if start_mode not in START_MODES:
        raise RuntimeError(f'{cfg.path}: "px4.start_mode" must be one of {", ".join(START_MODES)}, got {start_mode!r}')
    mode_delay_s = cfg.number('px4.start_mode_delay_s', minimum=0)
    started = [LogInfo(msg=f'Starting PX4 (airframe {autostart}) in {workdir}; it connects to AirSim on TCP 4560'),
               px4_process,
               ExecuteProcess(
                   name='px4_mode', env=px4_env, output='screen',
                   cmd=['bash', '-c', SET_START_MODE, '_', bin_dir, str(mode_delay_s), start_mode,
                        str(START_MODES[start_mode])])]
    if params:
        started.append(ExecuteProcess(
            name='px4_params', env=px4_env, output='screen',
            cmd=['bash', '-c', sitl.SET_PARAMS, '_', bin_dir] + [f'{k}={v}' for k, v in params.items()]))
    started += with_px4

    def after_wait(event, context):
        if context.is_shutdown:  # Ctrl+C while waiting
            return None
        if event.returncode != 0:
            return [LogInfo(msg=f'AirSim did not answer on {api_host}:{api_port} within {timeout_s:.0f} s. '
                                f'Not starting PX4.'),
                    Shutdown(reason='no AirSim for PX4')]
        return started

    return [wait, RegisterEventHandler(OnProcessExit(target_action=wait, on_exit=after_wait))]


def d435i_config(cfg):
    """carla_d435i's view of the config (None with d435i.enabled false)."""
    if not cfg.flag('d435i.enabled'):
        return None
    try:
        return carla_d435i.Config(cfg.path)
    except SystemExit as exc:  # carla_d435i's missing-key message
        raise RuntimeError(str(exc))


def d435i_nodes(cfg, vehicle):
    """The carla_d435i parts as processes, with the AirSim 1.8.1 client (d435i.airsim_python) on PYTHONPATH.
    They connect to AirSim themselves. Neither ends the launch when it stops: PX4 may be flying."""
    airsim_python = cfg.path_of('d435i.airsim_python')
    sitl.require(os.path.join(airsim_python, 'airsim', 'client.py'), 'd435i.airsim_python (the airsim 1.8.1 client)')
    exe = os.path.join(get_package_prefix('px4_offboard_tests'), 'lib', 'px4_offboard_tests', 'carla_d435i')
    sitl.require(exe, 'carla_d435i (rebuild: colcon build --symlink-install --packages-select px4_offboard_tests)')
    pythonpath = ':'.join(p for p in (airsim_python, os.environ.get('PYTHONPATH', '')) if p)
    return [ExecuteProcess(
        name=f'd435i_{part}', output='screen', emulate_tty=True, sigterm_timeout='5',
        cmd=[exe, '--config', cfg.path, '--part', part, '--vehicle', vehicle],
        additional_env={'PYTHONPATH': pythonpath, 'PYTHONNOUSERSITE': '1', 'PYTHONUNBUFFERED': '1'})
        for part in carla_d435i.PARTS]


def setup(context):
    cfg = sitl.Config(sitl.resolve_config(LaunchConfiguration('config').perform(context)))

    root = cfg.path_of('paths.px4_root')
    build = os.path.join(root, 'build', 'px4_sitl_default')
    sitl.require(os.path.join(build, 'bin', 'px4'), f'PX4 build (build it once: cd {root} && make px4_sitl)')

    kind = world_kind(cfg)
    api_host = str(cfg.get('world.api_host'))
    api_port = int(cfg.number('world.api_port', positive=True))
    if port_answers(api_host, api_port):
        raise RuntimeError(f'something already answers on {api_host}:{api_port} (a simulator still running?): '
                           f'close it first. CarlaAir.sh would kill it, and PX4 could connect to the old one.')
    d435i = d435i_config(cfg)
    text, about, vehicle = airsim_settings(cfg, api_port, carla_d435i.airsim_cameras(d435i) if d435i else {})
    installed = install_settings(cfg, text)

    env = base_env()
    name = f'CARLA-Air {cfg.get("world.map")}' if kind == 'carla_air' else os.path.basename(cfg.path_of('world.launcher'))
    info = [LogInfo(msg=f'World: {name}, settings profile {settings_profile_path(cfg)}'),
            LogInfo(msg=about), LogInfo(msg=installed), LogInfo(msg=KEYS_HINT[kind])]
    if d435i:
        info += [LogInfo(msg='d435i: ' + line.strip()) for line in carla_d435i.plan(d435i).splitlines()[1:]]
    return (info
            + [world_process(cfg, env, kind)]
            + px4(cfg, env, build, api_host, api_port, d435i_nodes(cfg, vehicle) if d435i else [])
            + [sitl.agent(cfg)]
            + sitl.qgc(cfg, env))


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value='carla_sitl.yaml',
                              description='carla_sitl.yaml: a file name in the package config folder, or a path'),
        OpaqueFunction(function=setup),
    ])
