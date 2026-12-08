"""
Laptop SITL for the px4_offboard_tests nodes, in one launch:

  gz_server   Gazebo with the world from the config: one of PX4's (gazebo.world), or a world
              file (gazebo.world_file, e.g. this package's worlds/orchard_px4.sdf)
  gz_gui      the Gazebo window (gazebo.gui)
  spawn_d435i (d435i.enabled) spawns px4.model + a D435i-style camera as one Gazebo model
  px4         PX4 v1.17 SITL. Started once the world runs; it spawns px4.model itself, or
              attaches to the d435i model
  px4_params  sets px4.params once PX4 is up
  agent       the uXRCE-DDS agent, which puts PX4's topics on ROS 2 (/fmu/...)
  d435i_bridge, d435i_state_publisher
              (d435i.enabled) infra1 / infra2 / IMU on ROS 2, and the camera's TF frames
  qgc         QGroundControl (qgc.start)

    source ~/px4_sitl_ws/install/setup.bash
    ros2 launch px4_offboard_tests sitl.launch.py [config:=sitl.yaml]

Then, in a second terminal (same source line), the test:
    ros2 launch px4_offboard_tests hover_test.launch.py config:=hover_test_sitl.yaml
and, with the camera, its check:
    ros2 run px4_offboard_tests stereo_imu_check --config sitl.yaml

Ctrl+C stops all of it. If Gazebo, its window, PX4, the agent or a camera node stops, the
rest stops too. Closing QGC stops nothing.

config: a file name is looked up in this package's config folder; a path is used as given.

This does not build PX4. Build it once in px4shell: cd ~/px4_sitl_ws/src/px4_sitl_simulations/firmware/PX4-Autopilot && make px4_sitl

Gazebo and PX4 run in a ROS-free environment, as with px4shell + make px4_sitl gz_<model>.
Gazebo is started here, not by PX4, so that Ctrl+C stops it: PX4 starts its own Gazebo in
the background, which would keep running after the launch ends. The server and the window
are separate processes, as PX4 starts them.

The D435i camera (d435i section):
- The model is written to ~/.ros/px4_offboard_tests/<d435i.model_name>.sdf on every launch:
  model://<px4.model> merged with a camera link on base_link. PX4-Autopilot isn't changed.
  PX4 keeps the px4.model airframe and attaches to it with PX4_GZ_MODEL_NAME.
- infra1 (left) and infra2 (d435i.infra.baseline_m to its right) are greyscale cameras with the
  same rate, so they render at the same simulation steps: equal stamps, like the D435i's
  hardware-synced IR pair. The IMU sits on the same link, in the optical axes, as
  realsense-ros publishes it (camera_imu_optical_frame).
- IMU sync: all three stamp with Gazebo's simulation time. The launch refuses rates where an
  IMU period isn't a whole number of physics steps, or a frame period isn't a whole number of
  IMU periods. With the IMU at the physics rate, every frame has an IMU sample at its stamp.
- Topic names are your RealSense bags' (/camera/infra1/image_rect_raw, /camera/imu, ...) and the
  TF frames realsense-ros's (camera_*_optical_frame), so vio_humble's launches read a sim bag as
  a RealSense one. infra2's camera_info carries the baseline in P (Tx = -fx * baseline).
- Ground truth: Gazebo's OdometryPublisher in the model, the model frame's pose at every physics
  step, on d435i.ros.ground_truth. base_link -> d435i.ground_truth.model_frame is on /tf_static
  (sdformat resolves where base_link is in the model). Its gz topics avoid
  /model/<name>/odometry_with_covariance, which PX4's gz_bridge would feed to the EKF.

A world for PX4 needs PX4's Gazebo systems. Worlds without any <plugin> get them from PX4's
server.config; a world that names its own plugins must list them all (see orchard_px4.sdf).

PX4 runs without its pxh> shell (-d), because launch doesn't pass keyboard input on.
PX4 commands still work from its rootfs folder, for example:
    cd ~/px4_sitl_ws/src/px4_sitl_simulations/firmware/PX4-Autopilot/build/px4_sitl_default/rootfs
    ../bin/px4-commander status
    ../bin/px4-param show NAV_DLL_ACT
    ../bin/px4-listener vehicle_status
Flight logs: ~/px4_sitl_ws/src/px4_sitl_simulations/firmware/PX4-Autopilot/build/px4_sitl_default/rootfs/log/<date>/
"""

import math
import os
import re

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction,
                            RegisterEventHandler, Shutdown)
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PACKAGE = 'px4_offboard_tests'
CONFIG_DIR = os.path.join(get_package_share_directory(PACKAGE), 'config')
WORLDS_DIR = os.path.join(get_package_share_directory(PACKAGE), 'worlds')
GENERATED_DIR = os.path.join(os.path.expanduser('~'), '.ros', PACKAGE)

# Waits until `gz topic -l` lists the world's clock, or exits 1 after $1 seconds.
WAIT_FOR_WORLD = '''
end=$((SECONDS + $1))
while [ "$SECONDS" -lt "$end" ]; do
    gz topic -l 2>/dev/null | grep -qx "/world/$2/clock" && exit 0
    sleep 0.5
done
exit 1
'''

# Spawns model file $3 as model $2 in world $1, then waits up to $4 s for its base_link IMU
# topic (the one PX4's gz_bridge reads) to exist.
SPAWN_MODEL = r'''
world=$1; name=$2; file=$3; wait_s=$4
reply=$(gz service -s "/world/$world/create" --reqtype gz.msgs.EntityFactory \
    --reptype gz.msgs.Boolean --timeout 10000 \
    --req "sdf_filename: \"$file\", name: \"$name\", allow_renaming: false" 2>&1)
if ! printf '%s\n' "$reply" | grep -q 'data: true'; then
    echo "Spawning $name from $file failed: $reply"
    exit 1
fi
imu="/world/$world/model/$name/link/base_link/sensor/imu_sensor/imu"
end=$((SECONDS + wait_s))
while [ "$SECONDS" -lt "$end" ]; do
    gz topic -l 2>/dev/null | grep -qx "$imu" && exit 0
    sleep 0.25
done
echo "Spawned $name, but $imu did not appear within $wait_s s"
exit 1
'''

# Waits until PX4 has finished start-up (uxrce_dds_client starts after the airframe file and
# the saved parameters), then sets each NAME=VALUE.
SET_PARAMS = '''
bin=$1; shift
for _ in $(seq 240); do
    sleep 0.25
    "$bin/px4-uxrce_dds_client" status 2>/dev/null | grep -q Running && break
done
echo "Setting px4.params: $*"
for p in "$@"; do "$bin/px4-param" set "${p%%=*}" "${p#*=}"; done
'''

# The D435 case, for the model's look and mass. camera_link is infra1's optical centre at the
# front glass, as in realsense-ros; the case centre is behind it and towards infra2.
D435_CASE_SIZE_M = (0.025, 0.090, 0.025)
D435_CASE_CENTRE_M = (-0.0125, -0.0175, 0.0)
D435_MASS_KG = 0.072
# From a camera frame (x forward, y left, z up) to its optical frame (x right, y down,
# z forward), as roll pitch yaw, the rotation realsense2_description uses.
OPTICAL_RPY = (-math.pi / 2, 0.0, -math.pi / 2)


class Config:
    """sitl.yaml. Every key is required; a missing key stops the launch with its name."""

    def __init__(self, path):
        self.path = path
        try:
            with open(path, encoding='utf-8') as f:
                self.raw = yaml.safe_load(f) or {}
        except OSError as exc:
            raise RuntimeError(f'Cannot read config {path}: {exc}')

    def get(self, dotted):
        node = self.raw
        for key in dotted.split('.'):
            if not isinstance(node, dict) or key not in node:
                raise RuntimeError(f'{self.path}: missing key "{dotted}"')
            node = node[key]
        return node

    def path_of(self, dotted):
        return os.path.abspath(os.path.expanduser(str(self.get(dotted))))

    def flag(self, dotted):
        value = self.get(dotted)
        if not isinstance(value, bool):
            raise RuntimeError(f'{self.path}: "{dotted}" must be true or false, got {value!r}')
        return value

    def number(self, dotted, minimum=None, positive=False):
        value = self.get(dotted)
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise RuntimeError(f'{self.path}: "{dotted}" must be a number, got {value!r}')
        if positive and not value > 0:
            raise RuntimeError(f'{self.path}: "{dotted}" must be above 0, got {value!r}')
        if minimum is not None and value < minimum:
            raise RuntimeError(f'{self.path}: "{dotted}" must be at least {minimum}, got {value!r}')
        return float(value)

    def numbers(self, dotted, count):
        value = self.get(dotted)
        if (not isinstance(value, list) or len(value) != count
                or any(isinstance(v, bool) or not isinstance(v, (int, float)) for v in value)):
            raise RuntimeError(f'{self.path}: "{dotted}" must be a list of {count} numbers, '
                               f'got {value!r}')
        return [float(v) for v in value]

    def name(self, dotted):
        value = str(self.get(dotted))
        if not re.fullmatch(r'[A-Za-z][A-Za-z0-9_]*', value):
            raise RuntimeError(f'{self.path}: "{dotted}" must be letters, digits and _, got {value!r}')
        return value


def resolve_config(value):
    path = os.path.expanduser(value)
    if os.sep not in path:
        path = os.path.join(CONFIG_DIR, path)
    if not os.path.isfile(path):
        raise RuntimeError(f'config not found: {path}')
    return os.path.abspath(path)


def require(path, what):
    if not os.path.exists(path):
        raise RuntimeError(f'{what} not found: {path}')


def world_path(cfg, root, world):
    """gazebo.world_file: "" = PX4's worlds folder, a bare file name = this package's worlds/
    folder, anything else = a path."""
    value = str(cfg.get('gazebo.world_file'))
    if not value:
        path = os.path.join(root, 'Tools', 'simulation', 'gz', 'worlds', f'{world}.sdf')
        require(path, 'gazebo.world (in PX4\'s worlds folder; or set gazebo.world_file)')
    else:
        path = os.path.expanduser(value)
        if os.sep not in path:
            path = os.path.join(WORLDS_DIR, path)
        require(path, 'gazebo.world_file')
    return os.path.abspath(path)


def resource_paths(cfg):
    """gazebo.resource_paths: folders for the world's model:// URIs, checked to exist."""
    value = cfg.get('gazebo.resource_paths')
    if not isinstance(value, list):
        raise RuntimeError(f'{cfg.path}: "gazebo.resource_paths" must be a list (use [] for none)')
    paths = [os.path.abspath(os.path.expanduser(str(p))) for p in value]
    for p in paths:
        if not os.path.isdir(p):
            raise RuntimeError(f'{cfg.path}: gazebo.resource_paths: no folder {p}')
    return paths


def whole(value, what):
    """value as an int if it is a whole number (to 1e-6), else an error naming what."""
    n = round(value)
    if n < 1 or abs(value - n) > 1e-6:
        raise RuntimeError(what)
    return n


def fmt(values):
    return ' '.join(f'{v:.9g}' for v in values)


def rpy_matrix(rpy):
    """Rotation matrix of fixed-axis roll, pitch, yaw (SDF and URDF): Rz(yaw) Ry(pitch) Rx(roll)."""
    r, p, y = rpy
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr]]


def matrix_rpy(R):
    """Inverse of rpy_matrix (pitch within +-90 deg)."""
    pitch = math.asin(max(-1.0, min(1.0, -R[2][0])))
    return (math.atan2(R[2][1], R[2][2]), pitch, math.atan2(R[1][0], R[0][0]))


def inverse_pose(xyz, rpy):
    """(xyz, rpy) of the inverse transform."""
    R = rpy_matrix(rpy)
    Rt = [[R[j][i] for j in range(3)] for i in range(3)]
    t = [-sum(Rt[i][j] * xyz[j] for j in range(3)) for i in range(3)]
    return tuple(t), matrix_rpy(Rt)


class D435i:
    """The d435i section: a D435i-style infra1 / infra2 / IMU camera on the drone's front."""

    def __init__(self, cfg, world, step_s):
        self.world = world
        self.name = cfg.name('d435i.model_name')
        self.base_model = str(cfg.get('px4.model'))
        self.mount_xyz = cfg.numbers('d435i.mount_xyz_m', 3)
        self.mount_rpy = cfg.numbers('d435i.mount_rpy_rad', 3)

        self.width = int(cfg.number('d435i.infra.width', minimum=1))
        self.height = int(cfg.number('d435i.infra.height', minimum=1))
        self.hfov = math.radians(cfg.number('d435i.infra.hfov_deg', positive=True))
        if self.hfov >= math.pi:
            raise RuntimeError(f'{cfg.path}: "d435i.infra.hfov_deg" must be below 180')
        self.cam_rate = cfg.number('d435i.infra.rate_hz', positive=True)
        self.baseline = cfg.number('d435i.infra.baseline_m', positive=True)
        self.clip = cfg.numbers('d435i.infra.clip_m', 2)
        if not 0 < self.clip[0] < self.clip[1]:
            raise RuntimeError(f'{cfg.path}: "d435i.infra.clip_m" must be [near, far] with 0 < near < far')
        self.pixel_noise = cfg.number('d435i.infra.noise_stddev', minimum=0)

        self.imu_rate = cfg.number('d435i.imu.rate_hz', positive=True)
        self.imu_xyz = cfg.numbers('d435i.imu.offset_xyz_m', 3)
        root_rate = math.sqrt(self.imu_rate)
        self.accel_stddev = cfg.number('d435i.imu.accel_noise_density', minimum=0) * root_rate
        self.gyro_stddev = cfg.number('d435i.imu.gyro_noise_density', minimum=0) * root_rate
        self.accel_bias = cfg.number('d435i.imu.accel_bias_stddev', minimum=0)
        self.gyro_bias = cfg.number('d435i.imu.gyro_bias_stddev', minimum=0)

        self.parent_frame = str(cfg.get('d435i.frames.parent'))
        prefix = cfg.name('d435i.frames.prefix')
        self.frame = {k: f'{prefix}_{k}' for k in (
            'link', 'depth_frame', 'depth_optical_frame', 'infra1_frame', 'infra1_optical_frame',
            'infra2_frame', 'infra2_optical_frame', 'gyro_frame', 'imu_optical_frame')}
        self.ros = {k: str(cfg.get(f'd435i.ros.{k}')) for k in (
            'infra1_image', 'infra1_info', 'infra2_image', 'infra2_info', 'imu', 'ground_truth')}
        self.bridge_clock = cfg.flag('d435i.ros.clock')
        self.gt_rate = cfg.number('d435i.ground_truth.rate_hz', positive=True)
        self.gt_world_frame = cfg.name('d435i.ground_truth.world_frame')
        self.gt_model_frame = cfg.name('d435i.ground_truth.model_frame')
        self.base_in_model = None   # base_link's pose in the model frame, from resolve_base()
        # Not /model/<name>/odometry_with_covariance: PX4's gz_bridge reads that topic as external
        # vision (x500_vision), so ground truth there would go into PX4's EKF.
        self.gz = {
            'infra1_image': f'/{self.name}/infra1/image',
            'infra1_info': f'/{self.name}/infra1/camera_info',
            'infra2_image': f'/{self.name}/infra2/image',
            'infra2_info': f'/{self.name}/infra2/camera_info',
            'imu': f'/{self.name}/imu',
            'ground_truth': f'/{self.name}/ground_truth/odometry',
            'ground_truth_cov': f'/{self.name}/ground_truth/odometry_with_covariance',
            'ground_truth_tf': f'/{self.name}/ground_truth/tf',
        }
        self.spawn_wait_s = cfg.number('d435i.spawn_wait_s', positive=True)

        # Sync: each sensor updates on the physics step its period falls on, so periods that
        # are whole numbers of steps (IMU) and of IMU periods (cameras) keep the stamps aligned.
        self.steps_per_imu = whole(
            (1.0 / self.imu_rate) / step_s,
            f'{cfg.path}: d435i.imu.rate_hz {self.imu_rate:g} Hz: its period must be a whole '
            f'number of physics steps ({step_s * 1000:g} ms in world "{world}"), for example '
            f'{1 / step_s:g} or {0.5 / step_s:g} Hz')
        valid = ', '.join(f'{self.imu_rate / k:g}' for k in range(5, 13))
        self.imu_per_frame = whole(
            self.imu_rate / self.cam_rate,
            f'{cfg.path}: d435i.infra.rate_hz {self.cam_rate:g} Hz must divide the IMU rate '
            f'({self.imu_rate:g} Hz) by a whole number, so each frame lands on an IMU sample: '
            f'for example {valid} Hz')

    # --- Gazebo model ---------------------------------------------------------------------

    def intrinsics(self):
        """(fx, fy, cx, cy) of the pinhole the horizontal FOV gives, as Gazebo renders it."""
        fx = (self.width / 2) / math.tan(self.hfov / 2)
        return fx, fx, self.width / 2, self.height / 2

    def _camera(self, cam, xyz):
        noise = (f'<noise><type>gaussian</type><mean>0</mean>'
                 f'<stddev>{self.pixel_noise:.6g}</stddev></noise>' if self.pixel_noise > 0 else '')
        fx, fy, cx, cy = self.intrinsics()
        # camera_info's P: infra2's Tx = -fx * baseline, as realsense-ros publishes it (vio_humble's
        # config writers check the baseline against /tf_static).
        tx = -fx * self.baseline if cam == 'infra2' else 0.0
        lens = (f'<lens><intrinsics><fx>{fx:.6f}</fx><fy>{fy:.6f}</fy><cx>{cx:.6g}</cx>'
                f'<cy>{cy:.6g}</cy><s>0</s></intrinsics>'
                f'<projection><p_fx>{fx:.6f}</p_fx><p_fy>{fy:.6f}</p_fy><p_cx>{cx:.6g}</p_cx>'
                f'<p_cy>{cy:.6g}</p_cy><tx>{tx:.6f}</tx><ty>0</ty></projection></lens>')
        return f'''
      <sensor name="{cam}" type="camera">
        <pose>{fmt(xyz)} 0 0 0</pose>
        <always_on>1</always_on>
        <update_rate>{self.cam_rate:.6g}</update_rate>
        <visualize>0</visualize>
        <topic>{self.gz[cam + '_image']}</topic>
        <gz_frame_id>{self.frame[cam + '_optical_frame']}</gz_frame_id>
        <camera name="{cam}">
          <camera_info_topic>{self.gz[cam + '_info']}</camera_info_topic>
          <horizontal_fov>{self.hfov:.8f}</horizontal_fov>
          <image><width>{self.width}</width><height>{self.height}</height><format>L8</format></image>
          <clip><near>{self.clip[0]:.6g}</near><far>{self.clip[1]:.6g}</far></clip>
          {lens}
          {noise}
        </camera>
      </sensor>'''

    def _imu(self):
        def axes(stddev, bias):
            n = (f'<noise type="gaussian"><mean>0</mean><stddev>{stddev:.6g}</stddev>'
                 f'<bias_mean>0</bias_mean><bias_stddev>{bias:.6g}</bias_stddev></noise>')
            return ''.join(f'<{a}>{n}</{a}>' for a in 'xyz')
        return f'''
      <sensor name="imu" type="imu">
        <pose>{fmt(self.imu_xyz)} {fmt(OPTICAL_RPY)}</pose>
        <always_on>1</always_on>
        <update_rate>{self.imu_rate:.6g}</update_rate>
        <topic>{self.gz['imu']}</topic>
        <gz_frame_id>{self.frame['imu_optical_frame']}</gz_frame_id>
        <imu>
          <angular_velocity>{axes(self.gyro_stddev, self.gyro_bias)}</angular_velocity>
          <linear_acceleration>{axes(self.accel_stddev, self.accel_bias)}</linear_acceleration>
          <enable_orientation>0</enable_orientation>
        </imu>
      </sensor>'''

    def sdf(self):
        sx, sy, sz = D435_CASE_SIZE_M
        m = D435_MASS_KG
        ixx, iyy, izz = (m / 12 * (sy ** 2 + sz ** 2), m / 12 * (sx ** 2 + sz ** 2),
                         m / 12 * (sx ** 2 + sy ** 2))
        return f'''<?xml version="1.0"?>
<!-- Generated by px4_offboard_tests sitl.launch.py from the d435i section. Edit the YAML. -->
<sdf version="1.9">
  <model name="{self.name}">
    <include merge="true">
      <uri>model://{self.base_model}</uri>
    </include>
    <link name="d435i_link">
      <pose relative_to="base_link">{fmt(self.mount_xyz)} {fmt(self.mount_rpy)}</pose>
      <inertial>
        <pose>{fmt(D435_CASE_CENTRE_M)} 0 0 0</pose>
        <mass>{m}</mass>
        <inertia><ixx>{ixx:.6g}</ixx><iyy>{iyy:.6g}</iyy><izz>{izz:.6g}</izz>
          <ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia>
      </inertial>
      <visual name="d435i_case">
        <pose>{fmt(D435_CASE_CENTRE_M)} 0 0 0</pose>
        <geometry><box><size>{fmt(D435_CASE_SIZE_M)}</size></box></geometry>
        <material><ambient>0.15 0.15 0.15 1</ambient><diffuse>0.2 0.2 0.2 1</diffuse></material>
      </visual>{self._camera('infra1', (0.0, 0.0, 0.0))}{self._camera('infra2', (0.0, -self.baseline, 0.0))}{self._imu()}
    </link>
    <joint name="d435i_joint" type="fixed">
      <parent>base_link</parent>
      <child>d435i_link</child>
    </joint>
    <!-- Ground truth: the model frame's pose in the world at every physics step. The model
         frame is not base_link (base_link is at the pose resolve_base() finds); the launch
         publishes base_link -> {self.gt_model_frame} as a static transform. -->
    <plugin filename="gz-sim-odometry-publisher-system" name="gz::sim::systems::OdometryPublisher">
      <odom_frame>{self.gt_world_frame}</odom_frame>
      <robot_base_frame>{self.gt_model_frame}</robot_base_frame>
      <odom_publish_frequency>{self.gt_rate:.6g}</odom_publish_frequency>
      <odom_topic>{self.gz['ground_truth']}</odom_topic>
      <odom_covariance_topic>{self.gz['ground_truth_cov']}</odom_covariance_topic>
      <tf_topic>{self.gz['ground_truth_tf']}</tf_topic>
      <dimensions>3</dimensions>
    </plugin>
  </model>
</sdf>
'''

    def write_sdf(self):
        os.makedirs(GENERATED_DIR, exist_ok=True)
        path = os.path.join(GENERATED_DIR, f'{self.name}.sdf')
        with open(path, 'w', encoding='utf-8') as f:
            f.write(self.sdf())
        return path

    def resolve_base(self, model_file, search_paths):
        """base_link's pose in the model frame (the one the ground truth reports), resolved by
        sdformat through the merged includes. Sets self.base_in_model = (xyz, rpy)."""
        import sdformat14 as sdf

        def find(uri):
            name = uri[len('model://'):] if uri.startswith('model://') else uri
            for folder in search_paths:
                if os.path.exists(os.path.join(folder, name)):
                    return os.path.join(folder, name)
            return uri
        config = sdf.ParserConfig()
        config.set_find_callback(find)
        root = sdf.Root()
        try:
            root.load(model_file, config)
        except Exception as exc:  # sdformat14.SDFErrorsException
            raise RuntimeError(f'{model_file}: sdformat could not load it: {exc}')
        model = root.model()
        link = model.link_by_name('base_link') if model else None
        if link is None:
            raise RuntimeError(f'{model_file}: no base_link in model://{self.base_model}')
        p = link.semantic_pose().resolve()
        self.base_in_model = ((p.x(), p.y(), p.z()), (p.roll(), p.pitch(), p.yaw()))

    # --- ROS side ---------------------------------------------------------------------------

    def urdf(self):
        """The camera's TF frames (realsense-ros names), for robot_state_publisher."""
        f = self.frame
        joints = [
            (self.parent_frame, f['link'], self.mount_xyz, self.mount_rpy),
            (f['link'], f['depth_frame'], (0, 0, 0), (0, 0, 0)),
            (f['depth_frame'], f['depth_optical_frame'], (0, 0, 0), OPTICAL_RPY),
            (f['link'], f['infra1_frame'], (0, 0, 0), (0, 0, 0)),
            (f['infra1_frame'], f['infra1_optical_frame'], (0, 0, 0), OPTICAL_RPY),
            (f['link'], f['infra2_frame'], (0, -self.baseline, 0), (0, 0, 0)),
            (f['infra2_frame'], f['infra2_optical_frame'], (0, 0, 0), OPTICAL_RPY),
            (f['link'], f['gyro_frame'], self.imu_xyz, (0, 0, 0)),
            (f['gyro_frame'], f['imu_optical_frame'], (0, 0, 0), OPTICAL_RPY),
        ]
        if self.base_in_model is None:
            raise RuntimeError('D435i.urdf(): resolve_base() first')
        # The ground truth's frame: the Gazebo model frame, seen from base_link.
        joints.append((self.parent_frame, self.gt_model_frame, *inverse_pose(*self.base_in_model)))
        links = [f'  <link name="{self.parent_frame}"/>',
                 f'  <link name="{f["link"]}"><visual><origin xyz="{fmt(D435_CASE_CENTRE_M)}"/>'
                 f'<geometry><box size="{fmt(D435_CASE_SIZE_M)}"/></geometry></visual></link>']
        links += [f'  <link name="{child}"/>' for _, child, _, _ in joints[1:]]
        body = [f'  <joint name="{child}_joint" type="fixed"><parent link="{parent}"/>'
                f'<child link="{child}"/><origin xyz="{fmt(xyz)}" rpy="{fmt(rpy)}"/></joint>'
                for parent, child, xyz, rpy in joints]
        return '\n'.join(['<?xml version="1.0"?>', f'<robot name="{self.name}">']
                         + links + body + ['</robot>'])

    def ros_nodes(self, gz_ip):
        bridges = [
            ('infra1_image', 'sensor_msgs/msg/Image', 'gz.msgs.Image'),
            ('infra1_info', 'sensor_msgs/msg/CameraInfo', 'gz.msgs.CameraInfo'),
            ('infra2_image', 'sensor_msgs/msg/Image', 'gz.msgs.Image'),
            ('infra2_info', 'sensor_msgs/msg/CameraInfo', 'gz.msgs.CameraInfo'),
            ('imu', 'sensor_msgs/msg/Imu', 'gz.msgs.IMU'),
            ('ground_truth', 'nav_msgs/msg/Odometry', 'gz.msgs.Odometry'),
        ]
        arguments = [f'{self.gz[k]}@{ros_type}[{gz_type}' for k, ros_type, gz_type in bridges]
        remappings = [(self.gz[k], self.ros[k]) for k, _, _ in bridges]
        if self.bridge_clock:
            clock = f'/world/{self.world}/clock'
            arguments.append(f'{clock}@rosgraph_msgs/msg/Clock[gz.msgs.Clock')
            remappings.append((clock, '/clock'))
        return [
            Node(package='ros_gz_bridge', executable='parameter_bridge', name='d435i_bridge',
                 output='screen', arguments=arguments, remappings=remappings,
                 additional_env={'GZ_IP': gz_ip},
                 on_exit=Shutdown(reason='d435i_bridge stopped')),
            Node(package='robot_state_publisher', executable='robot_state_publisher',
                 name='d435i_state_publisher', output='screen',
                 parameters=[{'robot_description': self.urdf()}],
                 remappings=[('robot_description', f'/{self.name}/robot_description')],
                 on_exit=Shutdown(reason='d435i_state_publisher stopped')),
        ]

    def summary(self, model_file):
        """Log lines: what was built, and the calibration a VIO config needs."""
        fx = self.intrinsics()[0]
        vfov = math.degrees(2 * math.atan((self.height / 2) / fx))

        def in_optical(v):  # camera_link axes (x fwd, y left, z up) -> optical (x right, y down, z fwd)
            return (-v[1], -v[2], v[0])
        imu = in_optical(self.imu_xyz)
        cam1 = in_optical((0.0, -self.baseline, 0.0))
        t1 = [imu[i] - cam1[i] for i in range(3)]
        return [
            f'd435i: model {self.name} = {self.base_model} + camera, written to {model_file}',
            f'd435i: infra1/infra2 {self.width}x{self.height} mono8 at {self.cam_rate:g} Hz, '
            f'IMU at {self.imu_rate:g} Hz: {self.imu_per_frame} IMU samples per frame, '
            f'{self.steps_per_imu} physics step(s) per IMU sample',
            f'd435i: pinhole, no distortion: fx = fy = {fx:.3f}, cx = {self.width / 2:g}, '
            f'cy = {self.height / 2:g} (check camera_info), vertical FOV {vfov:.1f} deg; '
            f'baseline {self.baseline:g} m',
            f'd435i: IMU noise per sample: accel {self.accel_stddev:.4g} m/s^2, gyro '
            f'{self.gyro_stddev:.4g} rad/s (density x sqrt(rate)); turn-on bias stddev accel '
            f'{self.accel_bias:g}, gyro {self.gyro_bias:g}; no bias random walk',
            f'd435i: Kalibr T_cam_imu (rotation identity): cam0 t = [{fmt(imu)}], '
            f'cam1 t = [{fmt(t1)}]',
            f'd435i: topics {self.ros["infra1_image"]}, {self.ros["infra2_image"]}, '
            f'{self.ros["imu"]}; TF {self.parent_frame} -> {self.frame["link"]} -> optical frames',
            f'd435i: ground truth {self.ros["ground_truth"]} at {self.gt_rate:g} Hz: '
            f'{self.gt_model_frame} in {self.gt_world_frame}; base_link is at '
            f'({fmt(self.base_in_model[0])}) in {self.gt_model_frame}',
        ]


def clean_env(cfg):
    """A ROS-free environment, like px4shell: only what the GUI and PX4 need."""
    venv = cfg.path_of('paths.px4_venv')
    require(os.path.join(venv, 'bin', 'activate'), 'paths.px4_venv')
    env = {key: os.environ[key] for key in
           ('HOME', 'USER', 'DISPLAY', 'XAUTHORITY', 'XDG_RUNTIME_DIR') if key in os.environ}
    env.update({
        'LANG': os.environ.get('LANG', 'C.UTF-8'),
        'TERM': os.environ.get('TERM', 'xterm-256color'),
        'PATH': f'{venv}/bin:/usr/local/bin:/usr/bin:/bin',
        'VIRTUAL_ENV': venv,
        'GZ_IP': str(cfg.get('gazebo.ip')),
    })
    if cfg.flag('gazebo.nvidia_offload'):
        env.update({'__NV_PRIME_RENDER_OFFLOAD': '1', '__GLX_VENDOR_LIBRARY_NAME': 'nvidia'})
    return env


def gazebo(cfg, env, gz_env_sh, world_file, extra_paths):
    """Gazebo server and window, each with PX4's gz_env.sh (models, worlds, plugins). gz_env.sh
    appends PX4's folders to GZ_SIM_RESOURCE_PATH, so gazebo.resource_paths come first."""
    verbosity = int(cfg.get('gazebo.verbosity'))
    gz_env = dict(env)
    if extra_paths:
        gz_env['GZ_SIM_RESOURCE_PATH'] = ':'.join(extra_paths)
    actions = [ExecuteProcess(
        name='gz_server', env=gz_env, output='screen', emulate_tty=True,
        cmd=['bash', '-c', '. "$1" && exec gz sim --verbose="$2" -r -s "$3"',
             '_', gz_env_sh, str(verbosity), world_file],
        on_exit=Shutdown(reason='Gazebo server stopped'))]
    if cfg.flag('gazebo.gui'):
        actions.append(ExecuteProcess(
            name='gz_gui', env=gz_env, output='log',
            cmd=['bash', '-c', '. "$1" && exec gz sim -g', '_', gz_env_sh],
            on_exit=Shutdown(reason='Gazebo window closed')))
    return actions


def px4(cfg, env, build, world, d435i, model_file):
    """PX4 SITL, started once the world runs (and the d435i model is in it), and the step that
    sets px4.params."""
    bin_dir = os.path.join(build, 'bin')
    rootfs = os.path.join(build, 'rootfs')
    model = str(cfg.get('px4.model'))
    # PX4 links rootfs/etc to the build's etc on its first run, so after a fresh build it is
    # missing: make the same link here (PX4 remakes it on every start anyway).
    etc_link, etc = os.path.join(rootfs, 'etc'), os.path.join(build, 'etc')
    if not os.path.exists(etc_link) and os.path.isdir(etc):
        if os.path.islink(etc_link):   # a broken link, e.g. to an older build folder
            os.unlink(etc_link)
        os.makedirs(rootfs, exist_ok=True)
        os.symlink(etc, etc_link)
    require(os.path.join(rootfs, 'etc', 'init.d-posix', 'airframes'), 'PX4 SITL rootfs')
    if not any(re.fullmatch(rf'\d+_gz_{re.escape(model)}', name)
               for name in os.listdir(os.path.join(rootfs, 'etc', 'init.d-posix', 'airframes'))):
        raise RuntimeError(f'px4.model "{model}": no airframe *_gz_{model} in this PX4 build')
    params = cfg.get('px4.params')
    if not isinstance(params, dict):
        raise RuntimeError(f'{cfg.path}: "px4.params" must be a map (use {{}} for none)')

    px4_env = dict(env)
    px4_env.update({
        'PX4_SIM_MODEL': f'gz_{model}',   # the airframe; and the model PX4 spawns, unless:
        'PX4_GZ_WORLD': world,
        'PX4_UXRCE_DDS_PORT': str(int(cfg.get('px4.agent_port'))),
    })
    if d435i:
        px4_env['PX4_GZ_MODEL_NAME'] = d435i.name   # attach to the spawned d435i model
    # PX4 sets UXRCE_DDS_DOM_ID from ROS_DOMAIN_ID, so PX4 joins the domain of this shell.
    if os.environ.get('ROS_DOMAIN_ID'):
        px4_env['ROS_DOMAIN_ID'] = os.environ['ROS_DOMAIN_ID']

    wait_s = float(cfg.get('gazebo.world_wait_s'))
    wait = ExecuteProcess(
        name='wait_for_world', env=env, output='log',
        cmd=['bash', '-c', WAIT_FOR_WORLD, '_', str(int(wait_s)), world])
    # gz_env.sh gives PX4 the model folder for spawning (PX4 only reads it when it starts
    # Gazebo itself).
    px4_process = ExecuteProcess(
        name='px4', cwd=rootfs, env=px4_env, output='screen', emulate_tty=True,
        sigterm_timeout='10',
        cmd=['bash', '-c', '. ./gz_env.sh && exec ../bin/px4 -d'],
        on_exit=Shutdown(reason='PX4 stopped'))
    what = f'attaching to {d435i.name}' if d435i else f'spawning {model}'
    started = [LogInfo(msg=f'Starting PX4 (airframe gz_{model}), {what}'), px4_process]
    if params:
        started.append(ExecuteProcess(
            name='px4_params', cwd=rootfs, env=px4_env, output='screen',
            cmd=['bash', '-c', SET_PARAMS, '_', bin_dir]
            + [f'{name}={value}' for name, value in params.items()]))

    def after_spawn(event, context):
        if context.is_shutdown:
            return None
        if event.returncode == 0:
            return started
        return [LogInfo(msg=f'Could not spawn {d435i.name} (see spawn_d435i above). '
                            f'Not starting PX4.'),
                Shutdown(reason='d435i model not spawned')]

    def after_wait(event, context):
        if context.is_shutdown:  # Ctrl+C while waiting
            return None
        if event.returncode != 0:
            return [LogInfo(msg=f'Gazebo world "{world}" not running after {wait_s:.0f} s '
                                f'(GZ_IP {env["GZ_IP"]}). Not starting PX4.'),
                    Shutdown(reason='no Gazebo world for PX4')]
        if not d435i:
            return [LogInfo(msg=f'Gazebo world "{world}" is running')] + started
        spawn = ExecuteProcess(
            name='spawn_d435i', env=env, output='screen',
            cmd=['bash', '-c', SPAWN_MODEL, '_', world, d435i.name, model_file,
                 str(int(d435i.spawn_wait_s))])
        return [LogInfo(msg=f'Gazebo world "{world}" is running, spawning {d435i.name}'),
                spawn, RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=after_spawn))]

    return [wait, RegisterEventHandler(OnProcessExit(target_action=wait, on_exit=after_wait))]


def agent(cfg):
    """The uXRCE-DDS agent. Its own libraries sit next to it; Fast DDS comes from ROS."""
    path = cfg.path_of('paths.agent')
    require(path, 'paths.agent')
    lib_dir = os.path.join(os.path.dirname(os.path.dirname(path)), 'lib')
    ld_path = ':'.join(p for p in (lib_dir, os.environ.get('LD_LIBRARY_PATH', '')) if p)
    return ExecuteProcess(
        name='agent', output='screen', emulate_tty=True,
        cmd=[path, 'udp4', '-p', str(int(cfg.get('px4.agent_port')))],
        additional_env={'LD_LIBRARY_PATH': ld_path},
        on_exit=Shutdown(reason='uXRCE-DDS agent stopped. Is another agent using the port?'))


def qgc(cfg, env):
    """QGroundControl, in the clean environment (ROS's libraries can upset its bundled Qt)."""
    if not cfg.flag('qgc.start'):
        return []
    path = cfg.path_of('paths.qgc')
    if not os.path.exists(path):
        raise RuntimeError(f'QGroundControl (paths.qgc) not found: {path}. Install it (README, step 5), '
                           f'or set paths.qgc in {cfg.path}')
    qgc_env = {k: v for k, v in env.items()
               if k not in ('__NV_PRIME_RENDER_OFFLOAD', '__GLX_VENDOR_LIBRARY_NAME', 'GZ_IP')}
    if 'DBUS_SESSION_BUS_ADDRESS' in os.environ:
        qgc_env['DBUS_SESSION_BUS_ADDRESS'] = os.environ['DBUS_SESSION_BUS_ADDRESS']
    return [ExecuteProcess(name='qgc', cmd=[path], env=qgc_env, output='log')]


def setup(context):
    cfg = Config(resolve_config(LaunchConfiguration('config').perform(context)))

    root = cfg.path_of('paths.px4_root')
    build = os.path.join(root, 'build', 'px4_sitl_default')
    require(os.path.join(build, 'bin', 'px4'),
            f'PX4 build (build it once in px4shell: cd {root} && make px4_sitl)')
    gz_env_sh = os.path.join(build, 'rootfs', 'gz_env.sh')
    require(gz_env_sh, 'PX4 gz_env.sh (made by the PX4 build)')

    world = str(cfg.get('gazebo.world'))
    world_file = world_path(cfg, root, world)
    extra_paths = resource_paths(cfg)
    with open(world_file, encoding='utf-8') as f:
        world_sdf = f.read()
    names = re.findall(r'<world\s+name\s*=\s*["\']([^"\']+)', world_sdf)
    if names != [world]:
        raise RuntimeError(f'gazebo.world is "{world}", but {world_file} names its world {names}')
    steps = re.findall(r'<max_step_size>\s*([^<\s]+)\s*</max_step_size>', world_sdf)
    if len(steps) != 1:
        raise RuntimeError(f'{world_file}: expected one <max_step_size>, found {steps}')

    env = clean_env(cfg)
    d435i, model_file, info = None, None, []
    if cfg.flag('d435i.enabled'):
        d435i = D435i(cfg, world, float(steps[0]))
        model_file = d435i.write_sdf()
        d435i.resolve_base(model_file, extra_paths + [os.path.join(root, 'Tools', 'simulation', 'gz', 'models')])
        info = [LogInfo(msg=line) for line in d435i.summary(model_file)]
    info.insert(0, LogInfo(msg=f'Gazebo world "{world}": {world_file}'))
    return (info
            + gazebo(cfg, env, gz_env_sh, world_file, extra_paths)
            + px4(cfg, env, build, world, d435i, model_file)
            + [agent(cfg)]
            + (d435i.ros_nodes(env['GZ_IP']) if d435i else [])
            + qgc(cfg, env))


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value='sitl.yaml',
                              description='sitl.yaml: a file name in the package config folder, or a path'),
        OpaqueFunction(function=setup),
    ])
