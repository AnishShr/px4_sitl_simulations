"""Body-rate controllers for PX4 Offboard body_rate control, and the interface they share. No ROS in here.

rate_supervisor.py flies whatever controller the config names and keeps the drone safe around it. A controller
only turns the vehicle state and a reference into body rates + collective thrust:

    class MyController:
        def __init__(self, params: Params, limits: OutputLimits):  # params: the config's controller.params
            ...                                                    # (read every value from it: no defaults)
        def describe(self) -> str:                                 # one line for the log
        def reset(self, state: State) -> None:                     # before rate control starts, and before each
            ...                                                    # preview evaluation (dry run, monitor)
        def update(self, state: State, ref: Reference, dt: float) -> RateCommand:
            ...                                                    # dt = 0: evaluate only, don't integrate

    config:  controller: {type: px4_cascade | "some.module:MyController", params: {...}}

Optional: a `tilt_max` attribute [rad]; the supervisor then checks that abort.tilt_deg is above it.

What the supervisor does around it, whatever the controller does: rejects invalid references, hands back to PX4 on
an exception or a non-finite output, clamps the output to OutputLimits, sends it with the heartbeat in the same
tick, and checks the abort limits.

Frames and units: world NED [m, m/s, m/s^2], body FRD, quaternion (w, x, y, z) rotating FRD into NED (PX4
VehicleAttitude.q). Rates [rad/s] FRD: + roll = right side down, + pitch = nose up, + yaw = clockwise from above.
Thrust normalized 0..1 (sent as VehicleRatesSetpoint.thrust_body = [0, 0, -thrust]).
"""

import importlib
import math
from dataclasses import dataclass

import yaml

G = 9.80665  # PX4 CONSTANTS_ONE_G


# ---------------------------------------------------------------- small vector / quaternion maths
# Quaternions are (w, x, y, z), Hamilton, as PX4: VehicleAttitude.q rotates FRD body vectors into NED.

def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def norm(v):
    return math.sqrt(sum(c * c for c in v))


def normalized(v):
    n = norm(v)
    return tuple(c / n for c in v)


def cross(a, b):
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def q_mul(a, b):
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return (aw * bw - ax * bx - ay * by - az * bz,
            aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw)


def q_conj(q):
    return (q[0], -q[1], -q[2], -q[3])


def q_to_dcm(q):
    """Rotation matrix R (rows) with v_ned = R v_frd; its columns are the body axes in NED."""
    w, x, y, z = q
    return ((1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)),
            (2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)),
            (2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)))


def dcm_to_q(r):
    tr = r[0][0] + r[1][1] + r[2][2]
    if tr > 0.0:
        s = math.sqrt(tr + 1.0) * 2.0
        q = (0.25 * s, (r[2][1] - r[1][2]) / s, (r[0][2] - r[2][0]) / s, (r[1][0] - r[0][1]) / s)
    elif r[0][0] > r[1][1] and r[0][0] > r[2][2]:
        s = math.sqrt(1.0 + r[0][0] - r[1][1] - r[2][2]) * 2.0
        q = ((r[2][1] - r[1][2]) / s, 0.25 * s, (r[0][1] + r[1][0]) / s, (r[0][2] + r[2][0]) / s)
    elif r[1][1] > r[2][2]:
        s = math.sqrt(1.0 + r[1][1] - r[0][0] - r[2][2]) * 2.0
        q = ((r[0][2] - r[2][0]) / s, (r[0][1] + r[1][0]) / s, 0.25 * s, (r[1][2] + r[2][1]) / s)
    else:
        s = math.sqrt(1.0 + r[2][2] - r[0][0] - r[1][1]) * 2.0
        q = ((r[1][0] - r[0][1]) / s, (r[0][2] + r[2][0]) / s, (r[1][2] + r[2][1]) / s, 0.25 * s)
    return normalized(q)


def tilt_of(q) -> float:
    """Angle [rad] between the body z axis and NED down."""
    return math.acos(clamp(q_to_dcm(q)[2][2], -1.0, 1.0))


def heading_of(q) -> float:
    r = q_to_dcm(q)
    return math.atan2(r[1][0], r[0][0])


def roll_pitch_of(q):
    """Euler roll and pitch [rad] (ZYX, as PX4's Eulerf)."""
    r = q_to_dcm(q)
    return math.atan2(r[2][1], r[2][2]), math.asin(clamp(-r[2][0], -1.0, 1.0))


def wrap_pi(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def limit_tilt(body_z, max_angle):
    """PX4 ControlMath::limitTilt with world_unit (0, 0, 1)."""
    d = clamp(body_z[2], -1.0, 1.0)
    angle = min(math.acos(d), max_angle)
    rej = (body_z[0], body_z[1])
    n = math.hypot(*rej)
    rej = (1.0, 0.0) if n < 1e-6 else (rej[0] / n, rej[1] / n)
    return (math.sin(angle) * rej[0], math.sin(angle) * rej[1], math.cos(angle))


def body_z_to_q(body_z, yaw):
    """PX4 ControlMath::bodyzToAttitude: attitude whose body z axis (FRD, down) is body_z, nose at yaw."""
    body_z = normalized(body_z)
    y_c = (-math.sin(yaw), math.cos(yaw), 0.0)
    body_x = cross(y_c, body_z)
    if body_z[2] < 0.0:
        body_x = tuple(-c for c in body_x)
    if abs(body_z[2]) < 1e-6:
        body_x = (0.0, 0.0, 1.0)
    body_x = normalized(body_x)
    body_y = cross(body_z, body_x)
    r = tuple((body_x[i], body_y[i], body_z[i]) for i in range(3))
    return dcm_to_q(r)


# ---------------------------------------------------------------- config

class Params:
    """One section of the YAML config. Every key is required: a missing or bad value stops the script and names
    the key in full."""

    def __init__(self, data, path: str, prefix: str = ''):
        self.data = data
        self.path = path
        self.prefix = prefix

    @classmethod
    def load(cls, path: str) -> 'Params':
        try:
            with open(path, encoding='utf-8') as f:
                data = yaml.safe_load(f) or {}
        except OSError as exc:
            raise SystemExit(f'Cannot read config {path}: {exc}')
        except yaml.YAMLError as exc:
            raise SystemExit(f'Config {path} is not valid YAML: {exc}')
        if not isinstance(data, dict):
            raise SystemExit(f'Config {path} must be a mapping at the top')
        return cls(data, path)

    def name(self, *keys) -> str:
        return '.'.join(([self.prefix] if self.prefix else []) + [str(k) for k in keys])

    def fail(self, keys, text: str):
        raise SystemExit(f'{self.path}: "{self.name(*keys)}" {text}')

    def get(self, *keys):
        node = self.data
        for key in keys:
            if not isinstance(node, dict) or key not in node:
                raise SystemExit(f'{self.path}: missing key "{self.name(*keys)}"')
            node = node[key]
        return node

    def number(self, *keys) -> float:
        raw = self.get(*keys)
        try:
            value = float(raw)
        except (TypeError, ValueError):
            self.fail(keys, f'must be a number, got {raw!r}')
        if not math.isfinite(value):
            self.fail(keys, f'must be finite, got {raw!r}')
        return value

    def positive(self, *keys) -> float:
        value = self.number(*keys)
        if not value > 0.0:
            self.fail(keys, f'must be > 0, got {value}')
        return value

    def not_negative(self, *keys) -> float:
        value = self.number(*keys)
        if value < 0.0:
            self.fail(keys, f'must be >= 0, got {value}')
        return value

    def flag(self, *keys) -> bool:
        value = self.get(*keys)
        if not isinstance(value, bool):
            self.fail(keys, f'must be true or false, got {value!r}')
        return value

    def section(self, *keys) -> 'Params':
        node = self.get(*keys)
        if not isinstance(node, dict):
            self.fail(keys, 'must be a mapping')
        return Params(node, self.path, self.name(*keys))


# ---------------------------------------------------------------- interface types

@dataclass(frozen=True)
class State:
    """The vehicle as PX4's estimator sees it (VehicleLocalPosition + VehicleAttitude)."""
    t: float                # node clock [s]
    position: tuple         # NED [m]
    velocity: tuple         # NED [m/s]
    acceleration: tuple     # NED [m/s^2]; NaN where PX4 gives none
    q: tuple                # (w, x, y, z), FRD -> NED
    heading: float          # [rad], 0 = north, + clockwise from above


class SourceAbort(Exception):
    """Raised by a reference source to end rate control with an abort (the message is the reason)."""


@dataclass(frozen=True)
class Reference:
    """What the drone should do, per axis group as PX4's TrajectorySetpoint:
    position NED [m]: x and y both finite or both NaN; NaN = that group follows the velocity alone.
    velocity NED [m/s]: with a position, the feed-forward (0 = be there at rest); without, the setpoint.
    yaw [rad]: NaN = not held, the yawspeed alone turns the drone.
    yawspeed [rad/s]: with a yaw, the feed-forward; without, the setpoint."""
    position: tuple
    velocity: tuple
    yaw: float
    yawspeed: float


@dataclass(frozen=True)
class RateCommand:
    rates: tuple            # FRD [rad/s]: roll, pitch, yaw
    thrust: float           # normalized collective thrust 0..1


@dataclass(frozen=True)
class OutputLimits:
    """The supervisor clamps every controller's output to these (config output_limits)."""
    thrust_min: float
    thrust_max: float
    rate_max_rp: float      # [rad/s]
    rate_max_yaw: float     # [rad/s]

    def apply(self, cmd: RateCommand) -> RateCommand:
        r = cmd.rates
        return RateCommand((clamp(r[0], -self.rate_max_rp, self.rate_max_rp),
                            clamp(r[1], -self.rate_max_rp, self.rate_max_rp),
                            clamp(r[2], -self.rate_max_yaw, self.rate_max_yaw)),
                           clamp(cmd.thrust, self.thrust_min, self.thrust_max))


def _finite(*values) -> bool:
    return all(math.isfinite(v) for v in values)


def reference_problem(ref: Reference) -> str | None:
    """Why a reference can't be flown, or None. Checked by the supervisor before the controller sees it."""
    try:
        px, py, pz = (float(v) for v in ref.position)
        vx, vy, vz = (float(v) for v in ref.velocity)
        yaw, yawspeed = float(ref.yaw), float(ref.yawspeed)
    except (TypeError, ValueError):
        return 'position and velocity need 3 numbers each, yaw and yawspeed one'
    if math.isinf(px) or math.isinf(py) or math.isinf(pz) or math.isinf(vx) or math.isinf(vy) or math.isinf(vz) \
            or math.isinf(yaw) or math.isinf(yawspeed):
        return 'infinite value'
    if _finite(px) != _finite(py):
        return 'position x and y must both be set or both be NaN'
    if _finite(vx) != _finite(vy):
        return 'velocity x and y must both be set or both be NaN'
    if not _finite(px) and not _finite(vx):
        return 'horizontal: neither a position nor a velocity'
    if not _finite(pz) and not _finite(vz):
        return 'vertical: neither a position nor a velocity'
    if not _finite(yaw) and not _finite(yawspeed):
        return 'neither a yaw nor a yawspeed'
    return None


# ---------------------------------------------------------------- PX4-style cascade

class Px4CascadeController:
    """Position -> velocity -> acceleration -> attitude -> body rates + thrust, structured as PX4 v1.17's
    PositionControl (P position plus velocity feed-forward, PID velocity with D on the measured acceleration, thrust
    from the acceleration with the hover thrust, tilt limit, decoupled vertical acceleration) and AttitudeControl
    (P on the quaternion error, plus yawspeed feed-forward). Unlike PX4's attitude controller it has no yaw-weight /
    reduced-attitude priority: fine for hovering and small yaw steps. config type: px4_cascade."""

    def __init__(self, p: Params, limits: OutputLimits):
        self.hover_thrust = p.positive('hover_thrust')
        self.tilt_max = math.radians(p.positive('tilt_max_deg'))
        self.pos_p_xy = p.positive('position_p', 'xy')
        self.pos_p_z = p.positive('position_p', 'z')
        self.vel_max_xy = p.positive('velocity_max', 'xy')
        self.vel_max_z = p.positive('velocity_max', 'z')
        self.vel_p_xy = p.positive('velocity_p', 'xy')
        self.vel_p_z = p.positive('velocity_p', 'z')
        self.vel_i_xy = p.not_negative('velocity_i', 'xy')
        self.vel_i_z = p.not_negative('velocity_i', 'z')
        self.vel_d_xy = p.not_negative('velocity_d', 'xy')
        self.vel_d_z = p.not_negative('velocity_d', 'z')
        self.vel_i_max_xy = p.not_negative('velocity_i_max', 'xy')
        self.vel_i_max_z = p.not_negative('velocity_i_max', 'z')
        self.att_p_rp = p.positive('attitude_p', 'roll_pitch')
        self.att_p_yaw = p.positive('attitude_p', 'yaw')
        if not limits.thrust_min < self.hover_thrust < limits.thrust_max:
            p.fail(('hover_thrust',), f'must be between output_limits.thrust_min {limits.thrust_min} and '
                                      f'thrust_max {limits.thrust_max}')
        self.limits = limits
        self.vel_int = [0.0, 0.0, 0.0]
        self.yaw_sp = 0.0

    def describe(self) -> str:
        return (f'px4_cascade: hover_thrust {self.hover_thrust:.2f}, tilt max {math.degrees(self.tilt_max):.0f} deg, '
                f'speed max {self.vel_max_xy:.2f} / {self.vel_max_z:.2f} m/s, attitude P {self.att_p_rp:.1f} / '
                f'{self.att_p_yaw:.1f}')

    def reset(self, state: State) -> None:
        self.vel_int = [0.0, 0.0, 0.0]
        self.yaw_sp = state.heading

    def update(self, s: State, ref: Reference, dt: float) -> RateCommand:
        # Position P + velocity feed-forward -> velocity setpoint; a group without a position follows the velocity
        # alone (PX4 PositionControl::_positionControl, addIfNotNan). Horizontal limited by its norm.
        vsp = []
        for i, gain in ((0, self.pos_p_xy), (1, self.pos_p_xy), (2, self.pos_p_z)):
            from_pos = gain * (ref.position[i] - s.position[i]) if math.isfinite(ref.position[i]) else math.nan
            ff = ref.velocity[i]
            if math.isfinite(from_pos) and math.isfinite(ff):
                vsp.append(from_pos + ff)
            else:
                vsp.append(from_pos if math.isfinite(from_pos) else ff)
        n = math.hypot(vsp[0], vsp[1])
        if n > self.vel_max_xy:
            vsp[0], vsp[1] = vsp[0] * self.vel_max_xy / n, vsp[1] * self.vel_max_xy / n
        vsp[2] = clamp(vsp[2], -self.vel_max_z, self.vel_max_z)

        # Velocity PID -> acceleration setpoint (NED); integrates only when dt > 0
        ev = (vsp[0] - s.velocity[0], vsp[1] - s.velocity[1], vsp[2] - s.velocity[2])
        if dt > 0.0:
            self.vel_int[0] += self.vel_i_xy * ev[0] * dt
            self.vel_int[1] += self.vel_i_xy * ev[1] * dt
            self.vel_int[2] += self.vel_i_z * ev[2] * dt
            n = math.hypot(self.vel_int[0], self.vel_int[1])
            if n > self.vel_i_max_xy:
                self.vel_int[0] *= self.vel_i_max_xy / n
                self.vel_int[1] *= self.vel_i_max_xy / n
            self.vel_int[2] = clamp(self.vel_int[2], -self.vel_i_max_z, self.vel_i_max_z)
        meas = tuple(v if math.isfinite(v) else 0.0 for v in s.acceleration)  # D term only
        acc = (self.vel_p_xy * ev[0] + self.vel_int[0] - self.vel_d_xy * meas[0],
               self.vel_p_xy * ev[1] + self.vel_int[1] - self.vel_d_xy * meas[1],
               self.vel_p_z * ev[2] + self.vel_int[2] - self.vel_d_z * meas[2])

        # Acceleration -> thrust direction + collective thrust (PX4 PositionControl::_accelerationControl)
        body_z = limit_tilt(normalized((-acc[0], -acc[1], G)), self.tilt_max)
        thrust_ned_z = acc[2] * (self.hover_thrust / G) - self.hover_thrust
        thrust = clamp(-thrust_ned_z / body_z[2], self.limits.thrust_min, self.limits.thrust_max)

        # Yaw setpoint: a yaw reference is held as given; without one the yawspeed turns the setpoint
        if math.isfinite(ref.yaw):
            self.yaw_sp = ref.yaw
        elif dt > 0.0:
            self.yaw_sp = wrap_pi(self.yaw_sp + ref.yawspeed * dt)
        yawspeed_ff = ref.yawspeed if math.isfinite(ref.yawspeed) else 0.0

        # Attitude setpoint -> body rates (P on the quaternion error, in the body frame) + the yawspeed
        # feed-forward turned into the body frame (PX4 AttitudeControl: q.inversed().dcm_z() * yawspeed)
        q_sp = body_z_to_q(body_z, self.yaw_sp)
        qe = q_mul(q_conj(s.q), q_sp)
        if qe[0] < 0.0:
            qe = tuple(-v for v in qe)
        r = q_to_dcm(s.q)
        rates = (self.att_p_rp * 2.0 * qe[1] + r[2][0] * yawspeed_ff,
                 self.att_p_rp * 2.0 * qe[2] + r[2][1] * yawspeed_ff,
                 self.att_p_yaw * 2.0 * qe[3] + r[2][2] * yawspeed_ff)
        return self.limits.apply(RateCommand(rates, thrust))


CONTROLLERS = {'px4_cascade': Px4CascadeController}


def load_controller(spec, params: Params, limits: OutputLimits):
    """controller.type: a name from CONTROLLERS, or "module:Class" for a controller of your own (importable from
    the ROS / Python path) with the interface described at the top of this file."""
    spec = str(spec)
    if spec in CONTROLLERS:
        cls = CONTROLLERS[spec]
    elif ':' in spec:
        module_name, _, class_name = spec.partition(':')
        try:
            cls = getattr(importlib.import_module(module_name), class_name)
        except (ImportError, AttributeError) as exc:
            raise SystemExit(f'controller.type "{spec}": cannot load it: {exc}')
    else:
        raise SystemExit(f'controller.type "{spec}": use one of {", ".join(CONTROLLERS)} or "module:Class"')
    missing = [m for m in ('describe', 'reset', 'update') if not callable(getattr(cls, m, None))]
    if missing:
        raise SystemExit(f'controller.type "{spec}" has no {", ".join(missing)} method')
    return cls(params, limits)
