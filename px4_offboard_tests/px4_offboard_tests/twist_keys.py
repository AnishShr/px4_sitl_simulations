#!/usr/bin/env python3
"""Numpad keyboard for cmd_vel: publishes velocity commands (geometry_msgs/Twist, body FLU) on cmd_vel.topic at
keyboard.publish_hz, for vel_to_rates or rate_teleop, in place of teleop_twist_keyboard (whose keys can't be changed).
Their controller turns the velocities into body rates + thrust. Run it in its own terminal and keep that terminal
focused while flying; NumLock on.

    ros2 run px4_offboard_tests twist_keys --config vel_to_rates_carla.yaml   # a bare name: this package's config

The keys are keyboard.layout in the config. The configs in this package use the numpad:
    7  8  9        8 / 2   forward / back            7 / 9   turn left / right
    4  5  6        4 / 6   slide left / right        5       stop now (all axes)
    1  2  3        +  / -  up / down                 *  / /  all speeds x / / keyboard.speed_step
    x              session.land_topic (vel_to_rates: PX4 Hold; rate_teleop: PX4 holds, then lands)
    Ctrl-C         quit: the commands stop; the drone brakes and holds after cmd_vel.timeout_s

keyboard.release says when a held key stops:
    x11      a key moves while it is held down (the X11 key state, read with XQueryKeymap), and at least
             keyboard.tap_s for a quick tap. Several keys at once work (8 + 7 flies forward while turning), and
             letting go stops that axis at once. Needs an X11 session (DISPLAY). The terminal still decides which
             presses count: a key starts moving only when something arrives in this terminal. Which keys are down
             comes from X (the physical keys), so the numpad works with NumLock off too: it then types arrows,
             Home, PgUp ... instead of digits (2026-12-07: a flight with NumLock off didn't move).
    timing   a press moves for keyboard.hold_s, and the keyboard's auto-repeat keeps a held key moving. Works over
             ssh, but a terminal repeats only the last key held, so a second key stops the first after hold_s.
Speeds start at keyboard.speed_*, change with * and /, and never exceed the config's limits (the receiver caps
them too).

Status line (keyboard.status_hz): what is sent, and from PX4 roll / pitch, height above PX4's local origin, vertical
and horizontal speed (display only):
    fwd+1.5 left+0.0 up+0.0 yaw+0 | roll -2.0 pitch +1.0 | h 25.12 up -0.07 xy 1.43
"""

import argparse
import ctypes
import ctypes.util
import math
import os
import select
import shutil
import sys
import termios
import threading
import time
import tty

import rclpy
from geometry_msgs.msg import Twist, TwistStamped
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Empty

if __package__:
    from .rate_control import Params
    from .rate_keys import Telemetry, config_path, read_layout, split_keys
else:  # run as a file next to rate_control.py and rate_keys.py
    from rate_control import Params
    from rate_keys import Telemetry, config_path, read_layout, split_keys

ACTIONS = ('forward', 'back', 'left', 'right', 'up', 'down', 'yaw_left', 'yaw_right',
           'stop', 'faster', 'slower', 'land')
# action -> (axis, sign): axes are 0 forward (linear.x), 1 left (linear.y), 2 up (linear.z), 3 yaw left (angular.z)
MOVES = {'forward': (0, +1), 'back': (0, -1), 'left': (1, +1), 'right': (1, -1), 'up': (2, +1), 'down': (2, -1),
         'yaw_left': (3, +1), 'yaw_right': (3, -1)}
RELEASE_MODES = ('x11', 'timing')
# Key names (rate_keys.split_keys) -> the X keysyms that type them, main keyboard and numpad
X_KEYSYMS = {'+': ('plus', 'KP_Add'), '-': ('minus', 'KP_Subtract'), '*': ('asterisk', 'KP_Multiply'),
             '/': ('slash', 'KP_Divide'), '.': ('period', 'KP_Decimal'), '=': ('equal', 'KP_Equal'),
             'enter': ('Return', 'KP_Enter'), 'space': ('space',), 'up': ('Up', 'KP_Up'), 'down': ('Down', 'KP_Down'),
             'left': ('Left', 'KP_Left'), 'right': ('Right', 'KP_Right'),
             **{str(d): (str(d), f'KP_{d}') for d in range(10)}}


class X11Keys:
    """Which keys are physically down, from the X server (XQueryKeymap)."""

    def __init__(self):
        name = ctypes.util.find_library('X11')
        if not name:
            raise RuntimeError('libX11 not found')
        x = ctypes.cdll.LoadLibrary(name)
        x.XOpenDisplay.restype = ctypes.c_void_p
        x.XOpenDisplay.argtypes = [ctypes.c_char_p]
        x.XStringToKeysym.restype = ctypes.c_ulong
        x.XStringToKeysym.argtypes = [ctypes.c_char_p]
        x.XKeysymToKeycode.restype = ctypes.c_ubyte
        x.XKeysymToKeycode.argtypes = [ctypes.c_void_p, ctypes.c_ulong]
        x.XQueryKeymap.argtypes = [ctypes.c_void_p, ctypes.c_char * 32]
        x.XCloseDisplay.argtypes = [ctypes.c_void_p]
        self.x = x
        self.dpy = x.XOpenDisplay(None)
        if not self.dpy:
            raise RuntimeError(f'cannot open the X display (DISPLAY={os.environ.get("DISPLAY", "")!r})')
        self.buf = (ctypes.c_char * 32)()

    def keycodes(self, key: str) -> set:
        names = X_KEYSYMS.get(key, (key,) if len(key) == 1 and key.isalpha() else ())
        codes = set()
        for n in names:
            sym = self.x.XStringToKeysym(n.encode())
            code = self.x.XKeysymToKeycode(self.dpy, sym) if sym else 0
            if code:
                codes.add(int(code))
        return codes

    def down(self) -> set:
        self.x.XQueryKeymap(self.dpy, self.buf)
        raw = bytes(self.buf)
        return {8 * i + b for i, byte in enumerate(raw) for b in range(8) if byte >> b & 1}

    def close(self) -> None:
        if self.dpy:
            self.x.XCloseDisplay(self.dpy)
            self.dpy = None


class TwistKeys:
    """The commanded velocity per axis from the key presses (and, with release x11, the key state), and the
    speed settings."""

    def __init__(self, p: Params, keycodes=None):
        """keycodes: key name -> set of X keycodes (release x11), e.g. X11Keys().keycodes."""
        k = p.section('keyboard')
        self.publish_hz = k.positive('publish_hz')
        self.status_hz = k.positive('status_hz')
        self.release = str(k.get('release'))
        if self.release not in RELEASE_MODES:
            k.fail(('release',), f'must be one of {", ".join(RELEASE_MODES)}')
        self.hold_s = k.positive('hold_s')
        self.tap_s = k.positive('tap_s')
        self.step = k.positive('speed_step')
        if self.step <= 1.0:
            k.fail(('speed_step',), 'must be above 1 (the factor * and / apply)')
        lim = p.section('limits')
        self.max = [lim.positive('max_speed_xy_mps'), lim.positive('max_speed_z_mps'),
                    lim.positive('max_yaw_rate_radps')]
        self.speed = [k.positive('speed_xy_mps'), k.positive('speed_z_mps'), math.radians(k.positive('yaw_rate_dps'))]
        for i, name in enumerate(('speed_xy_mps', 'speed_z_mps', 'yaw_rate_dps')):
            if self.speed[i] > self.max[i] + 1e-9:
                k.fail((name,), f'must not exceed the config\'s limits ({self.max[i]:g} '
                                f'{"rad/s" if i == 2 else "m/s"})')
        timeout = p.section('cmd_vel').positive('timeout_s')
        if 3.0 / self.publish_hz > timeout:
            k.fail(('publish_hz',), f'too low for cmd_vel.timeout_s {timeout:.2f} s (at least 3 per timeout)')
        layout = k.section('layout')
        self.action_of = read_layout(layout, ACTIONS)
        self.key_of = {a: key for key, a in self.action_of.items()}
        self.codes = {}                      # move action -> X keycodes (release x11)
        self.stop_codes = set()              # the stop key's X keycodes (release x11)
        if self.release == 'x11':
            if keycodes is None:
                raise ValueError('release x11 needs the X keycodes')
            self.stop_codes = keycodes(self.key_of['stop'])
            for action in MOVES:
                self.codes[action] = keycodes(self.key_of[action])
                if not self.codes[action]:
                    layout.fail((action,), f'"{self.key_of[action]}" has no X keycode here: use another key, or '
                                           'keyboard.release timing')
        self.pressed = {}                    # move action -> when it last arrived in the terminal (monotonic s)

    def help(self) -> str:
        k = self.key_of
        how = ('a key moves while held (X11 key state)' if self.release == 'x11' else
               f'a press moves for {self.hold_s:g} s; hold to repeat')
        return (f'twist_keys: {k["forward"]}/{k["back"]} forward/back  {k["left"]}/{k["right"]} slide left/right  '
                f'{k["up"]}/{k["down"]} up/down  {k["yaw_left"]}/{k["yaw_right"]} turn left/right  {k["stop"]} stop\n'
                f'            {k["faster"]} / {k["slower"]} faster/slower  {k["land"]} land topic  Ctrl-C quit   '
                f'(numpad: {"NumLock on or off" if self.release == "x11" else "NumLock on"}; {how})\n'
                f'            status: sent fwd left up m/s, yaw deg/s | roll pitch deg | h height above PX4\'s '
                f'origin m, up / xy speed m/s')

    def speeds_text(self) -> str:
        return (f'speeds {self.speed[0]:.2f} m/s horizontal, {self.speed[1]:.2f} m/s vertical, '
                f'{math.degrees(self.speed[2]):.0f} deg/s turning')

    def key(self, name: str, now: float):
        """Applies one key that arrived in the terminal; returns 'land', 'speeds' (changed) or None."""
        action = self.action_of.get(name)
        if action in MOVES:
            self.pressed[action] = now
        elif action == 'stop':
            self.pressed.clear()
        elif action in ('faster', 'slower'):
            f = self.step if action == 'faster' else 1.0 / self.step
            self.speed = [min(self.max[i], self.speed[i] * f) for i in range(3)]
            return 'speeds'
        elif action == 'land':
            return 'land'
        return None

    def held(self, now: float, down: set) -> None:
        """(x11) Something arrived in the terminal: the move keys physically down now (down: the X keycodes down)
        count as pressed, whatever the terminal received for them (NumLock off: arrows, Home ... for the numpad).
        The stop key down clears them all."""
        if self.stop_codes & down:
            self.pressed.clear()
            return
        for action in MOVES:
            if self.codes[action] & down:
                self.pressed[action] = now

    def update(self, now: float, down=None) -> None:
        """Drops the presses that are over: timing, hold_s after the last arrival; x11, tap_s after the last
        arrival once its key is up (down: the X keycodes down now)."""
        for action, t in list(self.pressed.items()):
            if self.release == 'timing':
                over = now >= t + self.hold_s
            else:
                over = now >= t + self.tap_s and not (self.codes[action] & down)
            if over:
                del self.pressed[action]

    def command(self):
        """(forward, left, up [m/s], yaw left [rad/s]) to send now; per axis the latest press wins."""
        speed = (self.speed[0], self.speed[0], self.speed[1], self.speed[2])
        out = [0.0, 0.0, 0.0, 0.0]
        latest = [-math.inf] * 4
        for action, t in self.pressed.items():
            axis, sign = MOVES[action]
            if t > latest[axis]:
                latest[axis], out[axis] = t, sign * speed[axis]
        return tuple(out)


def main() -> int:
    parser = argparse.ArgumentParser(description='Numpad keyboard: publishes cmd_vel for vel_to_rates / rate_teleop.')
    parser.add_argument('--config', required=True,
                        help='YAML settings with a keyboard section (vel_to_rates_*.yaml, rate_teleop_*.yaml): a '
                             "bare file name is looked up in this package's config folder, a path is used as given")
    args, ros_args = parser.parse_known_args()
    p = Params.load(config_path(args.config))
    release = str(p.get('keyboard', 'release'))
    xkeys = None
    if release == 'x11':
        try:
            xkeys = X11Keys()
        except RuntimeError as exc:
            raise SystemExit(f'keyboard.release x11: {exc}. In an ssh session or on Wayland, set keyboard.release: '
                             'timing')
    keys = TwistKeys(p, xkeys.keycodes if xkeys else None)
    topic = str(p.get('cmd_vel', 'topic'))
    stamped = p.flag('cmd_vel', 'stamped')
    land_topic = str(p.get('session', 'land_topic'))
    if not sys.stdin.isatty():
        raise SystemExit('twist_keys reads the keyboard: run it in a terminal (ros2 run px4_offboard_tests '
                         'twist_keys), not from a launch file')

    rclpy.init(args=[sys.argv[0]] + list(ros_args), signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('twist_keys')
    pub = node.create_publisher(TwistStamped if stamped else Twist, topic, QoSProfile(
        history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.VOLATILE))
    land_pub = node.create_publisher(Empty, land_topic, QoSProfile(
        history=HistoryPolicy.KEEP_LAST, depth=5, reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.VOLATILE))
    telemetry = Telemetry(node, p)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spinner = threading.Thread(target=executor.spin, daemon=True)   # the PX4 subscriptions; keys stay here
    spinner.start()
    # Another keyboard on the same topic sends zeros whenever it has no key, between this one's commands: the drone
    # would keep braking and starting (2026-12-07). Wait for discovery, then refuse to start next to one.
    time.sleep(1.5)
    others = node.count_publishers(topic) - 1
    if others > 0:
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()
        if xkeys:
            xkeys.close()
        raise SystemExit(f'twist_keys: {others} other publisher(s) on {topic} already (another twist_keys in a '
                         f'second terminal?). Two keyboards take turns and the drone keeps stopping: close the '
                         f'other one first (ros2 topic info -v {topic} lists them).')

    print(f'Publishing {"TwistStamped" if stamped else "Twist"} on {topic} at {keys.publish_hz:.0f} Hz. '
          f'{keys.speeds_text()}.')
    print(keys.help())
    print('Keep this terminal focused while flying.')
    fd = sys.stdin.fileno()
    saved = termios.tcgetattr(fd)
    pending = ''
    hinted = False
    try:
        tty.setcbreak(fd)   # keys arrive one by one, unechoed; Ctrl-C still raises KeyboardInterrupt
        period, status_period = 1.0 / keys.publish_hz, 1.0 / keys.status_hz
        next_pub = next_status = next_check = time.monotonic()
        last_others = 0
        while rclpy.ok():
            ready, _, _ = select.select([fd], [], [], max(0.0, min(next_pub, next_status) - time.monotonic()))
            if ready:
                now = time.monotonic()
                names, pending = split_keys(pending + os.read(fd, 64).decode(errors='ignore'))
                for name in names:
                    result = keys.key(name, now)
                    if result == 'land':
                        land_pub.publish(Empty())
                        sys.stdout.write(f'\r\x1b[KPublished on {land_topic}\n')
                    elif result == 'speeds':
                        sys.stdout.write(f'\r\x1b[K{keys.speeds_text()}\n')
                    elif name in ('up', 'down', 'left', 'right') and name not in keys.action_of and not hinted \
                            and not xkeys:
                        hinted = True
                        sys.stdout.write('\r\x1b[KArrow keys arrived: NumLock is off? The numpad sends digits '
                                         'only with NumLock on.\n')
                if xkeys:   # the numpad keys held now, NumLock on or off
                    keys.held(now, xkeys.down())
            now = time.monotonic()
            if now >= next_pub:
                keys.update(now, xkeys.down() if xkeys else None)
                fwd, left, up, yaw = keys.command()
                twist = Twist()
                twist.linear.x, twist.linear.y, twist.linear.z, twist.angular.z = fwd, left, up, yaw
                if stamped:
                    msg = TwistStamped()
                    msg.header.stamp = node.get_clock().now().to_msg()
                    msg.twist = twist
                    pub.publish(msg)
                else:
                    pub.publish(twist)
                next_pub = max(next_pub + period, now)
            if now >= next_check:   # one started after this one (it refuses too, unless it is something else)
                next_check = now + 2.0
                others = node.count_publishers(topic) - 1
                if others > 0 and others != last_others:
                    sys.stdout.write(f'\r\x1b[KWARNING: {others} other publisher(s) on {topic}: the commands take '
                                     f'turns and the drone keeps stopping. Close the other one (ros2 topic info -v '
                                     f'{topic}).\n')
                last_others = others
            if now >= next_status:
                fwd, left, up, yaw = keys.command()
                line = (f'fwd{fwd:+.1f} left{left:+.1f} up{up:+.1f} yaw{math.degrees(yaw):+.0f} | '
                        f'{telemetry.text(now)}')
                width = shutil.get_terminal_size((100, 24)).columns - 1
                sys.stdout.write('\r' + line[:width] + '\x1b[K')
                sys.stdout.flush()
                next_status = max(next_status + status_period, now)
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, saved)
        print('\ntwist_keys stopped: no more commands (the drone brakes and holds after cmd_vel.timeout_s)')
        if xkeys:
            xkeys.close()
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
