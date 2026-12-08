#!/usr/bin/env python3
"""Play a ROS 2 bag once the nodes that use it are listening, and end when it has been played (the launch files shut
down then). What the ROS 1 launches did with "until rostopic info ... | grep <estimator>" before rosbag play: an
estimator subscribes only after it has loaded its models (SuperVINS: and compiled the GPU kernels, ~40 s the first
time in a new container), and a bag started before that is played to nobody.

  play_when_subscribed.py --bag BAG --rate R --start S --clock HZ --wait TOPIC[=N] [TOPIC[=N] ...]
                          [--topics TOPIC ...] [--duration D] [--drain POSE_TOPIC ...]

--wait      the bag starts when each TOPIC has N subscribers (1 without =N): the estimator on the images and the IMU,
            the recorder and the live plot on its pose
--start     seconds into the bag (ros2 bag play --start-offset)
--clock     /clock rate in Hz (ros2 bag play --clock): the bag's time, for the nodes with use_sim_time
--topics    the bag's topics to play; without it, all of them
--duration  seconds of the bag to play; without it, to the end. Humble's player has no such option, so the player is
            stopped when /clock reaches the bag's start + S + D
--drain     the estimators' pose topics: after the bag, the player (and so the launch) ends only once they have had
            no pose for %g s (at most %g s), i.e. once an estimator slower than real time has worked through the
            frames it still had queued; else the end of the flight would be missing from the results and the video
"""
import argparse
import signal
import subprocess
import sys
import time

import rclpy
import rclpy.signals
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.utilities import remove_ros_args
from rosgraph_msgs.msg import Clock

import bag_tools
import vio_ros

DELAY = 1.0  # s the player waits after creating its publishers, so the subscribers have matched them before message 1
DRAIN_QUIET, DRAIN_MAX = 3.0, 180.0  # --drain: s without a pose that mean done; s at most
__doc__ %= (DRAIN_QUIET, DRAIN_MAX)


def say(msg):
    print("[bag_player] " + msg, flush=True)


def drain(node, topics, stop):
    """Wait until the estimators publish no more poses on `topics` (DRAIN_QUIET s without one, DRAIN_MAX s at most)"""
    t0 = time.monotonic()
    last = {"wall": t0, "stamp": None, "count": 0}

    def on_pose(t, _pose):
        last.update(wall=time.monotonic(), stamp=t, count=last["count"] + 1)

    subs = [vio_ros.PoseSubscriber(node, t, on_pose, depth=100) for t in topics]  # noqa: F841 (kept alive)
    say("the bag has been played; waiting for %s to finish its queued frames (no pose for %g s)"
        % (", ".join(topics), DRAIN_QUIET))
    told = t0
    while not stop and time.monotonic() - last["wall"] < DRAIN_QUIET and time.monotonic() - t0 < DRAIN_MAX:
        rclpy.spin_once(node, timeout_sec=0.1)
        if time.monotonic() - told >= 5.0 and last["stamp"] is not None:
            told = time.monotonic()
            say("still estimating: %d poses since the bag's end, the latest at %.3f" % (last["count"], last["stamp"]))
    waited = time.monotonic() - t0
    if waited >= DRAIN_MAX:
        say("stopped waiting after %g s: the estimator still publishes poses" % DRAIN_MAX)
    else:
        say("the estimator is done: %d poses after the bag's end, the last at %s (%.1f s after it)"
            % (last["count"], "%.3f" % last["stamp"] if last["stamp"] is not None else "-", waited - DRAIN_QUIET))


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--bag", required=True, help="the bag's folder")
    ap.add_argument("--rate", required=True, type=float)
    ap.add_argument("--start", required=True, type=float)
    ap.add_argument("--clock", required=True, type=float)
    ap.add_argument("--wait", required=True, nargs="+", metavar="TOPIC[=N]")
    ap.add_argument("--topics", nargs="+", metavar="TOPIC")
    ap.add_argument("--duration", type=float)
    ap.add_argument("--drain", nargs="+", metavar="POSE_TOPIC", default=[])
    a = ap.parse_args(remove_ros_args(sys.argv)[1:])
    wanted = {topic: int(n or 1) for topic, _, n in (w.partition("=") for w in a.wait)}
    end = bag_tools.start_time(a.bag) + a.start + a.duration if a.duration is not None else None

    rclpy.init(args=sys.argv, signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
    stop = []
    for s in (signal.SIGINT, signal.SIGTERM):  # the launch's shutdown, Ctrl-C: passed on to the player below
        signal.signal(s, lambda *_: stop.append(True))
    node = rclpy.create_node("bag_player")

    told = 0.0
    while not stop:
        counts = {t: node.count_subscribers(t) for t in wanted}
        missing = ["%s (%d of %d)" % (t, counts[t], n) for t, n in wanted.items() if counts[t] < n]
        if not missing:
            break
        if time.monotonic() - told > 10.0:
            told = time.monotonic()
            say("waiting for subscribers on " + ", ".join(missing))
        time.sleep(0.2)

    code = 0
    if not stop:
        cmd = ["ros2", "bag", "play", a.bag, "--clock", "%g" % a.clock, "--rate", "%g" % a.rate, "--start-offset",
               "%g" % a.start, "--delay", "%g" % DELAY, "--disable-keyboard-controls"]
        if a.topics:
            cmd += ["--topics"] + a.topics
        say(" ".join(cmd))
        player = subprocess.Popen(cmd)
        clock = [None]
        if end is not None:
            node.create_subscription(Clock, "/clock", lambda m: clock.__setitem__(0, m.clock.sec + 1e-9 * m.clock.nanosec),
                                     QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        while player.poll() is None and not stop:
            rclpy.spin_once(node, timeout_sec=0.1)
            if end is not None and clock[0] is not None and clock[0] >= end:
                say("played %.1f s of the bag" % a.duration)
                break
        if player.poll() is None:
            player.send_signal(signal.SIGINT)
            try:
                player.wait(timeout=5.0)
            except subprocess.TimeoutExpired:
                player.kill()
        elif player.returncode:
            code = player.returncode
        if not stop and not code and a.drain:
            drain(node, a.drain, stop)  # an estimator slower than real time is still seconds behind
        if not stop and not code:
            time.sleep(1.0)  # the estimator's last poses still reach the recorder before the launch shuts down
    node.destroy_node()
    rclpy.try_shutdown()
    sys.exit(code)


if __name__ == "__main__":
    main()
