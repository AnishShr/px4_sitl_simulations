#!/usr/bin/env python3
"""Play a camera topic of a ROS 2 bag through LET-NET2 and show it in an OpenCV window: the bag's image (left) and the
network's output (right; its 3 channels shown as a colour image), optionally a row with the three channels apart.

The model is export_letnet2_onnx.py's (LET-NET2/weight/letnet2_desc.onnx): grey [1,H,W] 0..255 in, [1,H,W,3] 0..255
out. Each frame is fed as let_vins feeds it (grey, as float), and the output is rounded to uint8 as the tracker gets it.
Reads the bag directly with rosbags (no ROS nodes, no bag player). Runs in the vio_humble container (ONNX Runtime 1.22,
the image's CUDA 12.8 and cuDNN 9, as let_vins; the bag under /root/data):
  ros2 run vio_bringup letnet_view.py /root/vio_humble_ws/src/vio_bringup/config/letnet_view.yaml [-n]
It also runs on the host in a Python with rosbags, onnxruntime(-gpu) and OpenCV, with host paths in the YAML, e.g.
the dropd conda env (CUDA and cuDNN from its pip nvidia-* packages, which this script preloads).
The window is OpenCV's, or matplotlib's (Tk) when the OpenCV has no GUI, as the dropd env's opencv-python-headless.
-n: check the config, the bag and the model, print what it would play, and open no window.
Keys: space pause/resume, n next frame (paused), c channel row on/off, s save the current view as PNG (next to the
video, or in the current folder), q or Esc quit.
"""
import argparse
import os
import re
import sys
import time
from pathlib import Path

import cv2
import numpy as np
import yaml

KEYS = {"bag": str, "topic": str, "model": str, "provider": str, "cpu_threads": int, "start": float,
        "duration": float, "rate": float, "show_channels": bool, "display_scale": float, "video": str}
NAME = "letnet_view"


def fail(msg, *args):
    sys.exit(NAME + ": " + (msg % args if args else msg))


def load_config(path):
    """The YAML's keys (all of KEYS, no others), checked"""
    try:
        cfg = yaml.safe_load(open(path))
    except OSError as e:
        fail("%s", e)
    if not isinstance(cfg, dict):
        fail("%s: not a YAML map", path)
    missing = [k for k in KEYS if k not in cfg]
    unknown = [k for k in cfg if k not in KEYS]
    if missing or unknown:
        fail("%s: %s%s", path, "missing " + ", ".join(missing) if missing else "",
             ("; " if missing else "") + "unknown " + ", ".join(unknown) if unknown else "")
    for k, kind in KEYS.items():
        v = cfg[k]
        if kind is float and isinstance(v, int) and not isinstance(v, bool):
            cfg[k] = v = float(v)
        if v is None and kind is str:
            cfg[k] = v = ""
        if not isinstance(v, kind) or (kind is int and isinstance(v, bool)):
            fail("%s: %s is %r, needs a %s", path, k, v, kind.__name__)
    if cfg["provider"] not in ("cuda", "cpu"):
        fail("provider %s: use cuda or cpu", cfg["provider"])
    if cfg["start"] < 0 or cfg["duration"] < 0 or cfg["rate"] < 0 or cfg["display_scale"] <= 0:
        fail("start, duration and rate must be >= 0, display_scale > 0")
    for k in ("bag", "model"):
        cfg[k] = os.path.expanduser(cfg[k])
    if not os.path.isfile(os.path.join(cfg["bag"], "metadata.yaml")):
        fail("bag %s: not a ROS 2 bag folder (no metadata.yaml)", cfg["bag"])
    if not os.path.isfile(cfg["model"]):
        fail("model %s not found: export it with export_letnet2_onnx.py", cfg["model"])
    if cfg["video"] and not cfg["video"].endswith(".mp4"):
        fail("video %s: give an .mp4 path, or \"\"", cfg["video"])
    return cfg


def open_reader(bag):
    """rosbags AnyReader for `bag`. realsense-ros's Metadata message definition has CRLF line ends, which rosbags'
    parser rejects, and it parses every topic's definition on open: strip the CRs (as mcap_to_bag.py does)"""
    import rosbags.highlevel.anyreader as anyreader
    from rosbags.highlevel import AnyReader
    if not getattr(anyreader, "_crlf_patched", False):
        parse = anyreader.get_types_from_msg
        anyreader.get_types_from_msg = lambda text, name: parse(text.replace("\r", ""), name)
        anyreader._crlf_patched = True
    return AnyReader([Path(bag)])


def to_grey(msg):
    """sensor_msgs/Image -> grey uint8 HxW"""
    enc = msg.encoding.lower()
    data = np.frombuffer(msg.data, np.uint8)
    if enc in ("mono8", "8uc1"):
        return data.reshape(msg.height, msg.step)[:, :msg.width].copy()
    if enc in ("rgb8", "bgr8"):
        img = data.reshape(msg.height, msg.step)[:, :msg.width * 3].reshape(msg.height, msg.width, 3)
        return cv2.cvtColor(img, cv2.COLOR_RGB2GRAY if enc == "rgb8" else cv2.COLOR_BGR2GRAY)
    fail("encoding %s not supported (mono8, 8UC1, rgb8, bgr8)", msg.encoding)


def session(cfg):
    """ONNX Runtime session on the configured provider, and the provider it really runs on"""
    import onnxruntime as ort
    opts = ort.SessionOptions()
    if cfg["cpu_threads"] > 0:
        opts.intra_op_num_threads = cfg["cpu_threads"]
    gpu = cfg["provider"] == "cuda"
    if gpu and not os.path.exists("/dev/nvidiactl"):
        # e.g. a container started without the GPU: ONNX Runtime 1.22's CUDA session then segfaults instead of failing
        print("%s: no NVIDIA device here (/dev/nvidiactl), running on the CPU" % NAME)
        gpu = False
    providers = (["CUDAExecutionProvider"] if gpu else []) + ["CPUExecutionProvider"]
    import importlib.util
    if gpu and hasattr(ort, "preload_dlls") and importlib.util.find_spec("nvidia"):
        # pip's CUDA and cuDNN (e.g. the dropd env's nvidia-* packages) aren't on the library path: without this the
        # CUDA provider loads but fails at the first Conv ("dlopen failed for libcudnn.so"). The container has system
        # CUDA and cuDNN instead, and no nvidia package
        try:
            ort.preload_dlls(cuda=True, cudnn=True)
        except Exception as e:  # noqa: BLE001 (a missing library shows in the test run below)
            print("%s: preload_dlls: %s" % (NAME, e))
    s = ort.InferenceSession(cfg["model"], opts, providers=providers)
    used = s.get_providers()[0]
    if gpu and used != "CUDAExecutionProvider":
        print("%s: CUDA provider not available here (%s), running on the CPU" % (NAME, ", ".join(s.get_providers())))
    if used == "CUDAExecutionProvider":
        # The CUDA provider can load and still fail on the first run (cuDNN): try it once, else go on on the CPU
        try:
            s.run(None, {s.get_inputs()[0].name: np.zeros((1, 64, 64), np.float32)})
        except Exception as e:  # noqa: BLE001
            print("%s: the model fails on the GPU (%s), running on the CPU" % (NAME, str(e).strip().splitlines()[-1]))
            s = ort.InferenceSession(cfg["model"], opts, providers=["CPUExecutionProvider"])
            used = s.get_providers()[0]
    shapes = (s.get_inputs()[0].shape, s.get_outputs()[0].shape)
    if len(shapes[0]) != 3 or len(shapes[1]) != 4 or shapes[1][3] != 3:
        fail("%s: input %s, output %s; expected [1,H,W] and [1,H,W,3] (export_letnet2_onnx.py's model)",
             cfg["model"], *shapes)
    return s, used


def label(img, text):
    cv2.putText(img, text, (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 0), 4, cv2.LINE_AA)
    cv2.putText(img, text, (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 255), 2, cv2.LINE_AA)
    return img


def compose(grey, feat, channels, info):
    """The window's image: [input | output] and, with channels, [ch0 | ch1 | ch2] under it"""
    top = np.hstack([label(cv2.cvtColor(grey, cv2.COLOR_GRAY2BGR), "input  " + info),
                     label(feat.copy(), "LET-NET2 output (3 channels as colour)")])
    if not channels:
        return top
    row = np.hstack([label(cv2.cvtColor(feat[..., i], cv2.COLOR_GRAY2BGR), "channel %d" % i) for i in range(3)])
    row = cv2.resize(row, (top.shape[1], int(round(row.shape[0] * top.shape[1] / row.shape[1]))))
    return np.vstack([top, row])


class CvWindow:
    """An OpenCV window (needs an OpenCV built with a GUI)"""

    def __init__(self, title):
        self.title = title
        self.seen = False  # has it ever reported itself visible
        cv2.namedWindow(title, cv2.WINDOW_NORMAL)

    def show(self, bgr):
        cv2.imshow(self.title, bgr)

    def wait_key(self, ms):
        """The pressed key's code (ord), 255 if none, after up to ms milliseconds"""
        return cv2.waitKey(max(1, int(ms))) & 0xFF

    def open(self):
        """False once the user has closed the window. GTK's OpenCV (the container's 4.5.4) doesn't report
        WND_PROP_VISIBLE reliably (0 or -1 right after the window opens), so: closed when the window is gone (its
        properties are -1 then), or when it said visible before and doesn't any more"""
        try:
            if cv2.getWindowProperty(self.title, cv2.WND_PROP_AUTOSIZE) < 0:
                return False
            visible = cv2.getWindowProperty(self.title, cv2.WND_PROP_VISIBLE)
        except cv2.error:  # some backends raise for a destroyed window
            return False
        if visible >= 1:
            self.seen = True
        return not (self.seen and visible < 1)

    def close(self):
        cv2.destroyAllWindows()


class MplWindow:
    """The same window through matplotlib's Tk backend, for an OpenCV without a GUI (opencv-python-headless, as in
    the dropd env). Matplotlib's own key bindings that clash with this script's (s: save dialog, q: close, c: back,
    ...) are switched off."""

    def __init__(self, title):
        import matplotlib
        matplotlib.use("TkAgg")
        import matplotlib.pyplot as plt
        for k in [k for k in plt.rcParams if k.startswith("keymap.")]:
            plt.rcParams[k] = []
        self.plt = plt
        self.fig = plt.figure(title)
        self.fig.canvas.manager.set_window_title(title)
        self.ax = self.fig.add_axes([0, 0, 1, 1])
        self.ax.axis("off")
        self.im = None
        self.keys = []
        self.fig.canvas.mpl_connect("key_press_event", self._on_key)
        plt.show(block=False)

    def _on_key(self, event):
        k = {" ": 32, "escape": 27}.get(event.key, None)
        if k is None and event.key and len(event.key) == 1:
            k = ord(event.key)
        if k is not None:
            self.keys.append(k)

    def show(self, bgr):
        rgb = bgr[..., ::-1]
        if self.im is None or self.im.get_array().shape != rgb.shape:
            self.ax.clear()
            self.ax.axis("off")
            self.im = self.ax.imshow(rgb, interpolation="nearest")
            h, w = rgb.shape[:2]
            self.fig.set_size_inches(w / self.fig.dpi, h / self.fig.dpi, forward=True)
        else:
            self.im.set_data(rgb)
        self.fig.canvas.draw_idle()

    def wait_key(self, ms):
        self.plt.pause(max(0.001, ms / 1000.0))  # draws and runs the GUI loop
        return self.keys.pop(0) if self.keys else 255

    def open(self):
        return self.plt.fignum_exists(self.fig.number)

    def close(self):
        self.plt.close("all")


def make_window(title):
    """An OpenCV window if this OpenCV has a GUI, else the matplotlib one"""
    if re.search(r"GUI:\s*NONE", cv2.getBuildInformation()) is None:
        try:
            return CvWindow(title)
        except cv2.error:
            pass
    print("%s: this OpenCV has no GUI (%s), so the window is matplotlib's (Tk)" % (NAME, cv2.__file__))
    return MplWindow(title)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("config", help="letnet_view.yaml")
    ap.add_argument("-n", action="store_true", help="dry run: check, print what it would play, no window")
    a = ap.parse_args()
    cfg = load_config(a.config)

    with open_reader(cfg["bag"]) as reader:
        conns = [c for c in reader.connections if c.topic == cfg["topic"]]
        if not conns:
            images = sorted({c.topic for c in reader.connections if c.msgtype == "sensor_msgs/msg/Image"})
            fail("%s has no %s; its image topics: %s", cfg["bag"], cfg["topic"], ", ".join(images) or "none")
        count = sum(c.msgcount for c in conns)
        span = (reader.end_time - reader.start_time) * 1e-9
        hz = count / span if span > 0 else 30.0
        sess, used = session(cfg)
        print("%s: %s %s, %d messages (~%.1f Hz) over %.1f s; model %s on %s; start %.1f s, %s, rate %s"
              % (NAME, cfg["bag"], cfg["topic"], count, hz, span, os.path.basename(cfg["model"]), used, cfg["start"],
                 "to the end" if cfg["duration"] == 0 else "%.1f s" % cfg["duration"],
                 "as fast as possible" if cfg["rate"] == 0 else cfg["rate"]))
        if a.n:
            print("%s: dry run, no window%s" % (NAME, "; video would go to " + cfg["video"] if cfg["video"] else ""))
            return

        in_name, out_name = sess.get_inputs()[0].name, sess.get_outputs()[0].name
        window = make_window("LET-NET2: %s" % cfg["topic"])
        writer, paused, channels, shown = None, False, cfg["show_channels"], 0
        t_first = t_wall0 = t_bag0 = None
        view = None
        for conn, t_ns, raw in reader.messages(connections=conns):
            t = t_ns * 1e-9
            t_first = t if t_first is None else t_first
            if t - t_first < cfg["start"]:
                continue
            if cfg["duration"] and t - t_first > cfg["start"] + cfg["duration"]:
                break
            msg = reader.deserialize(raw, conn.msgtype)
            stamp = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec
            grey = to_grey(msg)
            t0 = time.perf_counter()
            out = sess.run([out_name], {in_name: grey.astype(np.float32)[None]})[0][0]
            ms = 1000 * (time.perf_counter() - t0)
            feat = np.clip(np.rint(out), 0, 255).astype(np.uint8)  # as let_vins's tracker gets it (CV_8UC3)

            # pace by the bag's record time
            if cfg["rate"] > 0:
                if t_wall0 is None:
                    t_wall0, t_bag0 = time.monotonic(), t
                wait = t_wall0 + (t - t_bag0) / cfg["rate"] - time.monotonic()
            else:
                wait = 0.0
            while True:
                info = "t %.2f s  stamp %.3f  %dx%d  net %.1f ms (%s)%s" % (
                    t - t_first, stamp, grey.shape[1], grey.shape[0], ms, "GPU" if "CUDA" in used else "CPU",
                    "  PAUSED" if paused else "")
                view = compose(grey, feat, channels, info)
                if cfg["display_scale"] != 1.0:
                    view = cv2.resize(view, None, fx=cfg["display_scale"], fy=cfg["display_scale"],
                                      interpolation=cv2.INTER_AREA)
                window.show(view)
                if cfg["video"] and not paused:
                    if writer is None:
                        os.makedirs(os.path.dirname(os.path.abspath(cfg["video"])), exist_ok=True)
                        size = (view.shape[1], view.shape[0])
                        fps = hz * (cfg["rate"] if cfg["rate"] > 0 else 1.0)
                        writer = cv2.VideoWriter(cfg["video"], cv2.VideoWriter_fourcc(*"mp4v"), fps, size)
                    if (view.shape[1], view.shape[0]) == size:  # the channel row changes the size: not recorded
                        writer.write(view)
                # paused: poll (a closed window must still end it), not waitKey(0)
                key = window.wait_key(50 if paused else wait * 1000)
                if not window.open():
                    key = ord("q")  # window closed
                if paused and key == 255:
                    continue
                if key in (ord("q"), 27):
                    print("%s: stopped after %d frames" % (NAME, shown + 1))
                    return finish(writer, cfg, window)
                if key == ord("s"):
                    png = os.path.join(os.path.dirname(os.path.abspath(cfg["video"])) if cfg["video"] else os.getcwd(),
                                       "letnet_view_%.3f.png" % stamp)
                    cv2.imwrite(png, view)
                    print("%s: saved %s" % (NAME, png))
                    continue
                if key == ord("c"):
                    channels = not channels
                    continue
                if key == ord(" "):
                    paused = not paused
                    t_wall0 = None  # restart the pacing from here
                    if paused:
                        continue
                if paused and key != ord("n"):
                    continue
                break
            shown += 1
        print("%s: end of %s, %d frames" % (NAME, cfg["topic"], shown))
        if view is not None:  # keep the last frame up until a key or the window is closed
            while window.wait_key(100) == 255 and window.open():
                pass
    finish(writer, cfg, window)


def finish(writer, cfg, window):
    if writer is not None:
        writer.release()
        print("%s: video %s" % (NAME, cfg["video"]))
    window.close()


if __name__ == "__main__":
    main()
