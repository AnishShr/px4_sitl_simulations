"""One launch for the front-end x back-end comparison on a D435i-style camera (a sim bag or the live sim), one combination per launch.

front_end:=let: the stereo pair goes through LET-NET2 once, in let_vins' let_image_node, which publishes its maps (the
transformed images, bgr8, /let_net/<camera topic>, same stamps), and the tracker and back end get only those:
                       front_end:=klt (camera images)        front_end:=let (LET-NET2's maps only)
  back_end:=vins         plain VINS-Fusion                     VINS-Fusion: GFTT on the maps' grey, KLT on the 3 channels
  (matcher klt)          (letvins_realsense flow_type:=0)      (letvins_realsense flow_type:=0 images:=let)
  back_end:=vins         SuperVINS                             SuperVINS: SuperPoint + LightGlue on the maps' grey
  matcher:=lightglue     (supervins_realsense)                 (supervins_realsense images:=let)
  back_end:=openvins     stock OpenVINS                        OpenVINS: FAST + KLT on the maps' grey
                         (openvins_realsense tracker:=klt)     (openvins_realsense images:=let)
  detector:=superpoint   with back_end vins, matcher klt: SuperPoint instead of GFTT for new features (same image)
OpenVINS and SuperVINS take one-channel images only, so they read the maps as grey (cv_bridge's BGR2GRAY);
let_output:=gray etc. publishes one channel for all instead. The live window draws the tracks on the image the
estimator got (VINS-Fusion: the 3-channel map; OpenVINS, SuperVINS: its grey); show_cnn:=true adds the 3-channel maps
under it.

  C="bag:=/root/data/sim/orchard_2026-11-26-14-32-51 stereo:=true \
     gt:=/root/data/sim/orchard_2026-11-26-14-32-51_gt/gt_imu.txt \
     estimate_extrinsic:=0 estimate_td:=0"
  ros2 launch vio_bringup vio_realsense.launch.py back_end:=vins front_end:=let $C
  ... back_end:=vins front_end:=let detector:=superpoint $C
  ... back_end:=vins front_end:=let matcher:=lightglue $C           (stereo_matcher:=klt: faster stereo matching)
  ... back_end:=openvins front_end:=let $C estimate_intrinsics:=0
  ... live:=true    live on the running simulation (config/live_sim.yaml), no bag

Defaults here, for the comparison, unless given: rate 1.0 (real time; the other launches default to 0.5), with_mono
false; SuperVINS's back end as LET-VINS's (multiple_thread 1, max_solver_time 0.04, keyframe_parallax 10). All the
included launch's args work (bag, stereo, gt, rate, results_prefix, let_device, let_output, num_pts, ...): see
  ros2 launch vio_bringup letvins_realsense.launch.py --show-args    (and openvins_, supervins_realsense.launch.py)
(--show-args here lists only this file's args). An arg the chosen back end doesn't have is ignored.
Results (results/ next to the bag): <bag>_letmap_<gftt|sp>_<setup>_* (vins, let), _vinsklt[_sp-img]_<setup>_* (vins,
klt), _letimg_<setup>_* / _<setup>_* (SuperVINS), _ov_<setup>_klt_letimg_* / _ov_<setup>_klt_* (OpenVINS).
"""
import os
import sys

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import vio_run  # noqa: E402 (this folder's)

ARGS = [
    ("front_end", "let", "klt: the camera images; let: LET-NET2's maps of them only (let_image_node)"),
    ("back_end", "vins", "vins: VINS-Fusion's sliding-window optimisation; openvins: OpenVINS's MSCKF filter"),
    ("detector", "default", "new features: default (the back end's own: GFTT in VINS-Fusion, FAST in OpenVINS, "
                            "SuperPoint in SuperVINS), gftt, or superpoint (back_end vins)"),
    ("matcher", "klt", "klt: track features with pyramidal LK; lightglue: match SuperPoint features with LightGlue "
                       "(back_end vins: SuperVINS)"),
]
OWN = {name for name, _, _ in ARGS}

# this launch's defaults for args the user didn't give (per included launch). SuperVINS: its back end set as LET-VINS's
# (every second frame, 40 ms solves, keyframes at 10 px), so only the front end differs
DEFAULTS = {"letvins_realsense.launch.py": {"rate": "1.0", "with_mono": "false"},
            "openvins_realsense.launch.py": {"rate": "1.0"},
            "supervins_realsense.launch.py": {"rate": "1.0", "multiple_thread": "1", "max_solver_time": "0.04",
                                              "max_num_iterations": "8", "keyframe_parallax": "10.0"}}


def combination(a):
    """(the launch file, the args that select the combination) for the args, or an error"""
    back, front, det, matcher = a["back_end"], a["front_end"], a["detector"], a["matcher"]
    if back not in ("vins", "openvins") or front not in ("klt", "let"):
        raise RuntimeError("back_end %s, front_end %s: use back_end vins or openvins, front_end klt or let" % (back, front))
    if det not in ("default", "gftt", "superpoint") or matcher not in ("klt", "lightglue"):
        raise RuntimeError("detector %s, matcher %s: use detector default, gftt or superpoint, matcher klt or lightglue"
                           % (det, matcher))
    images = "camera" if front == "klt" else "let"  # let: let_image_node's maps are all the estimator gets
    if back == "openvins":
        if det != "default" or matcher != "klt":
            raise RuntimeError("back_end openvins: OpenVINS's own FAST + KLT only; SuperPoint and LightGlue go with "
                               "back_end vins")
        return "openvins_realsense.launch.py", {"tracker": "klt", "images": images}
    if matcher == "klt":
        return "letvins_realsense.launch.py", {"flow_type": "0", "images": images,
                                               "detector": "superpoint" if det == "superpoint" else "gftt"}
    if det == "gftt":
        raise RuntimeError("matcher lightglue matches SuperPoint descriptors: detector superpoint (or default)")
    return "supervins_realsense.launch.py", {"images": images}


def setup(context):
    a = vio_run.values(context, ARGS)
    launch, selects = combination(a)
    given = {k: v for k, v in context.launch_configurations.items() if k not in OWN}
    for k in selects:  # the combination's own args: this launch's args decide them
        if k in given and given[k] != selects[k]:
            raise RuntimeError("%s:=%s contradicts back_end:=%s front_end:=%s detector:=%s matcher:=%s (which mean "
                               "%s:=%s): leave it out" % (k, given[k], a["back_end"], a["front_end"], a["detector"],
                                                          a["matcher"], k, selects[k]))
    args = {k: v for k, v in DEFAULTS[launch].items() if k not in given}
    args.update(selects)
    print("[vio_realsense] back_end %s, front_end %s, detector %s, matcher %s: %s %s"
          % (a["back_end"], a["front_end"], a["detector"], a["matcher"], launch,
             " ".join("%s:=%s" % kv for kv in args.items())))
    path = os.path.join(os.path.dirname(os.path.abspath(__file__)), launch)
    return [IncludeLaunchDescription(PythonLaunchDescriptionSource(path), launch_arguments=args.items())]


def generate_launch_description():
    return LaunchDescription(vio_run.declare(ARGS) + [OpaqueFunction(function=setup)])
