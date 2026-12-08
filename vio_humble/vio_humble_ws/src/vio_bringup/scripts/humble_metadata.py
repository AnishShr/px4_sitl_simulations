#!/usr/bin/env python3
"""Make a ROS 2 bag's metadata.yaml readable by Humble's rosbag2 (ros2 bag play, rosbag2_py): bags from Jazzy or the
rosbags library (version 9) list each topic's offered_qos_profiles as YAML maps with names (reliability: reliable),
which Humble's parser can't read ("yaml-cpp: bad conversion"); Humble wants them as one string with its enum numbers.
The .mcap/.db3 files are unchanged (they hold the messages). The original is kept as metadata.yaml.orig.

  humble_metadata.py BAG_FOLDER [-n]      -n: print the new metadata.yaml, change nothing
"""
import os
import shutil
import sys

import yaml

ENUMS = {"history": {"system_default": 0, "keep_last": 1, "keep_all": 2, "unknown": 3},
         "reliability": {"system_default": 0, "reliable": 1, "best_effort": 2, "unknown": 3, "best_available": 0},
         "durability": {"system_default": 0, "transient_local": 1, "volatile": 2, "unknown": 3, "best_available": 0},
         "liveliness": {"system_default": 0, "automatic": 1, "manual_by_topic": 3, "unknown": 4, "best_available": 0}}


def humble_qos(profiles):
    """Humble's offered_qos_profiles string of a list of profiles (maps), or the string as it is"""
    if isinstance(profiles, str) or profiles is None:
        return profiles or ""
    out = []
    for p in profiles:
        q = dict(p)
        for key, names in ENUMS.items():
            if isinstance(q.get(key), str):
                q[key] = names[q[key]]
        out.append(q)
    return yaml.safe_dump(out, default_flow_style=False, sort_keys=False)


def main():
    args = [a for a in sys.argv[1:] if a != "-n"]
    if len(args) != 1:
        sys.exit(__doc__)
    path = os.path.join(args[0], "metadata.yaml")
    info = yaml.safe_load(open(path))
    b = info["rosbag2_bagfile_information"]
    if b.get("version", 0) <= 5 and all(isinstance(t["topic_metadata"].get("offered_qos_profiles", ""), str)
                                        for t in b["topics_with_message_count"]):
        print("%s is readable by Humble already (version %s)" % (path, b.get("version")))
        return
    b["version"] = 5  # Humble's
    for key in ("custom_data", "ros_distro"):
        b.pop(key, None)
    for t in b["topics_with_message_count"]:
        md = t["topic_metadata"]
        md["offered_qos_profiles"] = humble_qos(md.get("offered_qos_profiles"))
        md.pop("type_description_hash", None)
    text = yaml.safe_dump(info, default_flow_style=False, sort_keys=False)
    if "-n" in sys.argv:
        print(text)
        return
    if not os.path.exists(path + ".orig"):
        shutil.copyfile(path, path + ".orig")
    with open(path, "w") as f:
        f.write(text)
    print("wrote %s (Humble, version 5); the original is %s.orig" % (path, path))


if __name__ == "__main__":
    main()
