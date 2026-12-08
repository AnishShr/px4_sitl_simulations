#!/usr/bin/env python3
"""Reading ROS 2 bags (a folder with metadata.yaml; MCAP or sqlite3) with rosbag2_py, for the config writers.

  bag_tools.py BAG [TOPIC ...]   prints the bag's topics and types, and the first message's stamp of each TOPIC

Messages are deserialized with the message packages installed here (sensor_msgs, tf2_msgs, ...); topics of packages
that aren't (px4_msgs, realsense2_camera_msgs) are never read, so they don't matter.
"""
import os
import sys

import yaml


def bag_folder(path):
    """The bag's folder: `path` itself, or the folder of a .mcap/.db3 file in it"""
    path = os.path.abspath(path.rstrip("/"))
    if os.path.isfile(path):
        path = os.path.dirname(path)
    if not os.path.isfile(os.path.join(path, "metadata.yaml")):
        raise FileNotFoundError("%s is not a ROS 2 bag (no metadata.yaml)" % path)
    return path


def bag_name(path):
    """The bag's name: its folder's name"""
    return os.path.basename(bag_folder(path))


def info(path):
    """The bag's metadata.yaml (rosbag2_bagfile_information)"""
    with open(os.path.join(bag_folder(path), "metadata.yaml")) as f:
        return yaml.safe_load(f)["rosbag2_bagfile_information"]


def storage_id(path):
    return info(path)["storage_identifier"]


def start_time(path):
    """The stamp of the bag's first message, in seconds"""
    return info(path)["starting_time"]["nanoseconds_since_epoch"] * 1e-9


def topic_types(path):
    """{topic: type} of the bag, e.g. {"/camera/imu": "sensor_msgs/msg/Imu"}"""
    return {t["topic_metadata"]["name"]: t["topic_metadata"]["type"] for t in info(path)["topics_with_message_count"]}


def first_messages(path, topics):
    """{topic: [messages]} for each of `topics` (all in the bag; check with topic_types first): read from the start
    until every topic has had one message, so each list holds that first message and any more of the same topics read
    before the last topic's first one (e.g. /tf_static, which a bag has at its start)."""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    folder = bag_folder(path)
    types = topic_types(folder)
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=folder, storage_id=storage_id(folder)),
                rosbag2_py.ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"))
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(topics)))
    classes = {t: get_message(types[t]) for t in topics}
    found = {t: [] for t in topics}
    while reader.has_next() and not all(found.values()):
        topic, data, _ = reader.read_next()
        found[topic].append(deserialize_message(data, classes[topic]))
    return found


def all_messages(path, topic):
    """[messages] of `topic` (in the bag; check with topic_types first) in the whole bag, e.g. /tf_static: a recorder
    gets each latched publisher's message when it finds that publisher, which can be after the streams have started"""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    folder = bag_folder(path)
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=folder, storage_id=storage_id(folder)),
                rosbag2_py.ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"))
    reader.set_filter(rosbag2_py.StorageFilter(topics=[topic]))
    cls = get_message(topic_types(folder)[topic])
    found = []
    while reader.has_next():
        found.append(deserialize_message(reader.read_next()[1], cls))
    return found


def main():
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    types = topic_types(sys.argv[1])
    for t in sorted(types):
        print("%-45s %s" % (t, types[t]))
    topics = [t for t in sys.argv[2:] if t in types]
    for t, msgs in first_messages(sys.argv[1], topics).items():
        stamp = getattr(getattr(msgs[0], "header", None), "stamp", None) if msgs else None
        print("first %s: %s" % (t, "%d.%09d" % (stamp.sec, stamp.nanosec) if stamp else "(no header)"))


if __name__ == "__main__":
    main()
