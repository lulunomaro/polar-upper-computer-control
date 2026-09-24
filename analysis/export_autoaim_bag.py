"""Export gimbal state, aim and diagnostics from a ROS 2 MCAP bag.

Run inside the ROS container: python3 export_autoaim_bag.py BAG_DIR OUTPUT_PREFIX
"""

import csv
import sys
from contextlib import ExitStack
from pathlib import Path

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


bag = Path(sys.argv[1])
prefix = Path(sys.argv[2])
reader = rosbag2_py.SequentialReader()
reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id="mcap"),
            rosbag2_py.ConverterOptions(input_serialization_format="cdr",
                                        output_serialization_format="cdr"))
types = {info.name: get_message(info.type) for info in reader.get_all_topics_and_types()}
topics = {
    "/sentry/gimbal/state": ("state", ("bag_ns", "ros_stamp_ns", "yaw", "pitch",
        "yaw_velocity", "pitch_velocity", "ref_yaw", "ref_pitch", "aim_mode",
        "mode", "output_enabled", "output_active")),
    "/sentry/autoaim_out": ("aim", ("bag_ns", "dx", "dy", "dz", "ctrl", "shoot")),
    "/sentry/autoaim_bridge_diagnostics": ("diagnostics", ("bag_ns", "mono_sec",
        "branch", "cmd_yaw", "cmd_pitch", "control", "att_age", "state_age")),
    "/sentry/gimbal/motor_commands": ("motor", ("bag_ns", "yaw_torque_nm",
        "pitch_torque_nm")),
    "/sentry/command": ("command", ("bag_ns", "ros_stamp_ns", "yaw", "pitch",
        "valid", "tracking", "fire", "take_over")),
    "/autoaim/origin_armors": ("origin_armors", ("bag_ns", "marker_count")),
    "/autoaim/visible_armors": ("visible_armors", ("bag_ns", "marker_count")),
}
with ExitStack() as stack:
    writers = {}
    for topic, (name, header) in topics.items():
        if topic not in types:
            continue
        path = prefix.with_name(prefix.name + "_" + name + ".csv")
        writer = csv.writer(stack.enter_context(path.open("w", newline="")))
        writer.writerow(header)
        writers[topic] = writer
    counts = {name: 0 for name, _ in topics.values()}
    while reader.has_next():
        topic, data, stamp = reader.read_next()
        if topic not in writers:
            continue
        msg = deserialize_message(data, types[topic])
        if topic == "/sentry/gimbal/state":
            ros_ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
            row = (stamp, ros_ns, msg.yaw, msg.pitch, msg.yaw_velocity,
                         msg.pitch_velocity, msg.ref_yaw, msg.ref_pitch, msg.aim_mode,
                         msg.mode, int(msg.output_enabled), int(msg.output_active))
        elif topic == "/sentry/autoaim_out":
            row = (stamp, *msg.data[:5])
        elif topic == "/sentry/autoaim_bridge_diagnostics":
            row = (stamp, *msg.data[:7])
        elif topic == "/sentry/gimbal/motor_commands":
            torque = {(m.motor_type, m.motor_id): m.control_torque for m in msg.commands}
            row = (stamp, torque.get((2, 1)), torque.get((2, 2)))
        elif topic == "/sentry/command":
            ros_ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
            row = (stamp, ros_ns, msg.gimbal_yaw, msg.gimbal_pitch,
                   int(msg.gimbal_valid), int(msg.tracking), msg.fire, int(msg.take_over))
        else:
            row = (stamp, len(msg.markers))
        writers[topic].writerow(row)
        counts[topics[topic][0]] += 1
print(counts)
