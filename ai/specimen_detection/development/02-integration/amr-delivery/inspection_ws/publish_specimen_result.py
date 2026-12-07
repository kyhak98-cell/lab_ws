"""Replay one saved inspection frame to check the ROS2 topic contract."""

import argparse
import json
import math
from pathlib import Path
import time

import rclpy
from rclpy.duration import Duration
from specimen_interfaces.msg import SpecimenResult


def make_message(frame, rack, inspection_id, stamp):
    msg = SpecimenResult()
    msg.header.stamp = stamp
    msg.header.frame_id = frame["frame_id"]
    msg.inspection_id = inspection_id
    msg.camera_id = frame["camera_id"]
    msg.rack_id = str(rack["rack_id"])
    msg.slot_states = rack["slot_states"]
    for field in (
        "rack_class_id", "rack_class", "slot_numbering", "pose_valid", "yaw_valid",
        "yaw_period_deg", "red_count", "blue_count", "total_count", "empty_count",
        "unknown_count", "capacity", "fill_state", "color_state",
        "fill_ratio_valid", "result",
    ):
        setattr(msg, field, rack[field])

    position = rack["world_position"]
    if position is not None:
        msg.rack_pose.position.x = float(position["x"])
        msg.rack_pose.position.y = float(position["y"])
        msg.rack_pose.position.z = float(position["z"])

    msg.rack_pose.orientation.w = 1.0
    if msg.yaw_valid:
        yaw = float(rack["yaw_rad"])
        msg.yaw_deg = float(rack["yaw_deg"])
        msg.yaw_rad = yaw
        msg.rack_pose.orientation.z = math.sin(yaw / 2)
        msg.rack_pose.orientation.w = math.cos(yaw / 2)

    if msg.fill_ratio_valid:
        msg.fill_ratio = float(rack["fill_ratio"])
    if rack.get("ambiguous_tube_match"):
        msg.reason = "AMBIGUOUS_TUBE_MATCH"
    elif not msg.yaw_valid:
        msg.reason = "YAW_UNAVAILABLE"
    elif msg.unknown_count:
        msg.reason = "UNCONFIRMED_SLOTS"
    return msg


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("frame", type=Path, help="One frame_*_result.json file")
    parser.add_argument("--topic", default="/inspection/result")
    parser.add_argument("--inspection-id")
    args = parser.parse_args()
    frame = json.loads(args.frame.read_text(encoding="utf-8"))
    if not frame["racks"]:
        parser.error("The selected frame contains no racks")

    rclpy.init()
    node = rclpy.create_node("specimen_result_replay")
    try:
        publisher = node.create_publisher(SpecimenResult, args.topic, 10)
        deadline = time.monotonic() + 10
        while publisher.get_subscription_count() == 0 and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        if publisher.get_subscription_count() == 0:
            raise SystemExit(f"No subscriber on {args.topic} within 10 seconds")
        stamp = node.get_clock().now().to_msg()
        inspection_id = args.inspection_id or f"replay-{args.frame.stem}-{stamp.sec}-{stamp.nanosec}"
        messages = [make_message(frame, rack, inspection_id, stamp) for rack in frame["racks"]]
        for message in messages:
            publisher.publish(message)
        publisher.wait_for_all_acked(timeout=Duration(seconds=2))
        node.get_logger().info(f"Published {len(messages)} rack results on {args.topic}")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
