"""Request a live inspection, relay the detected goal, and receive it for Isaac Sim."""
import argparse
import json
import math
from pathlib import Path
import time
from uuid import uuid4

import rclpy
from specimen_interfaces.msg import SpecimenResult
from std_msgs.msg import String

TOPIC = "/test/diagonal_pick_goal"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=Path("/tmp/diagonal_transfer_goal.json"))
    args = parser.parse_args()
    if args.output.exists():
        parser.error(f"Use a new output file or remove the previous test result: {args.output}")
    inspection_id = f"diagonal-transfer-{uuid4().hex[:10]}"
    rclpy.init(args=[])
    relay = rclpy.create_node("diagonal_goal_relay")
    receiver = rclpy.create_node("diagonal_goal_receiver")
    requests = relay.create_publisher(String, "/inspection/request", 10)
    goals = relay.create_publisher(String, TOPIC, 10)
    status = {}
    racks = {}
    delivered = []

    def on_result(msg):
        if msg.inspection_id == inspection_id:
            racks[msg.rack_id] = msg

    def on_status(msg):
        try:
            data = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        if data.get("inspection_id") == inspection_id:
            status.update(data)

    def on_goal(msg):
        try:
            goal = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        if isinstance(goal, dict) and goal.get("inspection_id") == inspection_id:
            delivered.append(goal)

    def tick():
        rclpy.spin_once(relay, timeout_sec=.05)
        rclpy.spin_once(receiver, timeout_sec=.05)

    try:
        relay.create_subscription(SpecimenResult, "/inspection/result", on_result, 10)
        relay.create_subscription(String, "/inspection/status", on_status, 10)
        receiver.create_subscription(String, TOPIC, on_goal, 10)
        deadline = time.monotonic() + 12
        while (not requests.get_subscription_count() or not goals.get_subscription_count()
               or not relay.count_publishers("/inspection/result")
               or not relay.count_publishers("/inspection/status")):
            if time.monotonic() >= deadline:
                raise RuntimeError("Could not discover the inspection node or temporary goal subscriber.")
            tick()
        requests.publish(String(data=inspection_id))
        print(f"INSPECTION_REQUEST {inspection_id}", flush=True)

        deadline = time.monotonic() + 35
        while time.monotonic() < deadline:
            tick()
            if status.get("state") in ("ERROR", "REJECTED"):
                raise RuntimeError(str(status))
            if status.get("state") == "DONE" and len(racks) >= status.get("rack_count", 0):
                break
        else:
            raise RuntimeError(f"Inspection did not return a complete result: {status}")

        candidates = []
        for msg in racks.values():
            pos = msg.rack_pose.position
            if (msg.header.frame_id == "world" and msg.result == "OK"
                    and msg.pose_valid and msg.yaw_valid and msg.color_state == "RED_ONLY"
                    and msg.red_count == 12 and math.hypot(pos.x - 1.49, pos.y - 3.12) <= .015
                    and abs((msg.yaw_deg - 45 + 90) % 180 - 90) <= 3):
                candidates.append({
                    "rack_id": msg.rack_id, "world_position": [pos.x, pos.y, pos.z],
                    "yaw_deg": float(msg.yaw_deg), "color_state": msg.color_state,
                })
        if len(candidates) != 1:
            raise RuntimeError(f"Expected one valid 45 degree TargetA with 12 red tubes, got {len(candidates)}.")

        command = {"inspection_id": inspection_id, "frame_id": "world",
                   "destination_xy_m": [1.60, 2.87], "candidates": candidates}
        goals.publish(String(data=json.dumps(command)))
        print(f"TEMP_GOAL_PUBLISHED {TOPIC} {json.dumps(command)}", flush=True)
        deadline = time.monotonic() + 5
        while not delivered and time.monotonic() < deadline:
            tick()
        if not delivered or delivered[0] != command:
            raise RuntimeError("Temporary goal did not arrive intact.")
        scratch = args.output.with_suffix(".pending")
        scratch.write_text(json.dumps(delivered[0], indent=2), encoding="utf-8")
        scratch.replace(args.output)
        print(f"TEMP_GOAL_RECEIVED {inspection_id} {args.output}", flush=True)
    finally:
        receiver.destroy_node()
        relay.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
