"""Request one inspection and return the matching red TargetA pose as JSON."""
import json
import math
import sys
import time

import rclpy
from specimen_interfaces.msg import SpecimenResult
from std_msgs.msg import String


def main():
    inspection_id = sys.argv[1]
    rclpy.init(args=[])
    node = rclpy.create_node("target_a_integration_client")
    candidates = []
    status = {}
    observed = []

    def on_result(msg):
        if msg.inspection_id != inspection_id:
            return
        p = msg.rack_pose.position
        error_mm = 1000 * math.hypot(p.x - 1.49, p.y - 3.12)
        yaw_error = abs((msg.yaw_deg - 90 + 90) % 180 - 90)
        observed.append(dict(
            rack_id=msg.rack_id, frame_id=msg.header.frame_id, x=p.x, y=p.y,
            xy_error_mm=round(error_mm, 2), yaw=msg.yaw_deg,
            pose_valid=msg.pose_valid, yaw_valid=msg.yaw_valid,
            result=msg.result, color=msg.color_state, red=msg.red_count,
            blue=msg.blue_count, empty=msg.empty_count, unknown=msg.unknown_count,
        ))
        if (msg.header.frame_id == "world" and msg.result == "OK" and msg.pose_valid
                and msg.yaw_valid and msg.color_state == "RED_ONLY" and msg.red_count == 12
                and error_mm <= 10 and yaw_error <= 3):
            candidates.append({"x": p.x, "y": p.y, "yaw_deg": msg.yaw_deg})

    def on_status(msg):
        value = json.loads(msg.data)
        if value.get("inspection_id") == inspection_id:
            status.update(value)

    try:
        node.create_subscription(SpecimenResult, "/inspection/result", on_result, 10)
        node.create_subscription(String, "/inspection/status", on_status, 10)
        publisher = node.create_publisher(String, "/inspection/request", 10)
        deadline = time.monotonic() + 12
        while (not publisher.get_subscription_count()
               or not node.count_publishers("/inspection/result")
               or not node.count_publishers("/inspection/status")):
            if time.monotonic() >= deadline:
                raise RuntimeError("Inspection node or result/status publishers were not discovered")
            rclpy.spin_once(node, timeout_sec=0.1)
        publisher.publish(String(data=inspection_id))
        deadline = time.monotonic() + 30
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            if status.get("state") in ("ERROR", "REJECTED"):
                raise RuntimeError(str(status))
            if status.get("state") == "DONE":
                if len(observed) < status.get("rack_count", 0):
                    continue
                break
        if len(candidates) != 1 or status.get("state") != "DONE" or len(observed) != status.get("rack_count"):
            diagnostic = {"status": status, "eligible": len(candidates), "observed": observed}
            report = "/tmp/target_a_inspection_diagnostic.json"
            with open(report, "w", encoding="utf-8") as stream:
                json.dump(diagnostic, stream, indent=2)
            nearest = min(observed, key=lambda r: r["xy_error_mm"], default=None)
            raise RuntimeError(f"No unique eligible TargetA: nearest={nearest}; report={report}")
        print(json.dumps(candidates[0]), flush=True)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
