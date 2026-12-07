"""Print and record ROS 2 integration messages without publishing commands."""

import argparse
import json
from datetime import datetime, timezone
from pathlib import Path

from integration_v2 import COMMAND, EVENT, NAV_REQUEST, NAV_STATUS

STRING_TOPICS = (COMMAND, EVENT, NAV_REQUEST, NAV_STATUS, "/hospital/handoff/status", "/conveyor_sort/vision/request",
                 "/conveyor_sort/belt/stop", "/conveyor_sort/belt/status", "/conveyor_sort/vision/result",
                 "/conveyor_sort/sort/status", "/inspection/request", "/specimen/inspection/complete")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--log-dir", type=Path,
                        default=Path(__file__).resolve().parents[1] / "hospital" / "integration_v2_logs")
    args = parser.parse_args()
    import rclpy
    from std_msgs.msg import Bool, Int32, String

    args.log_dir.mkdir(parents=True, exist_ok=True)
    stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S.%fZ")
    path = args.log_dir / f"topics-{stamp}.jsonl"
    rclpy.init()
    node = rclpy.create_node("hospital_integration_monitor")
    print(f"[monitor] logging to {path}", flush=True)
    try:
        with path.open("x", encoding="utf-8") as records:
            def receive(msg, topic):
                try:
                    payload = json.loads(msg.data) if isinstance(msg.data, str) else msg.data
                except ValueError:
                    payload = msg.data
                row = {"received_at": datetime.now(timezone.utc).isoformat(),
                       "topic": topic, "payload": payload}
                line = json.dumps(row, ensure_ascii=False)
                print(line, flush=True)
                records.write(line + "\n")
                records.flush()

            for msg_type, topic in [(String, name) for name in STRING_TOPICS] + [
                (Int32, "/lab_id"), (Bool, "/call_room")
            ]:
                node.create_subscription(msg_type, topic, lambda msg, t=topic: receive(msg, t), 10)
            rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
