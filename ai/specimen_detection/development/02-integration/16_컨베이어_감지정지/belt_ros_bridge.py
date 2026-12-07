"""Bridge ROS 2 stop requests to the running simulator on the same PC."""
import argparse
from pathlib import Path
import re

import rclpy
from std_msgs.msg import String


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("state_dir", type=Path)
    args = ap.parse_args()
    folder = args.state_dir
    if not (folder / "ready").is_file():
        raise RuntimeError("Start the conveyor test scene first.")
    rclpy.init()
    node = rclpy.create_node("conveyor_stop_bridge")
    publisher = node.create_publisher(String, "/conveyor/stop_applied", 10)
    pending = None

    def request(msg):
        nonlocal pending
        if pending is not None or (folder / "applied").exists() or not re.fullmatch(r"[0-9a-f]{12}", msg.data):
            return
        tmp = folder / ".request"
        tmp.write_text(msg.data)
        tmp.replace(folder / "request")
        pending = msg.data
        print(f"BELT_STOP_RECEIVED {pending}", flush=True)

    def poll():
        nonlocal pending
        path = folder / "applied"
        if pending and path.is_file() and path.read_text() == pending:
            publisher.publish(String(data=pending))
            print(f"BELT_STOP_APPLIED {pending}", flush=True)
            pending = None

    try:
        node.create_subscription(String, "/conveyor/stop_request", request, 10)
        node.create_timer(.05, poll)
        print("BELT_BRIDGE_READY", flush=True)
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
