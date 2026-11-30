"""Publish a single confirmed-load destination on the existing AMR topic."""
import sys
import time

import rclpy
from rclpy.duration import Duration
from std_msgs.msg import Int32


def main():
    lab = int(sys.argv[1])
    if lab not in (1, 2):
        raise ValueError("Expected LabA (1) or LabB (2)")
    rclpy.init(args=[])
    node = rclpy.create_node("inspection_amr_dispatch")
    try:
        publisher = node.create_publisher(Int32, "/lab_id", 10)
        deadline = time.monotonic() + 8
        while time.monotonic() < deadline:
            if publisher.get_subscription_count() and any(endpoint.node_name == "sign_goal_listener"
                   for endpoint in node.get_subscriptions_info_by_topic("/lab_id")):
                break
            rclpy.spin_once(node, timeout_sec=.1)
        else:
            raise RuntimeError("sign_goal_listener was not discovered")
        publisher.publish(Int32(data=lab))
        if not publisher.wait_for_all_acked(timeout=Duration(seconds=2)):
            raise RuntimeError("/lab_id was published but delivery was not acknowledged")
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
