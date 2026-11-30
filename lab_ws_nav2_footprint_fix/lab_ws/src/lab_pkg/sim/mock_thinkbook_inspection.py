"""Simulate the ThinkBook response for the integrated TargetA mission."""
import json
import math

import rclpy
from rclpy.node import Node
from specimen_interfaces.msg import SpecimenResult
from std_msgs.msg import String


class MockInspection(Node):
    def __init__(self):
        super().__init__("mock_thinkbook_inspection")
        self.result_pub = self.create_publisher(SpecimenResult, "/inspection/result", 10)
        self.status_pub = self.create_publisher(String, "/inspection/status", 10)
        self.create_subscription(String, "/inspection/request", self.on_request, 10)
        self.get_logger().info("MOCK ready for target-a inspection requests")

    def on_request(self, request):
        inspection_id = request.data
        if not inspection_id.startswith("target-a-"):
            return
        result = SpecimenResult()
        result.header.frame_id = "world"
        result.header.stamp = self.get_clock().now().to_msg()
        result.inspection_id = inspection_id
        result.camera_id = "collection_cctv"
        result.rack_id = "TargetA"
        result.rack_class_id = SpecimenResult.FULL_SINGLE
        result.rack_class = "FULL_SINGLE"
        result.slot_states = [SpecimenResult.SLOT_RED] * 12
        result.rack_pose.position.x = 1.49
        result.rack_pose.position.y = 3.12
        result.rack_pose.position.z = .7502
        result.rack_pose.orientation.z = math.sqrt(.5)
        result.rack_pose.orientation.w = math.sqrt(.5)
        result.pose_valid = result.yaw_valid = True
        result.yaw_deg = 90.
        result.yaw_rad = math.pi / 2
        result.yaw_period_deg = 180
        result.red_count = result.total_count = result.capacity = 12
        result.fill_state = "FULL"
        result.color_state = "RED_ONLY"
        result.fill_ratio = 1.
        result.fill_ratio_valid = True
        result.result = "OK"
        result.reason = "Simulated inspection result for integration testing"
        self.result_pub.publish(result)
        self.status_pub.publish(String(data=json.dumps({
            "inspection_id": inspection_id, "state": "DONE", "rack_count": 1,
        })))
        self.get_logger().info(f"MOCK {inspection_id}: OK, 12 red tubes")


def main():
    rclpy.init()
    node = MockInspection()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
