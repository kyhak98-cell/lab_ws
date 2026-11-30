"""Print compact ROS 2 inspection events for screen recording."""
import rclpy
from specimen_interfaces.msg import SpecimenResult
from std_msgs.msg import String
import json


def main():
    rclpy.init()
    node = rclpy.create_node("inspection_demo_monitor")

    def request(message):
        print(f"[REQUEST] {message.data}", flush=True)

    def status(message):
        try:
            data = json.loads(message.data)
        except json.JSONDecodeError:
            return
        state = data.get("state")
        extra = ""
        if state == "DONE":
            extra = f" | racks={data.get('rack_count')}"
        elif state in ("ERROR", "REJECTED"):
            extra = f" | {data.get('reason', '')}"
        print(f"[STATUS]  {data.get('inspection_id')} | {state}{extra}", flush=True)

    def result(message):
        pose = message.rack_pose.position
        position = (f"XY=({pose.x:.6f}, {pose.y:.6f}) m | Yaw={message.yaw_deg:.1f}°"
                    if message.pose_valid and message.yaw_valid else "Pose invalid")
        print(f"[RESULT]  {message.inspection_id} | R{message.rack_id} | "
              f"{message.result} / {message.color_state} | "
              f"RED={message.red_count} BLUE={message.blue_count} UNKNOWN={message.unknown_count}\n"
              f"          {position}", flush=True)

    try:
        node.create_subscription(String, "/inspection/request", request, 10)
        node.create_subscription(String, "/inspection/status", status, 10)
        node.create_subscription(SpecimenResult, "/inspection/result", result, 10)
        print("Watching /inspection/request, /inspection/status, /inspection/result", flush=True)
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
