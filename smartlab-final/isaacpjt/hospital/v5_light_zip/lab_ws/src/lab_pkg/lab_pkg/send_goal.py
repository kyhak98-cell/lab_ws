import math
import os
from hashlib import sha256
from pathlib import Path

import rclpy
import yaml
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node


class GoalNode(Node):

    def __init__(self, node_name):
        super().__init__(node_name)
        default_points = Path(os.environ.get("LAB_POINTS_FILE", str(Path.home()/".ros/lab_pkg/calibrated_points.yaml")))
        points = Path(self.declare_parameter("points_file", str(default_points)).value).expanduser().resolve()
        if not points.is_file():
            raise RuntimeError(f"Calibration missing: {points}. Start Isaac Sim first or pass points_file.")
        points_bytes = points.read_bytes()
        config = yaml.safe_load(points_bytes)["send_goal"]["ros__parameters"]
        self.get_logger().info(f"[calibration] {points} sha256={sha256(points_bytes).hexdigest()}")
        self.stops = config["stops"]
        if "Collection" in self.stops:
            self.stops.setdefault("Room", self.stops["Collection"])
        self.declare_parameter("base_offset_x", config["base_offset_x"])
        self.declare_parameter("base_offset_y", config.get("base_offset_y", 0.0))
        self.client = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.last_print = 0.0

    def station_target(self, stop, yaw_deg):
        if stop not in self.stops:
            raise ValueError(f"Unknown stop {stop!r}. Choose from {', '.join(self.stops)}.")
        x, y, station_yaw = self.stops[stop]
        yaw = station_yaw if math.isnan(yaw_deg) else yaw_deg
        return self.base_target(stop, x, y, yaw)

    def base_target(self, stop, x, y, yaw_deg):
        offset = self.get_parameter("base_offset_x").value
        lateral = self.get_parameter("base_offset_y").value
        yaw = math.radians(yaw_deg)
        return stop, x + offset * math.cos(yaw) - lateral * math.sin(yaw), y + offset * math.sin(yaw) + lateral * math.cos(yaw), yaw

    @staticmethod
    def make_goal(x, y, yaw):
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = "map"
        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        goal.pose.pose.orientation.z = math.sin(yaw / 2)
        goal.pose.pose.orientation.w = math.cos(yaw / 2)
        return goal

    def submit_goal(self, stop, x, y, yaw):
        self.last_print = 0.0
        self.get_logger().info(
            f"Goal {stop}: base_link x={x:.3f} y={y:.3f} yaw={math.degrees(yaw):.1f} deg"
        )
        return self.client.send_goal_async(
            self.make_goal(x, y, yaw), feedback_callback=self.feedback
        )

    def feedback(self, msg):
        fb = msg.feedback
        now = self.get_clock().now().nanoseconds * 1e-9
        if now - self.last_print >= 2.0:
            self.last_print = now
            current = fb.current_pose.pose
            q = current.orientation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))
            self.get_logger().info(
                f"remaining {fb.distance_remaining:.3f} m, recoveries {fb.number_of_recoveries}, "
                f"base_link in {fb.current_pose.header.frame_id}: "
                f"x={current.position.x:.3f} y={current.position.y:.3f} "
                f"yaw={math.degrees(yaw):.1f} deg"
            )


class SendGoal(GoalNode):
    def __init__(self):
        super().__init__("send_goal")
        self.declare_parameter("stop", "LabA")
        self.declare_parameter("x", float("nan"))
        self.declare_parameter("y", float("nan"))
        self.declare_parameter("yaw_deg", float("nan"))

    def target(self):
        stop = self.get_parameter("stop").value
        px, py, pyaw = (self.get_parameter(n).value for n in ("x", "y", "yaw_deg"))
        if math.isnan(px) and math.isnan(py):
            return self.station_target(stop, pyaw)
        if math.isfinite(px) and math.isfinite(py):
            return self.base_target("custom", px, py, 90.0 if math.isnan(pyaw) else pyaw)
        raise ValueError("A custom goal requires both finite x and y coordinates.")

    def run(self):
        try:
            target = self.target()
        except ValueError as error:
            self.get_logger().error(str(error))
            return 1
        stop = target[0]
        self.get_logger().info("Waiting for navigate_to_pose ...")
        self.client.wait_for_server()
        start = self.get_clock().now()
        send = self.submit_goal(*target)
        rclpy.spin_until_future_complete(self, send)
        handle = send.result()
        if not handle.accepted:
            self.get_logger().error("Goal rejected")
            return 1
        res = handle.get_result_async()
        rclpy.spin_until_future_complete(self, res)
        dt = (self.get_clock().now() - start).nanoseconds * 1e-9
        time_basis = "sim time" if self.get_parameter("use_sim_time").value else "wall time"
        status = res.result().status
        if status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info(f"ARRIVED at {stop} in {dt:.1f} s ({time_basis})")
            return 0
        self.get_logger().error(f"Navigation ended with status {status} after {dt:.1f} s ({time_basis})")
        return 1


def main():
    rclpy.init()
    node = None
    try:
        node = SendGoal()
        code = node.run()
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
    raise SystemExit(code)


if __name__ == "__main__":
    main()
