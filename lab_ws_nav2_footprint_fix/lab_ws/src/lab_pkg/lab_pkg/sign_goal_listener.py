"""Dispatch navigation goals from lab IDs and room calls."""

import math

import rclpy
from action_msgs.msg import GoalStatus
from std_msgs.msg import Bool, Int32

from lab_pkg.send_goal import GoalNode

LAB_BY_ID = {1: "LabA", 2: "LabB"}


class SignGoalListener(GoalNode):
    """Handle one topic-triggered mission at a time."""

    def __init__(self):
        super().__init__("sign_goal_listener")
        self.pending_stop = None
        self.active_stop = None
        self.create_subscription(Int32, "/lab_id", self.on_lab_id, 10)
        self.create_subscription(Bool, "/call_room", self.on_call_room, 10)
        self.create_timer(0.2, self.dispatch_pending_goal)
        self.get_logger().info(
            "Listening on /lab_id (Int32): 1 = LabA, 2 = LabB; "
            "/call_room (Bool): true = Room"
        )

    def on_lab_id(self, msg):
        stop = LAB_BY_ID.get(msg.data)
        if stop is None:
            self.get_logger().warn(f"Ignoring unsupported lab_id {msg.data}; expected 1 or 2")
            return
        self.request_stop(stop)

    def on_call_room(self, msg):
        if msg.data:
            self.request_stop("Room")

    def request_stop(self, stop):
        busy_stop = self.active_stop or self.pending_stop
        if busy_stop:
            self.get_logger().warn(f"Ignoring {stop} trigger while {busy_stop} is pending or active")
            return
        self.pending_stop = stop
        self.dispatch_pending_goal()

    def dispatch_pending_goal(self):
        if self.pending_stop is None or not self.client.server_is_ready():
            return
        stop = self.pending_stop
        self.pending_stop = None
        try:
            yaw_deg = math.nan
            target = self.station_target(stop, yaw_deg)
            self.active_stop = stop
            future = self.submit_goal(*target)
            future.add_done_callback(self.on_goal_response)
        except Exception as error:
            self.get_logger().error(f"Cannot send {stop} goal: {error}")
            self.active_stop = None

    def on_goal_response(self, future):
        try:
            handle = future.result()
            if handle.accepted:
                handle.get_result_async().add_done_callback(self.on_result)
                return
            self.get_logger().error(f"Goal rejected for {self.active_stop}")
        except Exception as error:
            self.get_logger().error(f"Goal response failed for {self.active_stop}: {error}")
        self.active_stop = None

    def on_result(self, future):
        stop = self.active_stop
        try:
            response = future.result()
            if response.status == GoalStatus.STATUS_SUCCEEDED:
                self.get_logger().info(f"ARRIVED at {stop}")
            else:
                result = response.result
                self.get_logger().error(
                    f"{stop} failed (status={response.status}, error_code={result.error_code}): "
                    f"{result.error_msg}"
                )
        except Exception as error:
            self.get_logger().error(f"Could not get the result for {stop}: {error}")
        finally:
            self.active_stop = None


def main():
    rclpy.init()
    node = None
    try:
        node = SignGoalListener()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
