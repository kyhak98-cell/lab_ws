import json
import math
import time
from collections import deque

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.clock import Clock, ClockType
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Bool, Int32, String
from std_srvs.srv import SetBool, Trigger

from lab_pkg.send_goal import GoalNode

LAB_BY_ID = {1: "LabA", 2: "LabB"}
RESULT_SERVICES = {
    "emergency_stop": "/web/amr/emergency_stop_result",
    "emergency_resume": "/web/amr/emergency_resume_result",
    "call_room": "/web/amr/call_room_result",
    "call_room_arrival": "/web/amr/call_room_arrival_result",
}


class SignGoalListener(GoalNode):

    def __init__(self):
        super().__init__("sign_goal_listener")
        self.pending_stop = None
        self.pending_deadline = None
        self.active_stop = None
        self.goal_handle = None
        self.cancel_requested = False
        self.paused_stop = None
        self.switching_room = False
        self.estop = False
        self.resume_requested = False
        self.resuming_goal = False
        self.uncertain_goal = False
        self.stop_confirmed = False
        self.stop_deadline = None
        self.resume_deadline = None
        self.last_odom = None
        self.last_odom_stamp = None
        self.stationary_samples = 0
        self.last_input = None
        self.navigation_state = "IDLE"
        self.arrival_count = 0
        self.last_arrival = None
        self.results = {}
        self.sequence = 0
        self.outbox = deque(maxlen=64)
        self.delivery = None
        self.result_clients = {key: self.create_client(SetBool, name)
                               for key, name in RESULT_SERVICES.items()}
        self.mission = None
        self.mission_status = self.create_publisher(String, "/hospital/amr/mission_status", 10)
        self.create_subscription(String, "/hospital/amr/mission_request", self.on_mission, 10)
        self.vel_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.create_subscription(Twist, "/cmd_vel_guard_input", self.on_velocity, 1)
        self.create_subscription(Odometry, "/chassis/odom", self.on_odom,
                                 qos_profile_sensor_data)
        self.create_subscription(Int32, "/lab_id", self.on_lab_id, 10)
        self.create_subscription(Bool, "/call_room", self.on_call_room, 10)
        self.create_subscription(Bool, "/amr/emergency_stop", self.on_emergency, 10)
        self.create_service(Trigger, "/amr/web_status", self.on_status)
        self.wall_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(0.05, self.tick, clock=self.wall_clock)
        self.get_logger().info(
            "Listening: /lab_id (1=LabA, 2=LabB), /call_room (true=Room), "
            "/amr/emergency_stop (true=STOP, false=RESUME)"
        )

    def on_mission(self, msg):
        try:
            payload = json.loads(msg.data)
            job, stop = payload["job"], payload["stop"]
        except (TypeError, ValueError, KeyError):
            return
        if stop not in ("LabA", "Room") or not isinstance(job, str) or not job:
            return
        if self.mission == (job, stop):
            return
        if (self.mission or self.estop or self.uncertain_goal or self.active_stop
                or self.pending_stop or self.paused_stop):
            self.publish_mission(job, stop, "failed")
            return
        self.mission = (job, stop)
        self.request_stop(stop)

    def publish_mission(self, job, stop, status):
        self.mission_status.publish(String(data=json.dumps(
            {"job": job, "stop": stop, "status": status})))

    def finish_mission(self, stop, status):
        if self.mission is not None and self.mission[1] == stop:
            job, _ = self.mission
            self.mission = None
            self.publish_mission(job, stop, status)

    def zero(self):
        self.vel_pub.publish(Twist())

    def on_velocity(self, msg):
        if self.estop or self.switching_room:
            self.zero()
            return
        self.last_input = time.monotonic()
        self.vel_pub.publish(msg)

    def on_odom(self, msg):
        stamp = (msg.header.stamp.sec, msg.header.stamp.nanosec)
        if stamp == self.last_odom_stamp:
            return
        self.last_odom_stamp = stamp
        self.last_odom = time.monotonic()
        v, w = msg.twist.twist.linear, msg.twist.twist.angular
        stationary = math.hypot(v.x, v.y) <= 0.01 and abs(w.z) <= 0.02
        self.stationary_samples = self.stationary_samples + 1 if stationary else 0

    def stationary(self):
        return (self.last_odom is not None and time.monotonic() - self.last_odom <= 0.5
                and self.stationary_samples >= 2)

    def report(self, kind, success, message):
        self.sequence += 1
        event = dict(sequence=self.sequence, success=bool(success), message=message,
                     delivery="pending")
        self.results[kind] = event
        if len(self.outbox) == self.outbox.maxlen:
            _, dropped, _ = self.outbox.popleft()
            dropped["delivery"] = "queue_full"
        self.outbox.append((kind, event, time.monotonic() + 10.0))
        self.get_logger().info(f"WEB RESULT {kind}: {success} {message}")

    def on_status(self, request, response):
        response.success = True
        response.message = json.dumps(dict(
            emergency_stop=self.estop, stop_confirmed=self.estop and self.stationary(),
            resume_pending=self.resume_requested or self.resuming_goal,
            arrival_count=self.arrival_count, last_arrival=self.last_arrival,
            navigation_state=self.navigation_state, active_stop=self.active_stop,
            pending_stop=self.pending_stop, paused_stop=self.paused_stop,
            uncertain_goal=self.uncertain_goal, results=self.results), ensure_ascii=False)
        return response

    def pump_web(self, now):
        if self.delivery is not None:
            future, event, deadline = self.delivery
            if future.done():
                try:
                    event["delivery"] = "acknowledged" if future.result().success else "web_rejected"
                except Exception:
                    event["delivery"] = "error"
                self.delivery = None
            elif now >= deadline:
                future.cancel()
                event["delivery"] = "ack_timeout"
                self.delivery = None
        while self.delivery is None and self.outbox:
            kind, event, deadline = self.outbox[0]
            if now >= deadline:
                self.outbox.popleft()
                event["delivery"] = "web_unavailable"
                self.get_logger().warn(f"Web service not available: {RESULT_SERVICES[kind]}")
                continue
            client = self.result_clients[kind]
            if not client.service_is_ready():
                return
            self.outbox.popleft()
            req = SetBool.Request()
            req.data = event["success"]
            try:
                self.delivery = (client.call_async(req), event, now + 5.0)
            except Exception:
                event["delivery"] = "error"

    def on_emergency(self, msg):
        if msg.data:
            if self.estop and not (self.resume_requested or self.resuming_goal):
                self.zero()
                return
            if self.resume_requested or self.resuming_goal:
                self.report("emergency_resume", False, "Resume interrupted by STOP")
            self.estop = True
            self.resume_requested = False
            self.resuming_goal = False
            self.resume_deadline = None
            self.paused_stop = self.pending_stop or self.paused_stop or self.active_stop
            self.switching_room = False
            self.pending_stop = None
            self.pending_deadline = None
            self.last_input = None
            self.stop_confirmed = False
            self.stationary_samples = 0
            self.stop_deadline = time.monotonic() + 5.0
            self.navigation_state = "EMERGENCY_STOPPING"
            self.zero()
            self.cancel_active()
        else:
            if not self.estop:
                self.report("emergency_resume", True, "Already enabled")
                return
            if self.resume_requested or self.resuming_goal:
                return
            self.resume_requested = True
            self.resume_deadline = time.monotonic() + 15.0
            self.navigation_state = "RESUME_PENDING"

    def cancel_active(self):
        if self.goal_handle is None or self.cancel_requested:
            return
        self.cancel_requested = True
        try:
            future = self.goal_handle.cancel_goal_async()
            future.add_done_callback(self.on_cancel_response)
        except Exception as error:
            self.get_logger().error(f"Cancel request failed: {error}; gate remains closed")

    def on_cancel_response(self, future):
        try:
            if not future.result().goals_canceling:
                self.get_logger().warn("Cancel not accepted; waiting for terminal action result")
        except Exception as error:
            self.get_logger().error(f"Cancel response failed: {error}")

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
        if stop == "Room":
            self.request_room()
            return
        busy_stop = self.active_stop or self.pending_stop or self.paused_stop
        if self.estop or self.uncertain_goal or busy_stop:
            self.get_logger().warn(f"Ignoring {stop} trigger: stopped or busy ({busy_stop})")
            return
        self.pending_stop = stop
        self.pending_deadline = None
        self.navigation_state = "PENDING"
        self.dispatch_pending_goal()

    def request_room(self):
        if self.uncertain_goal:
            self.report("call_room", False, "Rejected: action state uncertain")
            return
        if self.estop:
            if self.resuming_goal and self.active_stop != "Room":
                self.resuming_goal = False
                self.cancel_active()
            self.paused_stop = "Room"
            self.report("call_room", True, "Room queued until explicit resume")
            return
        if self.active_stop == "Room" or self.pending_stop == "Room":
            self.report("call_room", True, "Room call already active")
            return
        self.pending_stop = "Room"
        self.pending_deadline = time.monotonic() + 15.0
        self.navigation_state = "SWITCHING_TO_ROOM" if self.active_stop else "PENDING"
        self.report("call_room", True, "Room call accepted")
        if self.active_stop is not None:
            self.switching_room = True
            self.last_input = None
            self.zero()
            self.cancel_active()
        else:
            self.dispatch_pending_goal()

    def dispatch_pending_goal(self):
        if (self.estop or self.uncertain_goal or self.active_stop is not None
                or self.pending_stop is None or not self.client.server_is_ready()):
            return
        stop = self.pending_stop
        self.pending_stop = None
        self.pending_deadline = None
        self.send_station(stop)

    def send_station(self, stop):
        try:
            target = self.station_target(stop, math.nan)
            self.active_stop = stop
            self.goal_handle = None
            self.cancel_requested = False
            self.navigation_state = "RESUMING" if self.resuming_goal else "NAVIGATING"
            self.submit_goal(*target).add_done_callback(self.on_goal_response)
        except Exception as error:
            self.active_stop = None
            self.fail_goal(stop, f"Cannot send goal: {error}")

    def fail_goal(self, stop, message):
        if not self.estop or self.resuming_goal:
            self.finish_mission(stop, "failed")
        self.get_logger().error(f"{stop}: {message}")
        if self.resuming_goal:
            self.fail_resume(message)
            if stop == "Room":
                self.report("call_room_arrival", False, message)
        elif not self.estop:
            if self.pending_stop == "Room" and stop != "Room":
                self.dispatch_pending_goal()
                return
            self.switching_room = False
            self.navigation_state = "FAILED"
            if stop == "Room":
                self.report("call_room_arrival", False, message)

    def on_goal_response(self, future):
        stop = self.active_stop
        try:
            handle = future.result()
        except Exception as error:
            self.uncertain_goal = True
            self.estop = True
            self.paused_stop = self.pending_stop or self.paused_stop or stop
            self.zero()
            self.active_stop = None
            self.navigation_state = "FAULT"
            self.finish_mission(stop, "failed")
            if self.resuming_goal or self.resume_requested:
                self.fail_resume(f"Goal response uncertain: {error}")
            if stop == "Room" or self.pending_stop == "Room" or self.paused_stop == "Room":
                self.report("call_room_arrival", False, f"Goal response uncertain: {error}")
            return
        if not handle.accepted:
            self.active_stop = None
            self.fail_goal(stop, "Nav2 goal rejected")
            return
        self.goal_handle = handle
        try:
            handle.get_result_async().add_done_callback(self.on_result)
        except Exception as error:
            self.uncertain_goal = True
            self.estop = True
            self.paused_stop = self.pending_stop or self.paused_stop or stop
            self.navigation_state = "FAULT"
            self.zero()
            self.cancel_active()
            if self.resume_requested or self.resuming_goal:
                self.fail_resume(f"Cannot monitor action result: {error}")
            if stop == "Room" or self.pending_stop == "Room" or self.paused_stop == "Room":
                self.report("call_room_arrival", False, f"Cannot monitor action result: {error}")
            return
        if self.estop:
            if self.resuming_goal and self.resume_requested and self.paused_stop == stop:
                self.release_gate("Previous goal accepted again by Nav2")
            else:
                self.cancel_active()
        elif self.pending_stop == "Room" and stop != "Room":
            self.cancel_active()
        elif stop == "Room":
            self.switching_room = False
            self.last_input = None

    def on_result(self, future):
        stop = self.active_stop
        self.active_stop = None
        self.goal_handle = None
        self.cancel_requested = False
        try:
            response = future.result()
            status = response.status
            if status not in (GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_CANCELED, GoalStatus.STATUS_ABORTED):
                raise RuntimeError(f"Unexpected nonterminal action status: {status}")
        except Exception as error:
            self.uncertain_goal = True
            self.estop = True
            self.paused_stop = self.pending_stop or self.paused_stop or stop
            self.zero()
            self.navigation_state = "FAULT"
            self.finish_mission(stop, "failed")
            if self.resume_requested or self.resuming_goal:
                self.fail_resume(f"Action result uncertain: {error}")
            if stop == "Room" or self.pending_stop == "Room" or self.paused_stop == "Room":
                self.report("call_room_arrival", False, f"Action result uncertain: {error}")
            return
        if not self.estop and self.pending_stop == "Room" and stop != "Room":
            self.finish_mission(stop, "failed")
            self.dispatch_pending_goal()
            return
        if status == GoalStatus.STATUS_SUCCEEDED:
            self.finish_mission(stop, "arrived")
            self.arrival_count += 1
            self.last_arrival = stop
            self.get_logger().info(f"ARRIVED at {stop}")
            if self.paused_stop == stop:
                self.paused_stop = None
            if stop == "Room":
                self.report("call_room_arrival", True, "Room arrived")
            if not self.estop:
                self.navigation_state = "ARRIVED"
        elif self.estop:
            self.paused_stop = self.paused_stop or stop
        else:
            self.finish_mission(stop, "failed")
            self.navigation_state = "FAILED"
            result = response.result
            message = (f"{stop} failed status={status}, "
                       f"error_code={result.error_code}: {result.error_msg}")
            self.get_logger().error(message)
            if stop == "Room":
                self.report("call_room_arrival", False, message)

    def release_gate(self, message):
        self.estop = False
        self.switching_room = False
        self.resume_requested = False
        self.resuming_goal = False
        self.resume_deadline = None
        self.stop_deadline = None
        self.stop_confirmed = False
        self.paused_stop = None
        self.last_input = None
        self.navigation_state = "NAVIGATING" if self.active_stop else "IDLE"
        self.report("emergency_resume", True, message)

    def fail_resume(self, message):
        self.resume_requested = False
        self.resuming_goal = False
        self.resume_deadline = None
        self.estop = True
        self.navigation_state = "FAULT" if self.uncertain_goal else "EMERGENCY_STOPPED"
        self.zero()
        self.cancel_active()
        self.report("emergency_resume", False, message)

    def tick(self):
        now = time.monotonic()
        if self.estop or self.switching_room or self.last_input is None or now - self.last_input > 0.5:
            self.zero()
        if self.estop and self.stop_deadline is not None:
            if self.stationary():
                self.stop_confirmed = True
                self.stop_deadline = None
                if not self.resume_requested:
                    self.navigation_state = "EMERGENCY_STOPPED"
                self.report("emergency_stop", True, "Zero velocity confirmed by odometry")
            elif now >= self.stop_deadline:
                self.stop_deadline = None
                self.report("emergency_stop", False, "Stop not confirmed; gate remains closed")
        if self.resume_requested:
            if now >= self.resume_deadline:
                self.fail_resume("Resume timeout; gate remains closed")
            elif (not self.resuming_goal and not self.uncertain_goal and self.stationary()
                  and self.active_stop is None and self.client.server_is_ready()):
                if self.paused_stop:
                    self.resuming_goal = True
                    self.send_station(self.paused_stop)
                else:
                    self.release_gate("Stop released; waiting for new goal")
        if not self.estop:
            if self.pending_deadline is not None and now >= self.pending_deadline:
                self.finish_mission(self.pending_stop, "failed")
                self.pending_stop = None
                self.pending_deadline = None
                if self.active_stop is not None:
                    self.estop = True
                    self.paused_stop = "Room"
                    self.cancel_active()
                    self.zero()
                    self.navigation_state = "FAULT"
                else:
                    self.switching_room = False
                    self.navigation_state = "FAILED"
                self.report("call_room_arrival", False, "Room dispatch timed out")
            self.dispatch_pending_goal()
        self.pump_web(now)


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
            if rclpy.ok():
                node.zero()
            node.destroy_node()
        rclpy.try_shutdown()
