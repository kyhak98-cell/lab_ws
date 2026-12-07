"""Coordinate one red-rack hospital integration cycle over ROS 2."""

import argparse
from dataclasses import dataclass, field
import json
import uuid

COMMAND = "/hospital/integration/command"
EVENT = "/hospital/integration/event"
NAV_REQUEST = "/hospital/amr/mission_request"
NAV_STATUS = "/hospital/amr/mission_status"

STEPS = (
    ("sort_red", "red_rack_ready"),
    ("load_red", "rack_loaded"),
    ("go_lab", "LabA"),
    ("inspect_amr_rack", "amr_rack_pose"),
    ("unload_tubes", "amr_path_clear"),
    ("insert_and_clamp", "tubes_clamped"),
    ("remove_and_park_caps", "caps_parked"),
    ("inspect_tubes", "inspection_complete"),
    ("replace_caps", "caps_closed"),
    ("unlock_tubes", "tubes_unlocked"),
    ("inspect_output_racks", "output_slots"),
    ("store_tubes", "tubes_stored"),
)


@dataclass
class Cycle:
    job: str = field(default_factory=lambda: uuid.uuid4().hex)
    step: int = 0
    returned: bool = False
    failed: bool = False
    rack_pose: dict | None = None
    output_slots: list | None = None

    def command(self):
        if self.step >= len(STEPS):
            return None
        action, _ = STEPS[self.step]
        request = {"job": self.job, "action": action, "color": "RED", "bay": 1}
        if action == "go_lab":
            request["stop"] = "LabA"
        if action == "unload_tubes":
            request["pose"] = self.rack_pose
        if action == "store_tubes":
            request["slots"] = self.output_slots
        return request

    def accept(self, event, *, navigation=False):
        if self.failed or event.get("job") != self.job:
            return []
        if navigation and event.get("stop") == "Room" and self.step >= 5 and not self.returned:
            if event.get("status") == "arrived":
                self.returned = True
            elif event.get("status") == "failed":
                self.failed = True
            return []
        if self.step == len(STEPS):
            return []
        action, expected = STEPS[self.step]
        if navigation != (action == "go_lab"):
            return []
        value = event.get("stop" if navigation else "event")
        if value != expected:
            return []
        if event.get("status") == "failed":
            self.failed = True
            return []
        if navigation and event.get("status") != "arrived":
            return []
        if expected == "amr_rack_pose":
            import math
            pose = event.get("pose")
            if (not isinstance(pose, dict) or pose.get("frame_id") != "world"
                    or not all(type(pose.get(key)) in (int, float) and math.isfinite(pose[key])
                               for key in ("x", "y", "yaw_deg"))):
                self.failed = True
                return []
            self.rack_pose = pose
        if expected == "amr_path_clear":
            rail_x = event.get("rail_x_m")
            if (event.get("tubes_lifted") != 12 or event.get("vehicle_path_clear") is not True
                    or type(rail_x) not in (float, int) or not abs(rail_x) <= .002):
                self.failed = True
                return []
        if expected == "output_slots":
            slots = event.get("slots")
            if not isinstance(slots, list) or not slots:
                self.failed = True
                return []
            self.output_slots = slots
        self.step += 1
        commands = []
        if expected == "amr_path_clear":
            commands.append({"job": self.job, "action": "return", "stop": "Room"})
        if request := self.command():
            commands.append(request)
        return commands

    @property
    def complete(self):
        return not self.failed and self.step == len(STEPS) and self.returned


def mock_reply(cycle, action):
    if action == "return":
        return {"job": cycle.job, "stop": "Room", "status": "arrived"}, True
    _, expected = STEPS[cycle.step]
    if action == "go_lab":
        return {"job": cycle.job, "stop": "LabA", "status": "arrived"}, True
    return {
        "job": cycle.job, "event": expected,
        "pose": {"frame_id": "world", "x": 11.7, "y": 4.5, "yaw_deg": 0.},
        "rail_x_m": 0., "tubes_lifted": 12, "vehicle_path_clear": True,
        "slots": [{"rack": "LabA_3", "row": 1, "column": 1}],
    }, False


def dry_run():
    cycle = Cycle()
    first = cycle.command()
    assert not cycle.accept({"job": "stale", "event": "red_rack_ready"})
    assert not cycle.accept({"job": cycle.job, "event": "rack_loaded"})
    commands = [first]
    order = []
    while commands:
        request = commands.pop(0)
        action = request["action"]
        order.append(action)
        print(f"MOCK {action}")
        event, navigation = mock_reply(cycle, action)
        commands += cycle.accept(event, navigation=navigation)
    assert cycle.complete
    unsafe = Cycle(step=4)
    assert not unsafe.accept({"job": unsafe.job, "event": "amr_path_clear",
                              "rail_x_m": -.32, "tubes_lifted": 12, "vehicle_path_clear": True})
    assert unsafe.failed
    assert order.index("return") == order.index("unload_tubes") + 1
    assert order.index("insert_and_clamp") == order.index("return") + 1
    print("PASS: red-only cycle; AMR return dispatched concurrently with station work")


def run_ros():
    import rclpy
    from std_msgs.msg import String

    rclpy.init()
    node = rclpy.create_node("hospital_integration_v2")
    publisher = node.create_publisher(String, COMMAND, 10)
    nav = node.create_publisher(String, NAV_REQUEST, 10)
    cycle = Cycle()

    def send(request):
        target = nav if "stop" in request else publisher
        target.publish(String(data=json.dumps(request)))
        node.get_logger().info(f"{cycle.job} command={request['action']}")

    def on_event(message, navigation=False):
        try:
            event = json.loads(message.data)
        except (ValueError, TypeError):
            return
        if not isinstance(event, dict):
            return
        for request in cycle.accept(event, navigation=navigation):
            send(request)

    node.create_subscription(String, EVENT, on_event, 10)
    node.create_subscription(String, NAV_STATUS, lambda msg: on_event(msg, True), 10)

    def start():
        if not publisher.get_subscription_count() or not nav.get_subscription_count():
            return
        timer.cancel()
        send(cycle.command())

    timer = node.create_timer(.25, start)
    node.get_logger().info("Waiting for the Isaac Sim equipment adapter and AMR listener")
    try:
        while rclpy.ok() and not cycle.complete and not cycle.failed:
            rclpy.spin_once(node, timeout_sec=.5)
        if cycle.complete:
            node.get_logger().info(f"PASS {cycle.job}")
            return 0
        return 1
    except KeyboardInterrupt:
        return 130
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--dry-run", action="store_true")
    args = parser.parse_args()
    if args.dry_run:
        dry_run()
        return 0
    return run_ros()


if __name__ == "__main__":
    raise SystemExit(main())
