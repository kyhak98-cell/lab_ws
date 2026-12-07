"""Connect the loaded V5 conveyor to the local ROS vision worker."""

import json
import uuid

from pxr import Gf, Usd

REQUEST = "/conveyor_sort/vision/request"
STATUS = "/conveyor_sort/belt/status"


class ConveyorControl:
    def __init__(self, conveyor):
        self.conveyor = conveyor
        self.surfaces = [(attr, attr.Get()) for prim in Usd.PrimRange(conveyor.prim.GetParent())
                         if (attr := prim.GetAttribute("physxSurfaceVelocity:surfaceVelocity"))
                         and attr.Get() is not None]
        if not self.surfaces:
            raise RuntimeError("Conveyor has no PhysX surface velocity attributes")
        self.set_running(False)

    def set_running(self, enabled):
        for attr, velocity in self.surfaces:
            if not attr.Set(velocity if enabled else Gf.Vec3f(0.)):
                raise RuntimeError(f"Could not set {attr.GetPath()}")

        if enabled:
            from omni.physx import get_physx_simulation_interface
            from pxr import PhysicsSchemaTools, Sdf, UsdUtils
            from hospital_rack_layout import ROOT

            stage = self.conveyor.prim.GetStage()
            body = Sdf.Path(f"{ROOT}/Conveyor/Rack")
            if stage.GetPrimAtPath(body):
                stage_id = UsdUtils.StageCache.Get().GetId(stage).ToLongInt()
                get_physx_simulation_interface().wake_up(stage_id, PhysicsSchemaTools.sdfPathToInt(body))


class ConveyorROS:
    def __init__(self, control, sorter, *, record_media=True):
        self.record_media = record_media
        import rclpy
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from std_msgs.msg import String

        self.control = control
        self.sorter = sorter
        self.ros, self.message = rclpy, String
        self.context = Context()
        rclpy.init(context=self.context)
        self.node = rclpy.create_node("integration_conveyor", context=self.context)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self.request = self.node.create_publisher(String, REQUEST, 10)
        self.sort_status = self.node.create_publisher(String, "/conveyor_sort/sort/status", 10)
        self.status = self.node.create_publisher(String, STATUS, 10)
        self.node.create_subscription(String, "/conveyor_sort/belt/stop", self.on_stop, 10)
        self.node.create_subscription(String, "/conveyor_sort/vision/result", self.on_result, 10)
        self.reset()
        print("[belt] ready; Play starts belt motion", flush=True)

    def reset(self):
        self.sorter.reset()
        self.motion = None
        self.token = uuid.uuid4().hex[:12]
        self.control.set_running(False)
        self.phase = "waiting"
        self.stop_requested = False
        self.vision_requested = False
        self.control.conveyor.step(0.)
        self.started_at = self.stopped_at = 0.

    def send_request(self, phase):
        self.request.publish(self.message(data=json.dumps({"id": self.token, "phase": phase,
                                                          "record_media": self.record_media})))
        print(f"[belt TX] vision request {phase} id={self.token}", flush=True)

    def on_stop(self, msg):
        if self.phase == "moving" and msg.data == self.token:
            self.stop_requested = True

    def on_result(self, msg):
        if self.phase != "stopped":
            return
        try:
            result = json.loads(msg.data)
            if not isinstance(result, dict) or result.get("id") != self.token:
                return
            self.motion = self.sorter.sort(result)
            self.phase = "sorting"
            print(f"[sort RX] {self.token}: XY={result.get('xy')}, yaw={result.get('yaw')}", flush=True)
        except ValueError as exc:
            print(f"[sort] Invalid vision result: {exc}", flush=True)

    def advance_sort(self):
        try:
            next(self.motion)
            return
        except StopIteration:
            self.phase = "sorted"
            outcome = {"state": "sorted", "red": 5, "blue": 5}
        except (RuntimeError, KeyError, ValueError, TypeError) as exc:
            self.phase = "failed"
            outcome = {"state": "failed", "reason": str(exc)}
        self.motion = None
        outcome["id"] = self.token
        print(f"[sort] {outcome}", flush=True)
        self.sort_status.publish(self.message(data=json.dumps(outcome)))

    def step(self, elapsed):
        self.executor.spin_once(timeout_sec=0.)
        if self.phase == "waiting":
            self.control.set_running(True)
            self.phase = "moving"
            self.started_at = elapsed
            print(f"[belt] moving id={self.token}", flush=True)
            self.sorter.park()
        if self.phase == "moving":
            if not self.vision_requested:
                subscribers = self.node.get_subscriptions_info_by_topic(REQUEST)
                if any(endpoint.node_name == "conveyor_sort_vision" for endpoint in subscribers):
                    self.send_request("moving")
                    self.vision_requested = True
            if self.stop_requested:
                self.control.set_running(False)
                self.phase = "settling"
                self.stopped_at = elapsed
                print(f"[belt RX] stop id={self.token}; {len(self.control.surfaces)} surfaces set to zero", flush=True)
                self.status.publish(self.message(data=json.dumps({"id": self.token, "state": "stopped"})))
            else:
                self.control.conveyor.step(elapsed - self.started_at)
        elif self.phase == "settling" and elapsed - self.stopped_at >= .25:
            self.send_request("stopped")
            self.phase = "stopped"
        elif self.phase == "sorting":
            self.advance_sort()

    def close(self):
        self.executor.shutdown()
        self.node.destroy_node()
        self.ros.try_shutdown(context=self.context)
