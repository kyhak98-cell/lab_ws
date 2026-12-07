"""Start from a full red rack and send the loaded Carter to Lab A."""

from itertools import chain
from conveyor_sort_camera import LAB_A_OUTPUT_RACKS
import json
import math
import uuid
from datetime import datetime, timedelta, timezone

import numpy as np
from pxr import Gf, Usd, UsdGeom, UsdPhysics, UsdShade, Sdf
from isaacsim.core.prims import SingleArticulation
from isaacsim.core.utils.types import ArticulationAction

from integration_v2 import NAV_REQUEST, NAV_STATUS
from hospital_rack_layout import ROOT
from test_conveyor_sort import LAB, arm_model, ArmIK
from test_specimen_table_ends import ARM, JAWS, SEATED_JAW
from integration_conveyor import REQUEST


def add_test_cameras(stage):
    for name, eye, focus, up in (
        ("tset1", (4.42,1.42,2.35), (2.55,3.02,.81), (0,0,1)),
        ("tset2", (10.18,4.50,2.43), (12.58,4.50,1.04), (0,0,1)),
        ("tset3", (13.01,3.23,1.66), (13.02,4.11,.81), (0,0,1)),
        ("tset4", (13.39,5.78,1.89), (12.99,4.55,.80), (0,0,1)),
        ("PickupClose", (2.08,2.88,1.40), (1.60,3.02,.83), (0,0,1)),
        ("FullRackClose", (2.95,2.91,1.19), (2.57,3.17,.88), (0,0,1)),
        ("DockGripClose", (11.29,4.20,1.35), (11.76,4.50,.84), (0,0,1)),
        ("BayCapsClose", (12.60,3.78,1.10), (12.947,4.016,.90), (0,0,1)),
    ):
        camera = UsdGeom.Camera.Define(stage, f"/Presentation/{name}")
        view = Gf.Matrix4d(1).SetLookAt(Gf.Vec3d(*eye), Gf.Vec3d(*focus), Gf.Vec3d(*up))
        camera.MakeMatrixXform().Set(view.GetInverse())
        camera.CreateFocalLengthAttr(22 if name == "tset2" else 25)
        if name in ("tset2", "tset4"):
            camera.CreateHorizontalApertureAttr(33)
        camera.CreateClippingRangeAttr(Gf.Vec2f(.05, 100.))


def add_deck_markers(stage, deck):
    group = deck.GetPath().AppendChild("CenterVisionMarkers")
    UsdGeom.Xform.Define(stage, group)
    material = UsdShade.Material.Define(stage, group.AppendChild("Magenta"))
    shader = UsdShade.Shader.Define(stage, material.GetPath().AppendChild("Preview"))
    shader.CreateIdAttr("UsdPreviewSurface")
    shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(1.,.01,.80))
    shader.CreateInput("emissiveColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(.75,0.,.55))
    material.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(),"surface")
    for i,(x,y) in enumerate(((-.14,-.10),(-.14,.10),(.14,-.10),(.14,.10))):
        marker = UsdGeom.Cylinder.Define(stage,group.AppendChild(f"Marker_{i}"))
        marker.CreateRadiusAttr(.012)
        marker.CreateHeightAttr(.001)
        marker.AddTranslateOp().Set(Gf.Vec3d(x,y,.751))
        UsdShade.MaterialBindingAPI.Apply(marker.GetPrim()).Bind(material)


class DockLoad:
    def __init__(self, stage, chassis, rack):
        self.stage = stage
        self.chassis = chassis
        self.rack = rack
        self.deck = chassis.GetChild("SpecimenDeck")
        self.loading_lock = None
        deck_xform = UsdGeom.Xformable(self.deck)
        self.deck_transform, = deck_xform.GetOrderedXformOps()
        self.deck_home = self.deck_transform.Get()

    def reset_deck(self):
        self.deck_transform.Set(self.deck_home)

    def level_deck(self, dt, *, level=True, lock_required=True):
        if lock_required and self.loading_lock is None:
            raise RuntimeError("Deck leveling requires a stationary, locked AMR")
        chassis_pose = UsdGeom.XformCache().GetLocalToWorldTransform(self.chassis)
        start = self.deck_pose()
        neutral = self.deck_home * chassis_pose
        target = self.horizontal_deck_pose(start) if level else neutral
        pivot_local = Gf.Vec3d(0.,0.,.750)
        pivot = start.Transform(pivot_local)
        target_pivot = target.Transform(pivot_local)
        start_q, target_q = start.ExtractRotationQuat(), target.ExtractRotationQuat()
        frames = max(1,math.ceil(1.5/dt))
        for frame in range(1,frames+1):
            if not lock_required:
                chassis_pose = UsdGeom.XformCache().GetLocalToWorldTransform(self.chassis)
                start = self.deck_home * chassis_pose
                pivot = target_pivot = start.Transform(pivot_local)
                start_q = start.ExtractRotationQuat()
                target_q = self.horizontal_deck_pose(start).ExtractRotationQuat()
            t = frame/frames
            t = t*t*(3.-2.*t)
            pose = Gf.Matrix4d(1).SetRotate(Gf.Slerp(t,start_q,target_q))
            pose.SetTranslateOnly(pivot+(target_pivot-pivot)*t-pose.TransformDir(pivot_local))
            self.deck_transform.Set(pose * chassis_pose.GetInverse())
            yield
        if not level:
            self.reset_deck()
            return
        for _ in range(math.ceil(.6/dt)):
            if not lock_required:
                self.track_level_deck()
            yield
        up = self.deck_pose().TransformDir(Gf.Vec3d(0.,0.,1.)).GetNormalized()
        tilt = math.degrees(math.acos(float(np.clip(up[2],-1.,1.))))
        if tilt > .3:
            raise RuntimeError(f"AMR deck did not level: residual tilt={tilt:.2f}°")
        print(f"[deck] level confirmed; residual tilt={tilt:.2f}°",flush=True)

    def track_level_deck(self):
        chassis_pose = UsdGeom.XformCache().GetLocalToWorldTransform(self.chassis)
        neutral = self.deck_home * chassis_pose
        self.deck_transform.Set(self.horizontal_deck_pose(neutral) * chassis_pose.GetInverse())

    @staticmethod
    def horizontal_deck_pose(pose):
        forward = pose.TransformDir(Gf.Vec3d(1.,0.,0.))
        yaw = math.atan2(forward[1],forward[0])
        target = Gf.Matrix4d(1).SetRotate(Gf.Rotation(Gf.Vec3d(0.,0.,1.),math.degrees(yaw)))
        pivot = Gf.Vec3d(0.,0.,.750)
        target.SetTranslateOnly(pose.Transform(pivot)-target.TransformDir(pivot))
        return target

    def rack_center(self):
        pose = UsdGeom.XformCache().GetLocalToWorldTransform(self.rack)
        return np.array(pose.Transform(Gf.Vec3d(.06,.04,0.)))

    def engage_loading_lock(self):
        if self.loading_lock is not None:
            return
        if not self.chassis.HasAPI(UsdPhysics.RigidBodyAPI):
            raise RuntimeError("AMR chassis is missing its rigid body")
        path = "/World/HandoffLoadingLock"
        pose = UsdGeom.XformCache().GetLocalToWorldTransform(self.chassis)
        with Usd.EditContext(self.stage, self.stage.GetSessionLayer()):
            joint = UsdPhysics.FixedJoint.Define(self.stage, path)
            joint.CreateBody1Rel().SetTargets([self.chassis.GetPath()])
            joint.CreateLocalPos0Attr(Gf.Vec3f(pose.ExtractTranslation()))
            joint.CreateLocalRot0Attr(Gf.Quatf(pose.ExtractRotationQuat()))
            joint.CreateExcludeFromArticulationAttr(True)
        self.loading_lock = path
        print("[handoff] AMR loading lock engaged", flush=True)

    def release_loading_lock(self):
        if self.loading_lock is None:
            return
        with Usd.EditContext(self.stage, self.stage.GetSessionLayer()):
            if not self.stage.RemovePrim(self.loading_lock):
                raise RuntimeError("Could not release AMR loading lock")
        self.loading_lock = None
        print("[handoff] AMR loading lock released", flush=True)

    def deck_pose(self):
        return UsdGeom.XformCache().GetLocalToWorldTransform(self.deck)

class Handoff(DockLoad):
    switch_camera = staticmethod(lambda name: None)

    def __init__(self, stage, chassis, *, sorted_tubes=None):
        super().__init__(stage, chassis, stage.GetPrimAtPath(f"{ROOT}/Red/Rack"))
        self.sorted_tubes = sorted_tubes if sorted_tubes is not None else {}
        add_deck_markers(stage,self.deck)
        self.arm = stage.GetPrimAtPath("/Hospital/Furniture/Collection/StandLower/ArmMount/M0609_2FG14")
        base = UsdGeom.XformCache().GetLocalToWorldTransform(self.arm.GetChild("base_link"))
        anchor = UsdPhysics.FixedJoint.Get(stage, self.arm.GetPath().AppendChild("root_joint"))
        anchor.CreateLocalPos0Attr(Gf.Vec3f(base.ExtractTranslation()))
        anchor.CreateLocalRot0Attr(Gf.Quatf(base.ExtractRotationQuat()))
        self.inverse = base.GetInverse()
        model = Usd.Stage.Open(str(LAB / "M0609_2FG14_LTip.usd"))
        data = json.loads(model.GetDefaultPrim().GetCustomDataByKey("m0609Kinematics"))
        self.ik = ArmIK.__new__(ArmIK)
        self.ik.chain = [(i,np.array(p),np.array(r),np.array(a)) for i,p,r,a in data["chain"]]
        self.ik.limits = np.array(data["limits"])
        self.robot = SingleArticulation(str(anchor.GetPath()), name="red_rack_jaw")
        for joint in Usd.PrimRange(self.arm):
            if joint.GetName() in JAWS:
                drive = UsdPhysics.DriveAPI.Apply(joint, "linear")
                drive.CreateMaxForceAttr(12)
                drive.CreateStiffnessAttr(12000)
                drive.CreateDampingAttr(110)

    def rack_tubes(self):
        paths = [self.rack.GetPath().AppendChild(f"Tube_{r}_{c}")
                 for r in range(1,4) for c in range(1,5)]
        return [self.sorted_tubes.get(path) or self.stage.GetPrimAtPath(path) for path in paths
                if self.sorted_tubes.get(path) or self.stage.GetPrimAtPath(path)]

    def start(self, dt):
        self.dt = dt
        self.robot.initialize()
        self.ids = np.array([self.robot.get_dof_index(name) for name in ARM+JAWS])
        self.xyz = np.array((3.07, 3.43, 1.02))
        self.orientation = arm_model.ORIENTATION
        self.q = self.solve(self.xyz, np.zeros(6), restarts=True)
        self.opening = .025
        target = np.r_[self.q,self.opening,self.opening]
        current = np.asarray(self.robot.get_joint_positions(joint_indices=self.ids)).copy()
        delta = target-current
        seconds = max(2., 1.5*np.max(np.abs(delta[:6]))/1.30,
                      1.5*np.max(np.abs(delta[6:]))/.02)
        frames = math.ceil(seconds/dt)
        for frame in range(1,frames+31):
            t = min(frame/frames,1.)
            command = current + delta*(t*t*(3.-2.*t))
            self.robot.apply_action(ArticulationAction(joint_positions=command, joint_indices=self.ids))
            yield
        actual = np.asarray(self.robot.get_joint_positions(joint_indices=self.ids))
        if np.max(np.abs(actual[:6]-target[:6])) > .08:
            raise RuntimeError("Jaw did not reach its park pose")

    def solve(self, xyz, seed, **kwargs):
        return self.ik.solve(np.array(self.inverse.Transform(Gf.Vec3d(*xyz))),
                             seed, orientation=self.orientation, **kwargs)

    def command(self, q, opening):
        self.robot.apply_action(ArticulationAction(joint_positions=np.r_[q,opening,opening],
                                                   joint_indices=self.ids))

    def plan_load(self, xy, drop, clearance):
        pick = np.r_[xy,.8215]
        deck_touch = drop + [0,0,.0715]
        above_pick = np.r_[xy,1.02]
        above_drop = drop + [0,0,clearance]
        west = np.array((xy[0],3.55,1.02))
        east = np.array((3.38,3.49,1.02))
        legs = [
            (above_pick,.025,""), (pick,.025,""), (pick,SEATED_JAW,"clamped"),
            (above_pick,SEATED_JAW,"lift"), (west,SEATED_JAW,""), (east,SEATED_JAW,""),
            (above_drop,SEATED_JAW,""), (deck_touch,SEATED_JAW,"on_deck"), (deck_touch,.025,""),
            (above_drop,.025,"released"), (east,.025,""), (self.xyz.copy(),.025,"clear"),
        ]
        planned = []
        q, xyz, opening = self.q, self.xyz, self.opening
        for target,end,check in legs:
            samples = [q]
            for fraction in np.linspace(0,1,31)[1:]:
                q = self.solve(xyz+(target-xyz)*fraction,q)
                samples.append(q)
            speed = .12 if opening == SEATED_JAW else .20
            seconds = max(.8,np.linalg.norm(target-xyz)/speed)
            planned.append((samples,opening,end,seconds,check))
            xyz,opening = target,end
        return planned

    def load(self, result, deck_result):
        xy = np.asarray(result["xy"])
        if xy.shape != (2,) or np.linalg.norm(xy - [2.57,3.17]) > .025:
            raise RuntimeError("CCTV rack is outside the red pickup position")
        yaw = (float(result["yaw"])+90.) % 180. - 90.
        if not math.isfinite(yaw) or abs(yaw) > 8.:
            raise RuntimeError("CCTV rack does not match the fixture orientation")
        self.engage_loading_lock()
        for _ in range(math.ceil(.30 / self.dt)):
            yield
        deck = self.deck_pose()
        planned = None
        last_error = None
        center = np.asarray(deck_result["xy"],dtype=float)
        deck_top = np.array(deck.Transform(Gf.Vec3d(0,0,.750)))
        if (center.shape != (2,) or not np.all(np.isfinite(center))
                or np.linalg.norm(center-deck_top[:2]) > .015):
            raise RuntimeError("Collection CCTV deck point disagrees with the deck center")
        deck_yaw = float(deck_result["yaw"])
        if not np.isfinite(deck_yaw) or abs(deck_yaw) > 8.:
            raise RuntimeError(f"Collection AMR deck yaw outside loading range: {deck_yaw:.1f}°")
        drop = np.r_[center,deck_top[2]]
        for height in (.24,.19,.17,.15):
            try:
                planned = self.plan_load(xy,drop,height)
            except RuntimeError as exc:
                last_error = exc
            else:
                print(f"[handoff] planned deck target {drop.round(3).tolist()}, "
                      f"approach={height:.3f} m", flush=True)
                break
        if planned is None:
            center = tuple(round(float(v),3) for v in deck.ExtractTranslation())
            raise RuntimeError(f"No reachable placement at the center of deck {center}: {last_error}")
        for samples,start,end,seconds,check in planned:
            frames = max(1, math.ceil(seconds/self.dt))
            for frame in range(1, frames + 31):
                f = min(frame/frames,1.)
                f = f*f*(3-2*f)
                u = f*(len(samples)-1)
                i = min(int(u),len(samples)-2)
                self.command(samples[i]+(u-i)*(samples[i+1]-samples[i]), start+f*(end-start))
                yield
                drift = self.deck_pose().ExtractTranslation() - deck.ExtractTranslation()
                if drift.GetLength() > .015:
                    dx, dy, dz = (1000 * value for value in drift)
                    raise RuntimeError(f"AMR drift during loading ({check or 'travel'}): "
                                       f"ΔX={dx:+.1f}, ΔY={dy:+.1f}, ΔZ={dz:+.1f} mm")
            actual = self.rack_center()
            if check == "clamped":
                UsdPhysics.RigidBodyAPI(self.rack).GetKinematicEnabledAttr().Set(False)
            if check == "lift" and (actual[2] < .87 or np.linalg.norm(actual[:2]-xy) > .03):
                raise RuntimeError(f"Physical jaw did not lift red rack: {actual}")
            if check == "lift":
                self.switch_camera("tset1")
            if check in ("on_deck","released","clear") and np.linalg.norm(actual-drop) > .025:
                raise RuntimeError(f"Rack did not settle at deck target {drop}: actual {actual}")
            if check == "clear":
                if np.linalg.norm(actual[:2]-drop[:2]) > .012:
                    raise RuntimeError(f"Rack is off the measured deck center: {actual[:2]}")
                self.verify_tubes_on_rack()
        print(f"[handoff] rack physically placed at {self.rack_center()}", flush=True)


    def verify_tubes_on_rack(self):
        cache = UsdGeom.XformCache()
        inverse = cache.GetLocalToWorldTransform(self.rack).GetInverse()
        for row in range(1,4):
            for col in range(1,5):
                slot_path = self.rack.GetPath().AppendChild(f"Tube_{row}_{col}")
                tube = self.sorted_tubes.get(slot_path) or self.stage.GetPrimAtPath(slot_path)
                if not tube:
                    raise RuntimeError(f"Missing red tube {row}-{col}")
                world = cache.GetLocalToWorldTransform(tube).ExtractTranslation()
                local = inverse.Transform(world)
                expected = Gf.Vec3d(.0225+(col-1)*.025,.015+(row-1)*.025,.008)
                if (local-expected).GetLength() > .012:
                    raise RuntimeError(f"Red tube {row}-{col} left its slot")


class HandoffROS:
    STATUS = "/hospital/handoff/status"

    def __init__(self, handoff, dt, switch_camera, *, lab=None, record_media=True):
        self.record_media = record_media
        self.on_recording_event = None
        import rclpy
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from std_msgs.msg import String

        self.handoff, self.dt, self.switch_camera = handoff, dt, switch_camera
        self.lab = lab
        self.ros, self.message = rclpy, String
        self.context = Context()
        rclpy.init(context=self.context)
        self.node = rclpy.create_node("red_rack_handoff", context=self.context)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self.vision = self.node.create_publisher(String, REQUEST, 10)
        self.nav = self.node.create_publisher(String, NAV_REQUEST, 10)
        self.inspection = self.node.create_publisher(String, "/specimen/inspection/complete", 10)
        self.web_records = self.node.create_publisher(String, "/smart_lab/specimen/scanned", 10)
        self.web_events = self.node.create_publisher(String, "/smart_lab/events", 10)
        self.status = self.node.create_publisher(String, self.STATUS, 10)
        self.node.create_subscription(String, "/conveyor_sort/vision/result", self.on_vision, 10)
        self.node.create_subscription(String, NAV_STATUS, self.on_nav, 10)
        self.reset()

    def reset(self):
        self.handoff.reset_deck()
        self.handoff.release_loading_lock()
        self.handoff.rack.GetAttribute("physics:kinematicEnabled").Set(True)
        self.job = uuid.uuid4().hex
        self.phase = "waiting"
        self.motion = None
        self.park_motion = None
        self.parked = False
        self.returned = False
        self.return_failed = False
        self.output = None
        self.output_requested = False
        if self.lab:
            self.lab.reset()

    def report(self, state, **fields):
        if self.on_recording_event is not None:
            self.on_recording_event(state, **fields)
        camera = {"red_rack_ready": "FullRackClose", "rack_loaded": "Top",
                  "tubes_clamped": "BayCapsClose",
                  "scanner_loaded": "tset4",
                  "scanner_rotation_complete": "tset4", "bay_opened": "tset3",
                  "tubes_removed_from_bay": "tset4"}.get(state)
        if camera:
            self.switch_camera(camera)
        data = {"job":self.job,"state":state,**fields}
        self.status.publish(self.message(data=json.dumps(data)))
        if state == "inspection_complete":
            self.inspection.publish(self.message(data=json.dumps(data)))
        if state == "specimen_scanned":
            stamp = datetime.now(timezone(timedelta(hours=9))).strftime("%Y-%m-%d %H:%M:%S")
            record = dict(fields, job=self.job, date_hour_min_sec=stamp, exam_type="A")
            self.web_records.publish(self.message(data=json.dumps(record, ensure_ascii=False)))
        stages = {"red_rack_ready": (0, "분류 랙 확인"), "rack_loaded": (1, "AMR 적재 완료"),
                  "dispatched": (2, "검사실 1로 출발"), "amr_rack_pose": (3, "검사실 1 도착"),
                  "inspection_complete": (4, "검체 12개 검사 완료"), "tubes_stored": (5, "빈랙 배치 완료")}
        if state in stages or state in {"failed", "amr_returned", "scanner_rotation_complete"}:
            event = {"event_id": f"{self.job}-{state}"}
            if state in stages:
                event["stage"], event["message"] = stages[state]
            else:
                event["message"] = {"failed": f"작업 실패 {fields.get('reason','')}",
                                    "amr_returned": "AMR 복귀 완료",
                                    "scanner_rotation_complete": "바코드 스캐너 회전 완료"}[state]
                event["event_group"] = "amr" if state == "amr_returned" else "specimen"
            self.web_events.publish(self.message(data=json.dumps(event, ensure_ascii=False)))
        print(f"[handoff] {data}", flush=True)

    def request_vision(self, phase):
        request = {"id": self.job, "phase": phase, "record_media": self.record_media}
        self.vision.publish(self.message(data=json.dumps(request)))

    def on_vision(self, msg):
        result = json.loads(msg.data)
        if (self.phase == "lab_cycle" and self.output_requested and self.output is None
                and result.get("id") == self.job and result.get("rack") in LAB_A_OUTPUT_RACKS
                and [slot["state"] for slot in result.get("slots", [])] == ["EMPTY"]*12):
            self.output = result
            self.report("output_rack_ready",rack=result["rack"],xy=result["xy"],yaw_deg=result["yaw"],empty_slots=12)
        if (self.phase == "dock_scan" and result.get("id") == self.job
                and [slot["state"] for slot in result.get("slots", [])] == ["RED"]*12):
            self.phase = "lab_pending"
            self.dock = result
            self.report("amr_rack_pose", frame_id="world", xy=result["xy"], yaw_deg=result["yaw"])
        if (self.phase == "scanning" and result.get("id") == self.job
                and [slot["state"] for slot in result.get("slots", [])] == ["RED"]*12):
            self.report("red_rack_ready", xy=result["xy"], yaw=result["yaw"])
            self.red_rack = result
            self.phase = "deck_pending"
        if (self.phase == "deck_scan" and result.get("id") == self.job
                and result.get("kind") == "collection_deck"):
            self.report("deck_center_ready", xy=result["xy"], yaw_deg=result["yaw"])
            self.motion = self.handoff.load(self.red_rack,result)
            self.phase = "loading"

    def on_nav(self, msg):
        result = json.loads(msg.data)
        if result.get("job") == self.job and result.get("stop") == "Room":
            if result.get("status") == "arrived":
                self.returned = True
                self.report("amr_returned", stop="Room")
            elif result.get("status") == "failed":
                self.return_failed = True
                self.report("amr_return_failed", stop="Room")
            return
        if self.phase != "driving" or result.get("job") != self.job or result.get("stop") != "LabA":
            return
        if result.get("status") in ("arrived", "failed"):
            self.phase = result["status"]
            self.report(self.phase, stop="LabA")
            if self.phase == "arrived":
                self.switch_camera("tset2")
                if self.lab:
                    self.phase = "dock_level_pending"

    def send_return(self):
        self.nav.publish(self.message(data=json.dumps({"job":self.job,"stop":"Room"})))
        self.report("amr_return_dispatched",stop="Room")

    def request_output(self):
        self.output_requested = True
        self.request_vision("lab_a_output")

    def step(self, elapsed, *, ready=True):
        self.executor.spin_once(timeout_sec=0.)
        try:
            if self.phase == "waiting" and elapsed >= .30:
                self.handoff.engage_loading_lock()
            if self.phase == "waiting" and not self.parked:
                if self.park_motion is None:
                    self.park_motion = self.handoff.start(self.dt)
                try:
                    next(self.park_motion)
                except StopIteration:
                    self.park_motion = None
                    self.parked = True
                    self.report("jaw_parked")
                return
            if self.phase == "waiting" and ready and elapsed >= .75 and any(
                endpoint.node_name == "conveyor_sort_vision"
                for endpoint in self.node.get_subscriptions_info_by_topic(REQUEST)
            ):
                self.request_vision("table_full_red")
                self.phase, self.started = "scanning", elapsed
                self.report("scanning")
            elif self.phase == "deck_pending":
                self.request_vision("collection_deck")
                self.phase, self.started = "deck_scan", elapsed
                self.report("scanning_deck")
            elif self.phase == "deck_scan" and elapsed-self.started > 35:
                raise RuntimeError("No stable Collection AMR deck center from CCTV")
            elif self.phase == "dock_level_pending":
                self.handoff.engage_loading_lock()
                self.motion = self.handoff.level_deck(self.dt)
                self.phase = "dock_leveling"
            elif self.phase == "dock_leveling":
                try:
                    next(self.motion)
                except StopIteration:
                    self.report("deck_leveled",stop="LabA")
                    self.phase = "dock_pending"
            elif self.phase == "dock_pending":
                self.request_vision("lab_a_dock")
                self.phase, self.started = "dock_scan", elapsed
            elif self.phase == "lab_pending":
                self.motion = chain(
                    self.lab.start(self.dt),
                    self.lab.run(self.handoff, self.dock, self.report, self.send_return,
                                 self.request_output, lambda: self.output),
                )
                self.phase = "lab_cycle"
            elif self.phase == "lab_cycle":
                try:
                    next(self.motion)
                except StopIteration:
                    self.phase = "await_return"
            elif self.phase == "await_return" and self.returned:
                self.phase = "complete"
                self.report("complete")
            elif self.phase == "await_return" and self.return_failed:
                raise RuntimeError("Lab cycle finished but AMR return failed")
            elif self.phase == "dock_scan" and elapsed - self.started > 45:
                raise RuntimeError("No stable dock CCTV pose with 12 red tubes")
            elif self.phase == "scanning" and elapsed-self.started > 45:
                raise RuntimeError("No stable CCTV result with exactly 12 red tubes")
            elif self.phase == "loading":
                try:
                    next(self.motion)
                except StopIteration:
                    self.phase = "loaded"
                    self.report("rack_loaded")
            elif self.phase == "loaded" and any(
                endpoint.node_name == "sign_goal_listener"
                for endpoint in self.node.get_subscriptions_info_by_topic(NAV_REQUEST)
            ):
                self.handoff.release_loading_lock()
                self.nav.publish(self.message(data=json.dumps({"job":self.job,"stop":"LabA"})))
                self.phase = "driving"
                self.report("dispatched", stop="LabA")
        except (RuntimeError, ValueError) as exc:
            self.phase = "failed"
            self.report("failed", reason=str(exc))

    def close(self):
        self.handoff.release_loading_lock()
        self.executor.shutdown()
        self.node.destroy_node()
        self.ros.try_shutdown(context=self.context)
