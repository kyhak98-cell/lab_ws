"""Lab A gantry, cap tray and inspection sequence on the hospital stage."""

import json
import math
import sys

import numpy as np
from pathlib import Path
import subprocess

from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics
from isaacsim.core.prims import SingleArticulation
from isaacsim.core.utils.types import ArticulationAction

from test_conveyor_sort import ARM, LAB, ArmIK, arm_model
from conveyor_sort_camera import LAB_A_OUTPUT_RACKS
from hospital_rack_layout import ROOT
from station_rrt import LidCollision, edge_free, plan_gantry_transfer, rrt_connect

STAND = "/Hospital/Furniture/LabA/Stand"
STATION = "/Hospital/Furniture/LabA/InspectionStation"
SCANNER = "/Hospital/Furniture/LabA/SpecimenScanner"
SCANNER_SEAT_Z = .036
SCANNER_CAP_TOP_Z = .111
ARM_ROOT = f"{STAND}/ArmMount/M0609_2FG14"
SLOTS = [(r,c) for r in range(1,4) for c in range(1,5)]
PATIENT_NAMES = {'A-10001': '김서윤', 'A-10002': '박지훈', 'A-10003': '이수빈', 'A-10004': '최민재', 'A-10005': '정하은', 'A-10006': '한도윤', 'A-10007': '윤지아', 'A-10008': '임건우', 'A-10009': '오유진', 'A-10010': '장서준', 'A-10011': '송채원', 'A-10012': '권현우'}
BROWN = Gf.Vec3f(.36,.17,.07)
DOCK_PAYOUT = .082
DOCK_WIRE_SPEED = .025 / 1.5 * 4.0
DOCK_EXTRACTION_CLEARANCE = .003
BAY_LID_OPEN_DEG = -90.
BAY_INSERT_STROKE = .078
BAY_INSERT_SPEED = .012


def chamfer_bay_entrance(rack):
    widen_bay_plate(rack.GetChild("UpperPlate"), .075)
    widen_bay_plate(rack.GetChild("GuidePlate"), .056)


def widen_bay_plate(plate, bevel_start):
    """Widen the straight bore and add an entry bevel to each convex sector."""
    centers = [(0.0225+(col-1)*.025,0.015+(row-1)*.025) for row,col in SLOTS]
    for sector in list(plate.GetChildren()):
        original = UsdGeom.Mesh(sector)
        points = original.GetPointsAttr().Get()
        cx,cy = min(centers,key=lambda xy: math.hypot(points[0][0]-xy[0],points[0][1]-xy[1]))
        lip = UsdGeom.Mesh.Define(plate.GetStage(),plate.GetPath().AppendChild(f"{sector.GetName()}_Chamfer"))
        lip.CreateFaceVertexCountsAttr(original.GetFaceVertexCountsAttr().Get())
        lip.CreateFaceVertexIndicesAttr(original.GetFaceVertexIndicesAttr().Get())
        lip.CreateDisplayColorAttr(original.GetDisplayColorAttr().Get())
        lip.CreateSubdivisionSchemeAttr("none")
        entry, bore = [], []
        for index,(x,y,z) in enumerate(points):
            radius = math.hypot(x-cx,y-cy)
            inside = abs(radius-.0085) < 1e-6
            for output, height, inner_radius in (
                (bore,min(z,bevel_start),.0098),
                (entry,z if index >= 4 else bevel_start,.011 if index >= 4 else .0098),
            ):
                scale = inner_radius/radius if inside else 1.
                output.append(Gf.Vec3f(cx+(x-cx)*scale,cy+(y-cy)*scale,height))
        lip.CreatePointsAttr(entry)
        UsdPhysics.CollisionAPI.Apply(lip.GetPrim())
        UsdPhysics.MeshCollisionAPI.Apply(lip.GetPrim()).CreateApproximationAttr("convexHull")
        original.GetPointsAttr().Set(bore)


class NoStationRoute(RuntimeError):
    """Planning rejected all candidates before commanding the arm."""


class LabA:
    switch_camera = staticmethod(lambda name: None)

    READY_OFFSET = np.array([-.36, 0., -.53])

    def __init__(self, stage):
        sys.path.insert(0, str(LAB / "vacuum"))
        from vacuum_slides import VacuumSlides
        from wire_jaw_cycle import WireJawCycle

        self.stage = stage
        self.root = stage.GetPrimAtPath(ARM_ROOT)
        self.base = stage.GetPrimAtPath(f"{ARM_ROOT}/M0609/base_link")
        self.tool = stage.GetPrimAtPath(f"{ARM_ROOT}/M0609/VacuumRackTool")
        self.base_home = self.matrix(self.base)
        self.slides = VacuumSlides.from_usd(stage, self.root.GetPath(), SLOTS, wire=True)
        self.jaws = WireJawCycle(stage, self.slides, tool=self.tool)
        self.arm = SingleArticulation(f"{STAND}/RailWorldAnchor", name="inspection_a_gantry")
        self.bay = stage.GetPrimAtPath(f"{STATION}/Bay_1")
        self.tray = self.bay.GetChild("Tray")
        chamfer_bay_entrance(self.tray.GetChild("Rack"))
        self.cap_tray = stage.GetPrimAtPath(f"{STATION}/CapTray/Rack_1")
        self.scanner = stage.GetPrimAtPath(SCANNER)
        self.scan_rotors = ([slot.GetChild("Rotor") for slot in self.scanner.GetChild("Slots").GetChildren()]
                            if self.scanner else [])
        self.tmp = "/World/LabAInspectionRuntime"
        model = Usd.Stage.Open(str(LAB / "M0609_2FG14_LTip.usd"))
        data = json.loads(model.GetDefaultPrim().GetCustomDataByKey("m0609Kinematics"))
        self.ik = ArmIK.__new__(ArmIK)
        self.ik.chain = [(i,np.array(p),np.array(r),np.array(a)) for i,p,r,a in data["chain"]]
        self.ik.chain[-1][1][2] += self.tool.GetAttribute("guided:tcpExtensionM").Get() - .024
        self.ik.limits = np.array(data["limits"])
        self.changed = []
        self.depth_obstacles = ()
        self.depth_test = None

    def matrix(self, prim):
        return UsdGeom.XformCache().GetLocalToWorldTransform(prim)

    def reset(self):
        with Usd.EditContext(self.stage, self.stage.GetSessionLayer()):
            self.stage.RemovePrim(self.tmp)
            for tube in self.changed:
                tube.GetChild("Cap").GetAttribute("visibility").Clear()
                tube.GetChild("Cap").GetAttribute("physics:collisionEnabled").Clear()
                tube.GetChild("TubeBody").GetAttribute("primvars:displayColor").Clear()
        for rotor in self.scan_rotors:
            rotor.GetAttribute("xformOp:rotateZ").Set(0.)
        self.changed.clear()
        self.bay.GetChild("Lid").GetAttribute("xformOp:rotateX").Set(0.)
        for slot in self.slides.bodies:
            self.slides.move(slot, 0.)
            self.jaws.jaw(slot, 0.)
            self.jaws.rotators[slot].GetAttribute("xformOp:rotateZ").Set(0.)

    def start(self, dt):
        self.dt = dt
        self.arm.initialize()
        self.rail_ids = np.array([self.arm.get_dof_index(n) for n in ("Rail_X","Rail_Y")])
        self.ids = np.array([self.arm.get_dof_index(n) for n in ARM])
        self.rail_goal = np.asarray(self.arm.get_joint_positions(joint_indices=self.rail_ids)).copy()
        self.heading = 0.
        origin = np.array(self.matrix(self.base).ExtractTranslation())
        self.position = origin + self.READY_OFFSET
        self.q = self.solve(self.position, 0., np.zeros(6), restarts=True)
        current = np.asarray(self.arm.get_joint_positions(joint_indices=self.ids)).copy()
        delta = self.q-current
        seconds = max(2., 1.5*np.max(np.abs(delta))/.65)
        frames = math.ceil(seconds/dt)
        for frame in range(1,frames+1):
            t = frame/frames
            target = current + delta*(t*t*(3.-2.*t))
            self.arm.apply_action(ArticulationAction(joint_positions=target,joint_indices=self.ids))
            yield from self.tick()
        yield from self.settle(.5)
        self.verify_ready_pose()

    def verify_ready_pose(self):
        actual = np.asarray(self.arm.get_joint_positions(joint_indices=self.ids))
        if np.max(np.abs(actual-self.q)) > .08:
            raise RuntimeError("Lab A arm did not reach its preparation pose")

    def solve(self, xyz, yaw, q, **kwargs):
        base = self.matrix(self.base)
        inv = base.GetInverse()
        angle = -math.radians(yaw)
        orientation = arm_model.rotation((0.,0.,1.),angle) @ np.diag([-1.,-1.,1.])
        return self.ik.solve(np.array(inv.Transform(Gf.Vec3d(*xyz))),q,
                             orientation=orientation,
                             clearance=lambda points: np.min(points[:,2]) > -.02, **kwargs)

    def tick(self):
        self.jaws.update_cables()
        yield

    def settle(self, seconds):
        for _ in range(math.ceil(seconds/self.dt)):
            yield from self.tick()

    def rail(self, x, y, *, check_lids=False, payload=()):
        target = np.array([x,y])
        initial = np.array(self.matrix(self.base).ExtractTranslation())
        stop = np.array(self.base_home.ExtractTranslation()) + [x,y,0.]
        if check_lids:
            measured = np.asarray(self.arm.get_joint_positions(joint_indices=self.ids))
            collision = LidCollision(self, measured, payload)
            blocked = collision.rail_interference(measured, stop)
            if blocked:
                xyz, hit = blocked
                raise NoStationRoute(f"Lab A rail sweep blocked at base {xyz.round(3)}: {hit}")
        for step in range(math.ceil(15/self.dt)):
            self.rail_goal += np.clip(target-self.rail_goal,
                                     -np.array([.075,.15])*self.dt,
                                      np.array([.075,.15])*self.dt)
            self.arm.apply_action(ArticulationAction(joint_positions=self.rail_goal.copy(),
                                                      joint_indices=self.rail_ids))
            yield from self.tick()
            live = np.array(self.matrix(self.base).ExtractTranslation())
            if check_lids:
                collision.base[3,:3] = live
                q = np.asarray(self.arm.get_joint_positions(joint_indices=self.ids))
                if not collision.clear(q):
                    rail_live = self.arm.get_joint_positions(joint_indices=self.rail_ids)
                    self.arm.apply_action(ArticulationAction(joint_positions=rail_live,
                                                             joint_indices=self.rail_ids))
                    raise RuntimeError(f"Lab A rail entered lid margin: {collision.interference(q)}")
            delta = np.abs(live-stop)
            if (np.max(np.abs(self.rail_goal-target)) < 1e-6 and
                    delta[0] <= .002 and delta[1] < .008 and delta[2] < .02):
                self.position += live-initial
                return
        raise RuntimeError(f"Lab A rail failed to reach {target.tolist()}, measured {live.tolist()}")

    def gantry_transfer(self, xyz, yaw, payload, *, descent=None, empty_descent=None, tilt=20.):
        ids = np.r_[self.rail_ids, self.ids]
        start = np.asarray(self.arm.get_joint_positions(joint_indices=ids)).copy()
        limits = []
        for axis in ("X", "Y"):
            joint = UsdPhysics.PrismaticJoint.Get(self.stage, f"{STAND}/Rail_{axis}")
            limits.append([joint.GetLowerLimitAttr().Get(), joint.GetUpperLimitAttr().Get()])
        collision = LidCollision(self, start[2:], payload, margin=.004, include_bay_geometry=True)
        hit = collision.live_interference()
        if hit:
            raise RuntimeError(f"Lab A gantry transfer already within lid margin: {hit}")

        def solve(point, displacement, seed):
            return self.solve(point - np.r_[displacement, 0.], yaw, seed)

        path = plan_gantry_transfer(collision, start[:2], np.array(limits).T, start[2:],
                                    xyz, solve, descent, tilt, empty_descent=empty_descent)
        if path is None:
            raise NoStationRoute(f"Lab A 8-axis RRT-Connect found no transfer to {xyz.round(3)}")
        print(f"[lab A] 8-axis RRT-Connect: {len(path)} waypoints, "
              f"rail XY (m)={np.round(np.array(path)[:, :2], 3).tolist()}", flush=True)
        speeds = np.r_[.075, .15, np.full(6, .65)]
        def command(state):
            self.arm.apply_action(ArticulationAction(joint_positions=state, joint_indices=ids))

        def check():
            hit = collision.live_interference()
            actual = np.asarray(self.arm.get_joint_positions(joint_indices=ids))
            if hit or not np.all(np.isfinite(actual)):
                if np.all(np.isfinite(actual)):
                    command(actual)
                raise RuntimeError(f"Lab A 8-axis transfer stopped: {hit or 'invalid feedback'}")
            return actual

        for a, b in zip(path, path[1:]):
            frames = max(1, math.ceil(1.5 * np.max(abs(b - a) / speeds) / self.dt))
            for frame in range(1, frames + 1):
                t = frame / frames
                command(a + (b - a) * t*t*(3.-2.*t))
                yield from self.tick()
                check()
        for _ in range(math.ceil(2. / self.dt)):
            yield from self.tick()
            error = abs(check() - path[-1])
            if np.max(error[:2]) < .001 and np.max(error[2:]) < .003:
                break
        else:
            raise RuntimeError(f"Lab A 8-axis transfer did not settle: {error.round(4)}")
        self.rail_goal, self.q = path[-1][:2].copy(), path[-1][2:].copy()
        self.position, self.heading = xyz.copy(), yaw

    def move(self, xyz, yaw=None, *, carrying=False, tube_vertical=False,
             station=False, payload=(), vertical_goal=None, cap_transfer=False):
        xyz = np.array(xyz)
        yaw = self.heading if yaw is None else yaw
        delta = (yaw-self.heading+180.)%360.-180.
        speed_scale = 1.0 if tube_vertical else (1.20 if carrying else 2.0)
        n = max(18, math.ceil(np.linalg.norm(xyz-self.position)/(.12*speed_scale*self.dt)),
                math.ceil(abs(delta)/(50*speed_scale*self.dt)))

        def nominal(seed):
            for i in range(1,n+1):
                t = i/n
                p = self.position+(xyz-self.position)*t
                seed = self.solve(p,self.heading+delta*t,seed)
                yield seed

        targets = nominal(self.q)
        if station:
            measured = np.asarray(self.arm.get_joint_positions(joint_indices=self.ids)).copy()
            collision = LidCollision(self, measured, payload)
            if not collision.clear(measured):
                hit = collision.interference(measured) if np.all(np.isfinite(measured)) else None
                raise RuntimeError(f"Lab A lid clearance: invalid start pose; "
                                   f"{hit or 'joint limits or non-finite joint positions'}")
            planned = [measured]
            collision_sample = None
            if vertical_goal is not None:
                buffered = LidCollision(self, measured, payload, margin=.024)

            def approach_clear(q):
                if vertical_goal is None:
                    return True
                if not collision.clear(q) or not buffered.clear(q):
                    return False
                for point in np.linspace(xyz, vertical_goal, 25)[1:]:
                    try:
                        next_q = self.solve(point, yaw, q)
                    except RuntimeError:
                        return False
                    if not edge_free(q, next_q, collision.clear):
                        return False
                    q = next_q
                return True

            def nominal_clear(q):
                nonlocal collision_sample
                clear = collision.clear(q)
                if not clear:
                    collision_sample = q
                return clear

            try:
                planned.extend(nominal(measured))
                blocked = (any(not edge_free(a, b, nominal_clear)
                               for a, b in zip(planned, planned[1:]))
                           or not approach_clear(planned[-1]))
            except RuntimeError:
                blocked = True
            if blocked:
                if self.depth_obstacles and collision_sample is not None:
                    hit = collision.interference(collision_sample)
                    if hit:
                        print(f"[lab A] Nominal path blocked: {hit}", flush=True)
                if tube_vertical:
                    reason = (collision.interference(collision_sample) if collision_sample is not None
                              else "no valid vertical IK path")
                    raise NoStationRoute(f"Lab A vertical insertion/extraction blocked: {reason}")
                floor = min(self.position[2], xyz[2])-.008
                if cap_transfer:
                    tcp, _, _, _ = self.ik.pose(measured)
                    measured_z = (np.r_[tcp, 1.] @ collision.base)[2]
                    floor = min(floor, max(measured_z-.003, min(self.position[2], xyz[2])-.025))

                def valid(q):
                    return collision.detour_clear(q, floor, tilt_deg=45. if cap_transfer else 20.,
                                                  min_payload_z=.755 if cap_transfer else None)

                if not valid(measured):
                    raise NoStationRoute("Lab A RRT-Connect start violates the transfer constraints "
                                         f"(TCP floor={floor:.3f} m)")

                # The nominal wrist orientation is retained at the goal.
                # Try the opposite elbow branch if the nominal goal is itself obstructed.
                seed = planned[-1]
                alternate = seed.copy()
                alternate[1] += seed[2] * .9
                alternate[2] *= -1.
                alternate[4] += seed[2]
                # Across the base axis, IK seeded from the straight approach
                # can miss the shoulder-turn configurations of the same goal.
                shoulder_turn = np.array([np.pi, 0., 0., 0., 0., np.pi-abs(math.radians(delta))])
                guesses = [seed, alternate, measured, measured+shoulder_turn, measured-shoulder_turn]
                if vertical_goal is not None:
                    flipped = alternate.copy()
                    flipped[[3, 5]] += np.pi
                    flipped[4] *= -1.
                    guesses.extend((flipped, flipped-[0, 0, 0, 2*np.pi, 0, 2*np.pi]))
                    rng = np.random.default_rng(42)
                    guesses.extend(rng.uniform(-2.5, 2.5, (16, 6)))
                if cap_transfer:
                    # Seed the trees with IK samples in free space on both sides
                    # of the nominal line. These samples are never mandatory waypoints.
                    for fraction in (.25, .5, .75):
                        location = self.position + (xyz-self.position)*fraction
                        for offset in ((-.12,0,0), (.12,0,0), (-.10,0,.08),
                                       (.10,0,.08), (0,0,.13)):
                            try:
                                guide = self.solve(location+offset, self.heading+delta*fraction, measured)
                            except RuntimeError:
                                continue
                            if valid(guide):
                                planned.append(guide)
                goals = []
                approach_rejected = 0
                searched = 0
                detour = None
                for guess in guesses:
                    try:
                        goal = self.solve(xyz,yaw,guess)
                    except RuntimeError:
                        continue
                    if any(np.max(np.abs(goal-previous)) < .01 for previous in goals):
                        continue
                    goals.append(goal)
                    if not approach_clear(goal):
                        approach_rejected += 1
                        continue
                    if not valid(goal):
                        continue
                    searched += 1
                    detour = rrt_connect(measured, goal, self.ik.limits, valid, planned + [goal],
                                         iterations=2600 if cap_transfer else 1600,
                                         seed=42+searched if cap_transfer else 42)
                    if detour is not None:
                        break
                if detour is None:
                    raise NoStationRoute(f"Lab A RRT-Connect found no collision-free route to {xyz.round(3)} "
                                         f"(IK goals={len(goals)}, approach rejected={approach_rejected}, "
                                         f"RRT searches={searched})")
                print(f"[lab A] RRT-Connect: nominal path blocked; goal={xyz.round(3)}, "
                      f"{len(detour)} collision-checked waypoints", flush=True)
                target_steps = []
                for a, b in zip(detour, detour[1:]):
                    frames = max(1, math.ceil(1.5*np.max(np.abs(b-a))/(.65*self.dt)))
                    for i in range(1, frames+1):
                        t = i/frames
                        target_steps.append(a+(b-a)*t*t*(3.-2.*t))
                targets = target_steps
            else:
                targets = planned[1:]

        def check_tracking():
            actual = np.asarray(self.arm.get_joint_positions(joint_indices=self.ids))
            hit = collision.live_interference()
            if hit or not collision.clear(actual):
                self.arm.apply_action(ArticulationAction(joint_positions=actual,
                                                         joint_indices=self.ids))
                raise RuntimeError(f"Lab A lid clearance: {hit or collision.interference(actual) or 'joint limits'}")

        for self.q in targets:
            self.arm.apply_action(ArticulationAction(joint_positions=self.q,joint_indices=self.ids))
            yield from self.tick()
            if station:
                check_tracking()
        for _ in self.settle(.45):
            yield
            if station:
                check_tracking()
        if station and vertical_goal is not None:
            # Wait for the driven joints to settle before taking a new USD
            # geometry snapshot at the tray approach.
            for _ in range(math.ceil(1.2/self.dt)):
                actual = np.asarray(self.arm.get_joint_positions(joint_indices=self.ids))
                error = np.max(np.abs(actual-self.q))
                if error <= .012:
                    break
                yield from self.tick()
                check_tracking()
            else:
                raise RuntimeError(f"Lab A cap approach did not settle; joint error={math.degrees(error):.2f}°")
            live = LidCollision(self, actual, payload)
            if not live.clear(actual):
                self.arm.apply_action(ArticulationAction(joint_positions=actual,joint_indices=self.ids))
                raise RuntimeError(f"Lab A cap approach measured clearance failed: {live.interference(actual)}; "
                                   f"joint error={math.degrees(error):.2f}°")
            print(f"[lab A] Cap tray approach settled; joint error={math.degrees(error):.2f}°; "
                  "live lid clearance passed", flush=True)
        self.position, self.heading = xyz,yaw

    def clear_lid_sweep(self, start, end, payload):
        """Find a nearby pose reachable before moving the lid."""
        origin = self.position.copy()
        # Prefer small retreats toward the AMR, then try either side.
        offsets = [
            (-.08, 0., 0.), (-.15, 0., 0.), (-.22, 0., 0.),
            (-.08, .08, 0.), (-.08, -.08, 0.),
            (-.15, .12, 0.), (-.15, -.12, 0.),
            (-.18, 0., .06), (-.22, .12, .06), (-.22, -.12, .06),
            (0., 0., .08), (-.08, 0., .10), (-.15, 0., .10),
        ]
        attempted = set()
        for _ in range(3):
            measured = np.asarray(self.arm.get_joint_positions(joint_indices=self.ids))
            collision = LidCollision(self, measured, payload)
            hit = collision.lid_sweep_interference(measured, start, end)
            if hit is None:
                return
            buffered = LidCollision(self, measured, payload, margin=.012, include_bay_geometry=True)
            for index, offset in enumerate(offsets):
                if index in attempted:
                    continue
                target = origin + offset
                q = measured
                count = max(18, math.ceil(np.linalg.norm(target-self.position)/(.144*self.dt)))
                for xyz in np.linspace(self.position, target, count+1)[1:]:
                    try:
                        next_q = self.solve(xyz, self.heading, q)
                    except RuntimeError:
                        break
                    if not edge_free(q, next_q, collision.clear):
                        break
                    q = next_q
                else:
                    if buffered.lid_sweep_interference(q, start, end) is None:
                        attempted.add(index)
                        print(f"[lab A] Lid sweep retreat to {target.round(3)} m", flush=True)
                        yield from self.move(target, carrying=True, station=True, payload=payload)
                        break
            else:
                return

    def lid(self, opened, *, payload=(), allow_retreat=False):
        attr = self.bay.GetChild("Lid").GetAttribute("xformOp:rotateX")
        old = attr.Get()
        end = BAY_LID_OPEN_DEG if opened else 0.
        if self.depth_test:
            self.depth_test.reset()
        if allow_retreat:
            yield from self.clear_lid_sweep(old, end, payload)
        measured = np.asarray(self.arm.get_joint_positions(joint_indices=self.ids))
        hit = LidCollision(self, measured, payload).lid_sweep_interference(measured, old, end)
        if hit:
            angle, parts = hit
            raise RuntimeError(f"Lab A lid sweep blocked at {angle:.1f}°: {parts}")
        if opened and self.depth_test:
            yield from self.depth_test.capture_closed()
        for frame in range(1,61):
            t = frame/60.
            attr.Set(old+(end-old)*t*t*(3.-2.*t))
            yield from self.tick()
        if opened and self.depth_test:
            yield from self.depth_test.capture_open()

    def joint(self, name, primary, secondary, frame):
        with Usd.EditContext(self.stage, self.stage.GetSessionLayer()):
            path = f"{self.tmp}/{name}"
            joint = UsdPhysics.FixedJoint.Define(self.stage,path)
            for i, prim in enumerate((primary,secondary)):
                local = frame * self.matrix(prim).GetInverse() if prim else frame
                if i == 0:
                    if prim:
                        joint.CreateBody0Rel().SetTargets([prim.GetPath()])
                    joint.CreateLocalPos0Attr(Gf.Vec3f(local.ExtractTranslation()))
                    joint.CreateLocalRot0Attr(Gf.Quatf(local.ExtractRotationQuat()))
                else:
                    joint.CreateBody1Rel().SetTargets([prim.GetPath()])
                    joint.CreateLocalPos1Attr(Gf.Vec3f(local.ExtractTranslation()))
                    joint.CreateLocalRot1Attr(Gf.Quatf(local.ExtractRotationQuat()))
            joint.CreateExcludeFromArticulationAttr(True)
            joint.CreateCollisionEnabledAttr(False)
            return path

    def remove(self, path):
        with Usd.EditContext(self.stage, self.stage.GetSessionLayer()):
            self.stage.RemovePrim(path)

    def pose(self, rack_frame):
        return np.array(rack_frame.Transform(Gf.Vec3d(.06,.04,.083)))

    def slot_points(self, frame):
        return [np.array(frame.Transform(Gf.Vec3d(.0225+(c-1)*.025,.015+(r-1)*.025,.008)))
                for r,c in SLOTS]

    def verify_slots(self, tubes, frame, tolerance=.012, *, stage_label="after release"):
        slots = {}
        available = list(zip(SLOTS,self.slot_points(frame)))
        for tube in tubes:
            pos = np.array(self.matrix(tube).ExtractTranslation())
            index = min(range(len(available)),key=lambda i: np.linalg.norm(available[i][1]-pos))
            (row,col),expected = available.pop(index)
            delta = (pos-expected)*1000
            if np.linalg.norm(delta) > tolerance*1000:
                dx,dy,dz = delta
                raise RuntimeError(f"{stage_label}: tube {tube.GetName()} did not settle at slot {row}-{col}: "
                                   f"ΔX={dx:+.1f}, ΔY={dy:+.1f}, ΔZ={dz:+.1f} mm")

            slots[tube.GetPath()] = (row, col)
        return slots

    def match_jaws(self, tubes):
        available = list(tubes)
        held = {}
        for slot, body_path in self.slides.bodies.items():
            body = self.stage.GetPrimAtPath(body_path)
            frame = self.matrix(body)
            tip = frame.ExtractTranslation()
            def gap(tube):
                return (self.matrix(tube.GetChild("Cap")).Transform(Gf.Vec3d(0,0,.004))-tip).GetLength()
            tube = min(available,key=gap)
            if gap(tube) > .009:
                raise RuntimeError(f"Lab A jaw {slot} misses tube by {gap(tube)*1000:.1f} mm")
            held[slot] = (tube, body, frame)
            available.remove(tube)
        return held

    @staticmethod
    def cap_alignment(cap, frame):
        up = cap.TransformDir(Gf.Vec3d(0.,0.,1.)).GetNormalized()
        toward = frame.TransformDir(Gf.Vec3d(0.,0.,1.)).GetNormalized()
        delta = frame.ExtractTranslation()-cap.Transform(Gf.Vec3d(0.,0.,.004))
        axial = Gf.Dot(delta,up)
        lateral = (delta-axial*up).GetLength()
        return axial,lateral,Gf.Dot(toward,up)

    def grip(self, tubes, *, dock=False):
        held = self.match_jaws(tubes)
        if dock:
            for slot,(tube,_,frame) in held.items():
                axial,lateral,direction = self.cap_alignment(self.matrix(tube.GetChild("Cap")),frame)
                if not (-.0005 <= axial <= .001 and lateral <= .002 and direction < -.996):
                    raise RuntimeError(f"Dock jaw {slot} misaligned: "
                                       f"XY={lateral*1000:.1f} mm, axial={axial*1000:+.1f} mm")
        joints = []
        for slot,(tube,body,frame) in held.items():
            self.jaws.jaw(slot,1.)
            joints.append(self.joint(f"Grip_{slot[0]}_{slot[1]}",body,tube,frame))
        return joints, held

    def release(self,joints):
        for path in joints:
            self.remove(path)
        for slot in self.slides.bodies:
            self.jaws.jaw(slot,0.)

    def caps(self, held, proxies, removing):
        with Usd.EditContext(self.stage,self.stage.GetSessionLayer()):
            if removing:
                for slot,(tube,body,_) in held.items():
                    cap = tube.GetChild("Cap")
                    rotator = self.jaws.rotators[slot]
                    shape = UsdGeom.Cylinder.Define(self.stage,f"{self.tmp}/Cap_{slot[0]}_{slot[1]}")
                    shape.CreateRadiusAttr(.008)
                    shape.CreateHeightAttr(.008)
                    shape.CreateDisplayColorAttr(cap.GetAttribute("primvars:displayColor").Get())
                    op = shape.AddTransformOp()
                    local = self.matrix(cap)*self.matrix(rotator).GetInverse()
                    proxies[slot]=(op,local)
                    UsdGeom.Imageable(cap).MakeInvisible()
                    UsdPhysics.CollisionAPI(cap).CreateCollisionEnabledAttr(False)
                    self.jaws.jaw(slot,1.)
                    self.changed.append(tube)
        for i in range(121):
            f = i/120 if removing else 1.-i/120
            for slot,(op,local) in proxies.items():
                self.jaws.rotators[slot].GetAttribute("xformOp:rotateZ").Set(720.*f)
                self.slides.move(slot,-.012*f)
                op.Set(local*self.matrix(self.jaws.rotators[slot]))
            yield from self.tick()
        if not removing:
            with Usd.EditContext(self.stage,self.stage.GetSessionLayer()):
                for slot,(tube,_,_) in held.items():
                    tube.GetChild("Cap").GetAttribute("visibility").Clear()
                    tube.GetChild("Cap").GetAttribute("physics:collisionEnabled").Clear()
                    self.remove(f"{self.tmp}/Cap_{slot[0]}_{slot[1]}")
                    self.jaws.jaw(slot,0.)

    def carry_caps(self, proxies, motion):
        for _ in motion:
            for slot,(op,local) in proxies.items():
                op.Set(local*self.matrix(self.jaws.rotators[slot]))
            yield

    def wind_dock(self, start, end, *, speed=DOCK_WIRE_SPEED):
        distance = max(abs(end[slot]-start[slot]) for slot in start)
        seconds = max(.3,distance/speed)
        frames = math.ceil(seconds/self.dt)
        for frame in range(1,frames+1):
            f = frame/frames
            for slot in self.slides.bodies:
                self.slides.move(slot,start[slot]+(end[slot]-start[slot])*f)
            yield from self.tick()
        yield from self.settle(.45)

    def tune_dock_height(self, tubes, targets, nominal):
        for _ in range(2):
            corrected = targets.copy()
            for slot,(tube,_,frame) in self.match_jaws(tubes).items():
                axial,lateral,direction = self.cap_alignment(self.matrix(tube.GetChild("Cap")),frame)
                if lateral > .002 or direction >= -.996:
                    raise RuntimeError(f"Dock jaw {slot} cannot align: XY={lateral*1000:.1f} mm")
                corrected[slot] = float(np.clip(targets[slot]+axial-.00025,
                                                max(0.,nominal-.002),
                                                min(self.slides.STROKE,nominal+.002)))
            if max(abs(targets[slot]-value) for slot,value in corrected.items()) < .00005:
                return
            yield from self.wind_dock(targets,corrected)
            targets.update(corrected)

    def verify_wire_clearance(self, rack, tubes, *, phase="AMR wire-only lift"):
        bounds = UsdGeom.BBoxCache(Usd.TimeCode.Default(),
                                  [UsdGeom.Tokens.default_, UsdGeom.Tokens.render])
        rack_bounds = [bounds.ComputeWorldBound(child).ComputeAlignedRange()
                       for child in rack.GetChildren()
                       if not child.GetName().startswith("Tube_")]
        rack_top = max(box.GetMax()[2] for box in rack_bounds if not box.IsEmpty())
        tube_bottom = min(bounds.ComputeWorldBound(tube).ComputeAlignedRange().GetMin()[2]
                          for tube in tubes)
        clearance = tube_bottom-rack_top
        if clearance < DOCK_EXTRACTION_CLEARANCE:
            raise RuntimeError(f"{phase}: tube still in the rack, clearance={clearance*1000:+.1f} mm")
        print(f"[lab A] {phase} cleared all 12 tubes by {clearance*1000:.1f} mm", flush=True)

    def unload_dock(self, handoff, measured, tubes, *, lock_amr=True):
        dock_xy = np.asarray(measured["xy"])
        if dock_xy.shape != (2,) or np.linalg.norm(dock_xy-handoff.rack_center()[:2]) > .025:
            raise RuntimeError("Dock CCTV disagrees with the AMR rack position")
        if lock_amr:
            handoff.engage_loading_lock()
            yield from self.settle(.3)
        dock_yaw = (float(measured["yaw"])+90)%180-90
        dock = np.array([*dock_xy,handoff.rack_center()[2]+.083])
        # A higher approach keeps the attached load clear while the beam returns home.
        yield from self.rail(-.32,float(np.clip(dock[1]-4.5,-.7,.7)))
        yield from self.move(dock+[0,0,.12],dock_yaw)
        payout = min(DOCK_PAYOUT,self.slides.STROKE-.002)
        zero = dict.fromkeys(self.slides.bodies,0.)
        extended = dict.fromkeys(self.slides.bodies,payout)
        yield from self.move(dock+[0,0,payout],dock_yaw,tube_vertical=True)
        self.switch_camera("DockGripClose")
        yield from self.wind_dock(zero,extended)
        yield from self.tune_dock_height(tubes,extended,payout)
        joints,_ = self.grip(tubes,dock=True)
        yield from self.wind_dock(extended,zero)
        self.verify_wire_clearance(handoff.rack,tubes)
        yield from self.move(dock+[0,0,.14],carrying=True,tube_vertical=True)
        if any(self.matrix(tube).ExtractTranslation()[2] < dock[2]+.025 for tube in tubes):
            raise RuntimeError("AMR unload did not lift all 12 tubes")
        self.switch_camera("tset2")
        yield from self.rail(0.,0.)
        return joints

    def run(self, handoff, measured, report, send_return, output_request, output_result):
        tubes = handoff.rack_tubes()
        if len(tubes) != 12:
            raise RuntimeError("Lab A requires 12 dynamic red tubes")
        joints = yield from self.unload_dock(handoff, measured, tubes)
        report("amr_path_clear",tubes_lifted=12,rail_x_m=float(
            self.matrix(self.base).ExtractTranslation()[0]-self.base_home.ExtractTranslation()[0]))
        yield from handoff.level_deck(self.dt,level=False)
        handoff.release_loading_lock()
        send_return()

        yield from self.inspect_and_store(tubes,joints,report,output_request,output_result)

    def scan_tubes(self, tubes, joints, report, zero, extended, stroke, inspections=None):
        """Seat the capped load, turn each socket once and retrieve the load."""
        if len(self.scan_rotors) != 12:
            raise RuntimeError("Lab A requires a 12-position specimen scanner")
        scanner_matrix = self.matrix(self.scanner)
        target = np.array(scanner_matrix.Transform(Gf.Vec3d(0, 0, SCANNER_CAP_TOP_Z)))
        above = target+[0,0,.14]
        wire_pose = target+[0,0,stroke]
        yield from self.gantry_transfer(above, 0., tubes, descent=wire_pose)
        yield from self.move(wire_pose,carrying=True,tube_vertical=True,station=True,payload=tubes)
        yield from self.wind_dock(zero,extended,speed=BAY_INSERT_SPEED)

        available = list(tubes)
        fixtures = []
        for rotor in self.scan_rotors:
            seat = np.array(self.matrix(rotor).Transform(Gf.Vec3d(0,0,SCANNER_SEAT_Z)))
            tube = min(available,key=lambda t: np.linalg.norm(
                np.array(self.matrix(t).ExtractTranslation())-seat))
            delta_mm = (np.array(self.matrix(tube).ExtractTranslation())-seat)*1000
            error = np.linalg.norm(delta_mm)/1000
            if error > .0025:
                raise RuntimeError(f"Scanner slot {rotor.GetParent().GetName()} seat error: {error*1000:.3f} mm; "
                                   f"world ΔXYZ (mm)={delta_mm.round(3).tolist()}")
            available.remove(tube)
            fixtures.append((rotor,tube))
        joints_on_rotors = [
            self.joint(f"Scan_{rotor.GetParent().GetName()}",rotor,tube,self.matrix(tube))
            for rotor,tube in fixtures
        ]
        self.release(joints)
        report("scanner_loaded",count=len(fixtures))
        yield from self.wind_dock(extended,zero)
        yield from self.move(above,tube_vertical=True,station=True)

        initial = [self.matrix(tube).TransformDir(Gf.Vec3d(1,0,0)).GetNormalized()
                   for _,tube in fixtures]
        angles = [rotor.GetAttribute("xformOp:rotateZ") for rotor,_ in fixtures]
        half_frames = max(1,math.ceil(2./self.dt))
        report("scanner_rotating",count=len(fixtures))
        for step in range(1,2*half_frames+1):
            angle = 180.*step/half_frames
            for attr in angles:
                attr.Set(angle)
            yield from self.tick()
            if step == half_frames:
                yield from self.settle(.15)
                for (rotor,tube),direction in zip(fixtures,initial):
                    live = self.matrix(tube).TransformDir(Gf.Vec3d(1,0,0)).GetNormalized()
                    if Gf.Dot(live,direction) > -.96:
                        raise RuntimeError(f"Scanner tube rotation did not follow slot {rotor.GetParent().GetName()}")
        yield from self.settle(.15)
        report("scanner_rotation_complete",count=len(fixtures),degrees=360)
        if inspections is not None:
            textures = [tube.GetChild("TubeBody").GetChild("PatientLabel").GetChild("Sticker")
                        .GetChild("Print").GetAttribute("inputs:file").Get().path for _, tube in fixtures]
            # Decode the printed label assets in the system OpenCV environment.
            decoded = subprocess.run(
                ["/usr/bin/python3", "-I", str(Path(__file__).with_name("decode_specimen_labels.py")), *textures],
                capture_output=True, text=True, timeout=15, env={"PATH": "/usr/bin:/bin"})
            if decoded.returncode:
                raise RuntimeError(f"Scanner label decode failed: {decoded.stderr[-500:]}")
            ids = json.loads(decoded.stdout)
            if len(ids) != 12 or len(set(ids)) != 12 or any(i not in PATIENT_NAMES for i in ids):
                raise RuntimeError("Scanner requires twelve distinct registered specimen IDs")
            for (rotor, tube), patient_id in zip(fixtures, ids):
                slot, result = inspections[tube.GetPath()]
                report("specimen_scanned", ID=patient_id, name=PATIENT_NAMES[patient_id],
                       slot=slot, scanner_slot=str(rotor.GetParent().GetName()), exam_result=result)

        yield from self.move(wire_pose,tube_vertical=True,station=True)
        yield from self.wind_dock(zero,extended,speed=BAY_INSERT_SPEED)
        joints,_ = self.grip(tubes)
        for fixture in joints_on_rotors:
            self.remove(fixture)
        yield from self.tick()
        yield from self.wind_dock(extended,zero)
        yield from self.move(above,carrying=True,tube_vertical=True,station=True,payload=tubes)
        return joints

    def inspect_and_store(self, tubes, joints, report, output_request, output_result):
        with Usd.EditContext(self.stage, self.stage.GetSessionLayer()):
            for tube, patient_id in zip(tubes, PATIENT_NAMES, strict=True):
                label = tube.GetChild("TubeBody").GetChild("PatientLabel")
                label.GetAttribute("specimen:patientId").Set(patient_id)
                texture = Path(__file__).with_name("specimen_qr_labels") / (patient_id + ".png")
                label.GetChild("Sticker").GetChild("Print").GetAttribute("inputs:file").Set(Sdf.AssetPath(str(texture)))
        bay_frame = self.matrix(self.tray.GetChild("Rack"))
        tray_frame = self.matrix(self.cap_tray)
        at_bay = self.pose(bay_frame)
        above_bay = at_bay+[0,0,.14]
        bay_rail_y = float(np.clip(at_bay[1]-4.5,-.7,.7))
        yield from self.rail(0.,bay_rail_y)
        # Open from the current pose if the sweep is clear; otherwise find a retreat.
        yield from self.lid(True,payload=tubes,allow_retreat=True)
        report("bay_opened",bay=1)
        stroke = min(BAY_INSERT_STROKE,self.slides.STROKE-.002)
        if stroke < .075:
            raise RuntimeError("Bay 1 tool has insufficient wire stroke for vertical insertion")
        yield from self.gantry_transfer(above_bay, 90., tubes, descent=at_bay+[0,0,stroke],
                                        empty_descent=at_bay)
        slot_xy = np.asarray(self.slot_points(bay_frame))[:,:2]
        for label in ("before wait", "after wait"):
            if label == "after wait":
                yield from self.settle(2.)
            cache = UsdGeom.XformCache()
            tube_xy = np.asarray([cache.GetLocalToWorldTransform(tube).ExtractTranslation()
                                  for tube in tubes])[:,:2]
            nearest = np.min(np.linalg.norm(tube_xy[:,None,:]-slot_xy[None,:,:],axis=2),axis=1)
            print(f"[lab A] Bay 1 alignment {label}: max XY error={nearest.max()*1000:.1f} mm",
                  flush=True)
        yield from self.move(at_bay+[0,0,stroke],90.,carrying=True,tube_vertical=True,station=True,payload=tubes)
        zero = dict.fromkeys(self.slides.bodies,0.)
        extended = dict.fromkeys(self.slides.bodies,stroke)
        yield from self.wind_dock(zero,extended,speed=BAY_INSERT_SPEED)
        self.verify_slots(tubes,bay_frame,tolerance=.0025,stage_label="Bay 1 before jaw release")
        print("[lab A] Bay 1: 12 tube bottoms at target depth; opening jaws",flush=True)
        self.release(joints)
        yield from self.wind_dock(extended,zero)
        occupied = self.verify_slots(tubes,bay_frame,tolerance=.003,stage_label="Bay 1 after jaw release")
        fixtures = [self.joint(f"Fixture_{i}",None,tube,self.matrix(tube)) for i,tube in enumerate(tubes)]
        report("tubes_clamped",count=12,bay=1)
        try:
            yield from self.move(at_bay,90.,tube_vertical=True,station=True)
        except NoStationRoute as exc:
            # The vertical motion was rejected in preflight, before sending joint targets.
            print(f"[lab A] Replanning empty gripper cap approach with XY rail: {exc}", flush=True)
            yield from self.gantry_transfer(above_bay, 90., (), descent=at_bay)
            yield from self.move(at_bay,90.,tube_vertical=True,station=True)
        temporary,held=self.grip(tubes)
        self.release(temporary)
        proxies={}
        yield from self.caps(held,proxies,True)
        cap_parts = [op.GetAttr().GetPrim() for op, _ in proxies.values()]
        yield from self.carry_caps(proxies,self.move(above_bay,carrying=True,station=True,
                                                     payload=cap_parts,cap_transfer=True))
        self.switch_camera("tset3")
        cap_xyz = np.array(tray_frame.Transform(Gf.Vec3d(0,0,.003)))
        for height in (.08, .13, .18, .23):
            cap_above = cap_xyz + [0, 0, height]
            try:
                yield from self.carry_caps(proxies, self.gantry_transfer(
                    cap_above, self.heading, cap_parts, descent=cap_xyz, tilt=45.))
                break
            except NoStationRoute as exc:
                print(f"[lab A] Cap tray approach +{height:.2f} m rejected: {exc}", flush=True)
        else:
            raise NoStationRoute("Lab A found no 8-axis approach to the cap tray")
        yield from self.carry_caps(proxies,self.move(cap_xyz,carrying=True,tube_vertical=True,station=True,payload=cap_parts))
        for slot in proxies:
            self.jaws.jaw(slot,0.)
        report("caps_parked",count=12)
        yield from self.move(cap_above,tube_vertical=True,station=True)
        yield from self.lid(False,allow_retreat=True)
        led = self.bay.GetChild("StatusLED").GetAttribute("primvars:displayColor")
        led.Set([Gf.Vec3f(.95,.57,.08)])
        yield from self.settle(4.)
        with Usd.EditContext(self.stage,self.stage.GetSessionLayer()):
            for tube in tubes:
                tube.GetChild("TubeBody").GetAttribute("primvars:displayColor").Set([BROWN])
        led.Set([Gf.Vec3f(.18,.70,.24)])
        inspections = {path: (f"{r}-{c}", "양성" if (r,c) in {(1,3),(2,2),(3,4)} else "음성")
                       for path, (r,c) in occupied.items()}
        report("inspection_complete",count=12,bay=1,slot_results=dict(inspections.values()))
        yield from self.lid(True,allow_retreat=True)
        if not np.allclose(self.position,cap_above):
            yield from self.move(cap_above,station=True,vertical_goal=cap_xyz)
        yield from self.move(cap_xyz,tube_vertical=True,station=True)
        for slot in proxies:
            self.jaws.jaw(slot,1.)
        yield from self.carry_caps(proxies,self.move(cap_above,carrying=True,tube_vertical=True,
                                                     station=True,payload=cap_parts))
        yield from self.carry_caps(proxies, self.gantry_transfer(
            above_bay, self.heading, cap_parts, descent=at_bay, tilt=45.))
        self.switch_camera("BayCapsClose")
        yield from self.carry_caps(proxies,self.move(at_bay,carrying=True,tube_vertical=True,station=True,payload=cap_parts))
        yield from self.caps(held,proxies,False)
        self.switch_camera("tset3")
        report("caps_closed",count=12)
        # Let the jaw slides settle after the cap screw stroke before re-gripping.
        yield from self.settle(.45)
        joints,_ = self.grip(tubes)
        yield from self.settle(.25)
        report("tubes_regripped",count=len(joints))
        for path in fixtures:
            self.remove(path)
        yield from self.tick()
        report("tubes_unlocked",count=12)
        yield from self.move(at_bay+[0,0,.03],carrying=True,tube_vertical=True,station=True,payload=tubes)
        yield from self.move(above_bay,carrying=True,tube_vertical=True,station=True,payload=tubes)
        self.verify_wire_clearance(self.tray.GetChild("Rack"),tubes,
                                   phase="Bay 1 post-inspection lift")
        report("tubes_removed_from_bay",count=12,bay=1)
        yield from self.lid(False,payload=tubes,allow_retreat=True)
        joints = yield from self.scan_tubes(tubes,joints,report,zero,extended,stroke,inspections)
        output_request()
        for _ in range(math.ceil(35/self.dt)):
            if output_result() is not None:
                break
            yield from self.tick()
        else:
            raise RuntimeError("Output CCTV did not verify an empty 3×4 rack")
        result=output_result()
        rack_name = result.get("rack")
        if rack_name not in LAB_A_OUTPUT_RACKS:
            raise RuntimeError(f"Output CCTV returned unknown rack {rack_name!r}")
        output_frame = self.matrix(self.stage.GetPrimAtPath(f"{ROOT}/{rack_name}/Rack"))
        destination=self.pose(output_frame)
        xy=np.asarray(result["xy"])
        if np.linalg.norm(xy-destination[:2]) > .035:
            raise RuntimeError(f"Output CCTV result outside {rack_name}")
        destination[:2]=xy
        yaw = (float(result["yaw"])+90.)%180.-90.
        yield from self.gantry_transfer(destination+[0,0,.13], yaw, tubes,
                                        descent=destination+[0,0,stroke])
        yield from self.move(destination+[0,0,stroke],carrying=True,tube_vertical=True)
        yield from self.wind_dock(zero,extended,speed=BAY_INSERT_SPEED)
        self.verify_slots(tubes,output_frame,tolerance=.0025,
                          stage_label=f"{rack_name} before jaw release")
        self.release(joints)
        yield from self.wind_dock(extended,zero)
        yield from self.move(destination+[0,0,.13])
        yield from self.settle(.5)
        self.verify_slots(tubes,output_frame)
        for tube in tubes:
            cap = UsdGeom.Imageable(tube.GetChild("Cap"))
            if cap.ComputeVisibility() == UsdGeom.Tokens.invisible:
                raise RuntimeError(f"Missing installed cap on {tube.GetName()} in output rack")
        report("tubes_stored",count=12,rack=rack_name)
        yield from self.rail(0.,0.)
        ready = np.array(self.matrix(self.base).ExtractTranslation()) + self.READY_OFFSET
        yield from self.move((12.18,4.29,1.00),0.)
        yield from self.move(ready,0.)
        self.verify_ready_pose()
        report("arm_ready")
