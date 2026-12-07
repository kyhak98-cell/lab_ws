"""One camera-driven mixed-rack sorting cycle on the V5 hospital conveyor."""

import argparse
import json
import math
import random
from pathlib import Path
import sys
import traceback
import uuid

import numpy as np

from conveyor_sort_camera import CENTER, SPAN, TABLE_CENTER

HERE = Path(__file__).resolve().parent
LAB = HERE.parent / "specimen_lab"
PROJECT = HERE.parents[2] / "2026-11-27/https-chatgpt-com-share-6b094871-1198"
SCENE = PROJECT / "outputs/객체탐지/09_새맵_탁자상판_회색/hospital_lobby_shared_reach.usda"
sys.path.insert(0, str(LAB))
import m0609_2fg14_l_tip as arm_model
from m0609_2fg14_l_tip import ARM, ArmIK

COLLECTION = "/Hospital/Furniture/Collection"
ROBOT = f"{COLLECTION}/StandUpper/ArmMount/M0609_2FG14"
BELT = f"{COLLECTION}/SpecimenConveyor"
TRIAL = "/ConveyorSortTest"
RACK = LAB / "loaded-blood-tube-rack.usda"
DT = 1 / 60
BELT_SPEED = .15
TABLE_Z = .75
SAFE_Z = 1.08
PARK = (2.09, 3.48, SAFE_Z)
PICK_ENTRY = (1.63, 3.48, SAFE_Z)
COLORS = {"RED": (.90, .05, .05), "BLUE": (.05, .15, .90)}
DESTINATIONS = {"RED": (2.57, 3.17), "BLUE": (2.57, 2.83)}
SLOTS = [(r, c) for r in range(3) for c in range(4)]


def points(center, yaw):
    angle = math.radians(yaw)
    rotation = np.array([[math.cos(angle), -math.sin(angle)],
                         [math.sin(angle), math.cos(angle)]])
    return [np.array(center) + rotation @ np.array([(c - 1.5)*.025, (r - 1)*.025])
            for r, c in SLOTS]


def plan_pose(slots, center, yaw):
    """Use the measured yaw and center to reconstruct the slot lattice."""
    lattice = np.array(points(center, yaw))
    observations = np.array([slot["xy"] for slot in slots])
    distance = np.linalg.norm(observations[:, None] - lattice[None, :], axis=2)
    matches = np.argmin(distance, axis=1)
    if len(set(matches)) != 12 or np.max(np.min(distance, axis=1)) > .009:
        raise RuntimeError("Vision slots do not agree with the calibrated rack pose")
    return [(slot["state"], point) for slot, point in zip(slots, lattice[matches])]


def run(app, args):
    import omni.timeline
    import omni.usd
    from isaacsim.core.api import SimulationContext
    from isaacsim.core.prims import SingleArticulation
    from isaacsim.core.utils.types import ArticulationAction
    from isaacsim.core.utils.viewports import set_camera_view
    from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics

    context = omni.usd.get_context()
    if not context.open_stage(str(SCENE)):
        raise RuntimeError(f"Could not open {SCENE}")
    stage = context.get_stage()
    sim = SimulationContext(physics_dt=DT, rendering_dt=DT, stage_units_in_meters=1.)
    sys.path.insert(0, str(HERE / "v5_light_zip/lab_ws/src/lab_pkg/sim"))
    from hospital_environment_runtime import ConveyorBelt

    belt = ConveyorBelt(stage)
    surfaces = [(attr, attr.Get()) for prim in Usd.PrimRange(stage.GetPrimAtPath(BELT))
                if (attr := prim.GetAttribute("physxSurfaceVelocity:surfaceVelocity")) and attr.Get() is not None]
    if not surfaces:
        raise RuntimeError("No conveyor surfaces found")
    arm = stage.GetPrimAtPath(ROBOT)
    arm.GetReferences().SetReferences([Sdf.Reference(str(LAB / "vacuum/M0609_Vacuum_3x4.usd"))])
    tool = arm.GetChild("VacuumRackTool")
    # Tool X follows the long rack edge; tool Y is mirrored with TCP Z down.
    cups = {}
    for row, col in SLOTS:
        suffix = f"{3-row}_{col+1}"
        marker = tool.GetChild(f"Cup_{suffix}")
        parts = []
        for name in ("Cup", "Stem", "Lip"):
            part = tool.GetChild(f"{name}_{suffix}")
            attr = part.GetAttribute("xformOp:translate")
            parts.append((attr, attr.Get()))
            if part.HasAPI(UsdPhysics.CollisionAPI):
                part.RemoveAPI(UsdPhysics.CollisionAPI)
        cups[row, col] = (marker, parts)

    def activate(selected):
        for slot, (_, parts) in cups.items():
            for attr, original in parts:
                attr.Set(original if slot in selected else original - Gf.Vec3d(0, 0, .012))

    cache = UsdGeom.XformCache()
    base_world = cache.GetLocalToWorldTransform(arm.GetChild("base_link"))
    anchor = UsdPhysics.FixedJoint.Get(stage, f"{ROBOT}/root_joint")
    anchor.CreateLocalPos0Attr(Gf.Vec3f(base_world.ExtractTranslation()))
    anchor.CreateLocalRot0Attr(Gf.Quatf(base_world.ExtractRotationQuat()))
    inverse = base_world.GetInverse()
    model = Usd.Stage.Open(str(LAB / "M0609_2FG14_LTip.usd"))
    data = json.loads(model.GetDefaultPrim().GetCustomDataByKey("m0609Kinematics"))
    ik = ArmIK.__new__(ArmIK)
    ik.chain = [(i, np.array(p), np.array(r), np.array(a)) for i,p,r,a in data["chain"]]
    ik.chain[-1][1][2] -= .024
    ik.limits = np.array(data["limits"])

    UsdGeom.Xform.Define(stage, TRIAL)
    source = UsdGeom.Xform.Define(stage, f"{TRIAL}/Source")
    source_move = source.AddTranslateOp()
    source_rotate = source.AddRotateZOp()
    rack_origin = UsdGeom.Xform.Define(stage, f"{source.GetPath()}/Origin")
    rack_origin.AddTranslateOp().Set(Gf.Vec3d(-.06, -.04, 0))
    rack = stage.DefinePrim(rack_origin.GetPath().AppendChild("Rack"), "Xform")
    rack.GetReferences().AddReference(str(RACK), "/LoadedTubeRack/Rack")
    UsdPhysics.RigidBodyAPI(rack).CreateRigidBodyEnabledAttr(False)
    destination_rotations = {}
    for state,(x,y) in DESTINATIONS.items():
        dest = UsdGeom.Xform.Define(stage, f"{TRIAL}/{state}")
        dest.AddTranslateOp().Set(Gf.Vec3d(x,y,TABLE_Z))
        destination_rotations[state] = dest.AddRotateZOp()
        dest_origin = UsdGeom.Xform.Define(stage, dest.GetPath().AppendChild("Origin"))
        dest_origin.AddTranslateOp().Set(Gf.Vec3d(-.06,-.04,0))
        prim = stage.DefinePrim(dest_origin.GetPath().AppendChild("Rack"), "Xform")
        prim.GetReferences().AddReference(str(RACK), "/LoadedTubeRack/Rack")
        UsdPhysics.RigidBodyAPI(prim).CreateRigidBodyEnabledAttr(False)

    tubes = []
    prefilled = {}
    def make_tube(path, r, c):
        node = UsdGeom.Xform.Define(stage, path)
        visual = stage.DefinePrim(node.GetPath().AppendChild("Visual"), "Xform")
        visual.GetReferences().AddReference(str(RACK), f"/LoadedTubeRack/Tube_{r+1}_{c+1}")
        UsdGeom.Xformable(visual).ClearXformOpOrder()
        UsdPhysics.RigidBodyAPI(visual).CreateRigidBodyEnabledAttr(False)
        for part in visual.GetChildren():
            if part.HasAPI(UsdPhysics.CollisionAPI):
                part.RemoveAPI(UsdPhysics.CollisionAPI)
        return node, node.AddTranslateOp(), visual.GetChild("Cap").GetAttribute("primvars:displayColor")

    for i, (r, c) in enumerate(SLOTS):
        tubes.append(make_tube(f"{TRIAL}/Tube_{i}", r, c))
    if args.fill_empty_slots:
        for state in COLORS:
            prefilled[state] = [make_tube(f"{TRIAL}/Prefill_{state}_{i}", 0, 0) for i in range(6)]

    node = None
    stops, results = set(), {}
    if not args.mock_vision:
        from isaacsim.core.utils.extensions import enable_extension
        enable_extension("isaacsim.core.nodes")
        enable_extension("isaacsim.ros2.bridge")
        app.update()
        import rclpy
        from std_msgs.msg import String
        import runpy
        camera = runpy.run_path(str(PROJECT / "outputs/open_hospital_work_cctv.py"))
        install = camera["install_work_cctv"]
        work_camera = camera["WorkCamera"]
        install.__globals__["CAMERAS"] = (
            work_camera("ConveyorPickup", "conveyor_pickup", CENTER, SPAN),
            work_camera("ConveyorSort", "conveyor_sort", (2.10, 3.00), 2.30),
        )
        if args.fill_empty_slots:
            install.__globals__["CAMERAS"] += (work_camera("SortTable", "sort_table", TABLE_CENTER, SPAN),)
        install.__globals__["FRAME_SKIP"] = 3
        install(stage)
        rclpy.init()
        node = rclpy.create_node("conveyor_sort_test")
        requests = node.create_publisher(String, "/conveyor_sort/vision/request", 10)
        node.create_subscription(String, "/conveyor_sort/belt/stop", lambda msg: stops.add(msg.data), 10)

        def receive(msg):
            data = json.loads(msg.data)
            results[data["id"]] = data

        node.create_subscription(String, "/conveyor_sort/vision/result", receive, 10)
    if not args.headless:
        set_camera_view(eye=[4.2, 1.2, 3.25], target=[2.05, 3.0, .82])
    timeline = omni.timeline.get_timeline_interface()
    robot = SingleArticulation(prim_path=f"{ROBOT}/root_joint")
    rng = random.Random(args.seed)
    nominal_orientation = arm_model.ORIENTATION.copy()
    stopped = False

    def on_event(event):
        nonlocal stopped
        if int(event.type) == int(omni.timeline.TimelineEventType.STOP):
            stopped = True

    subscription = timeline.get_timeline_event_stream().create_subscription_to_pop(on_event)

    def advance():
        while app.is_running() and not stopped and not timeline.is_playing():
            app.update()
        if stopped or not app.is_running():
            return False
        if node:
            rclpy.spin_once(node, timeout_sec=0)
        sim.step(render=not args.headless, update_fabric=True)
        return not stopped

    def announce(token, phase):
        if node:
            requests.publish(String(data=json.dumps({"id": token, "phase": phase})))

    def attempt():
        nonlocal stopped
        stopped = False
        stops.clear()
        results.clear()
        token = uuid.uuid4().hex[:12]
        states = ["RED"]*rng.randint(2,4) + ["BLUE"]*rng.randint(2,4)
        states += ["EMPTY"] * (12-len(states))
        rng.shuffle(states)
        x,y,yaw = rng.uniform(1.57,1.63),rng.uniform(3.84,4.02),rng.uniform(0,360)
        occupied = {state: set(rng.sample(range(12),6)) for state in prefilled}
        for state, indices in occupied.items():
            layout = points(DESTINATIONS[state], 0.)
            for (_, move, color), index in zip(prefilled[state], sorted(indices)):
                move.Set(Gf.Vec3d(*layout[index], TABLE_Z+.008))
                color.Set([Gf.Vec3f(*COLORS[state])])
        source_rotate.Set(yaw)
        activate(set())
        for op in destination_rotations.values():
            op.Set(0.)
        arm_model.ORIENTATION = nominal_orientation.copy()
        for state,(prim,_,color) in zip(states,tubes):
            prim.GetVisibilityAttr().Set("inherited" if state in COLORS else "invisible")
            if state in COLORS:
                color.Set([Gf.Vec3f(*COLORS[state])])
        for attr, velocity in surfaces:
            attr.Set(velocity)
        belt.step(0.)
        elapsed = 0.

        def place_source():
            source_move.Set(Gf.Vec3d(x,y,TABLE_Z+.002))
            for xy,state,(_,move,_) in zip(points((x,y),yaw),states,tubes):
                if state in COLORS:
                    move.Set(Gf.Vec3d(*xy,TABLE_Z+.010))

        place_source()
        print(f"[{token}] seed rack XY=({x:.3f},{y:.3f}) yaw={yaw:.1f} slots={states}", flush=True)
        sim.reset()
        stopped = False
        robot.initialize()
        ids = np.array([robot.get_dof_index(n) for n in ARM])
        previous = np.array(PARK)
        q = ik.solve(np.array(inverse.Transform(Gf.Vec3d(*previous))), np.zeros(6), restarts=True)
        robot.set_joint_positions(q, joint_indices=ids)
        if node:
            print("[vision] waiting for the ROS camera worker", flush=True)
            for _ in range(3600):
                if not advance():
                    return None
                if requests.get_subscription_count():
                    break
            else:
                raise RuntimeError("Camera worker subscriber not found")
        announce(token, "moving")
        while True:
            if not advance():
                return None
            if token in stops or (args.mock_vision and y <= 3.17):
                for attr,_ in surfaces:
                    attr.Set(Gf.Vec3f(0))
                print(f"[belt] STOP {token}",flush=True)
                break
            if y < 2.73:
                for attr,_ in surfaces:
                    attr.Set(Gf.Vec3f(0))
                raise RuntimeError("Rack left the pickup window without a vision stop")
            elapsed += DT
            y -= BELT_SPEED*DT
            place_source()
            belt.step(elapsed)
        for _ in range(15):
            if not advance():
                return None
        announce(token, "stopped")
        print(f"[vision] {token} stopped-frame inspection requested", flush=True)
        if args.mock_vision:
            results[token] = {"xy": [x,y], "yaw": yaw,
                              "slots": [{"state": state, "xy": xy.tolist()}
                                        for state,xy in zip(states,points((x,y),yaw))]}
        for _ in range(3600):
            if token in results:
                break
            if not advance():
                return None
        else:
            raise RuntimeError("No complete RED/BLUE/EMPTY result from the stopped rack")
        vision = results.pop(token)
        stops.discard(token)
        detected_yaw = float(vision["yaw"]) % 180.
        center = vision["xy"]
        slots = plan_pose(vision["slots"], center, detected_yaw)
        lattice = points(center, detected_yaw)
        by_slot = {}
        for state, xy in slots:
            index = min(range(12), key=lambda i: np.linalg.norm(lattice[i] - xy))
            by_slot[SLOTS[index]] = state
        print(f"[vision] pose={center} yaw={detected_yaw:.2f}", flush=True)
        if not args.fill_empty_slots:
            for op in destination_rotations.values():
                op.Set(detected_yaw)
        remaining = set(i for i,s in enumerate(states) if s in COLORS)
        actual = points((x,y),yaw)
        counts = dict(RED=0,BLUE=0)
        wrist = 0.

        def cup_position(slot, cache):
            marker = cups[slot][0]
            return cache.GetLocalToWorldTransform(marker).ExtractTranslation()

        def update_payload(carried):
            cache = UsdGeom.XformCache()
            for slot, index in carried.items():
                tubes[index][1].Set(cup_position(slot,cache) - Gf.Vec3d(0,0,.075))

        def travel(target, carried=None, target_wrist=None):
            nonlocal previous, q, wrist
            target = np.asarray(target)
            carried = carried or {}
            end_wrist = wrist if target_wrist is None else target_wrist
            count = max(22, math.ceil(np.linalg.norm(target-previous)/(.16*DT)),
                        math.ceil(abs(end_wrist-wrist)/(.75*DT)))
            for fraction in np.linspace(0.,1.,count+1)[1:]:
                xyz = previous + (target-previous)*fraction
                angle = wrist + (end_wrist-wrist)*fraction
                arm_model.ORIENTATION = arm_model.rotation((0.,0.,1.), angle) @ nominal_orientation
                q = ik.solve(np.array(inverse.Transform(Gf.Vec3d(*xyz))),q)
                robot.apply_action(ArticulationAction(joint_positions=q,joint_indices=ids))
                if not advance():
                    return False
                update_payload(carried)
            previous, wrist = target, end_wrist
            for _ in range(18):
                if not advance():
                    return False
                update_payload(carried)
            return True

        wrist_goal = math.radians(detected_yaw - 90.)
        # The shortest wrist orientation flips both slot axes relative to the lattice.
        def physical_slot(slot):
            return 2-slot[0], 3-slot[1]

        empty_by_color = {}
        if args.fill_empty_slots:
            for state, nominal_center in DESTINATIONS.items():
                scan_id = f"{token}-{state}"
                announce(scan_id, f"table_{state.lower()}")
                if args.mock_vision:
                    results[scan_id] = {"xy": nominal_center, "yaw": 0., "slots": [
                        {"xy": xy.tolist(), "state": state if i in occupied[state] else "EMPTY"}
                        for i, xy in enumerate(points(nominal_center, 0.))]}
                for _ in range(3600):
                    if scan_id in results:
                        break
                    if not advance():
                        return None
                else:
                    raise RuntimeError(f"No complete table inspection for {state}")
                scan = results.pop(scan_id)
                # The two receiving racks are mounted at 0° with a fixed front.
                if (np.linalg.norm(np.asarray(scan["xy"])-nominal_center) > .02
                        or abs((float(scan["yaw"])+90.) % 180.-90.) > 5.):
                    raise RuntimeError(f"{state} table rack is outside the expected fixture pose")
                by_position = sorted(plan_pose(scan["slots"], scan["xy"], 0.),
                                     key=lambda item: (item[1][1], item[1][0]))
                empty_by_color[state] = [(i, xy) for i, (label, xy) in enumerate(by_position)
                                         if label == "EMPTY"]
                if len(empty_by_color[state]) < sum(label == state for label in by_slot.values()):
                    raise RuntimeError(f"Insufficient empty slots in {state} rack")
                print(f"[table] {state} free: {[f'{i//4+1}-{i%4+1}' for i,_ in empty_by_color[state]]}", flush=True)

        source_above = (*center,SAFE_Z)
        if not travel(PICK_ENTRY) or not travel(source_above,target_wrist=wrist_goal):
            return None
        for state in ("RED","BLUE"):
            selected = {slot for slot in SLOTS if by_slot[slot] == state}
            activate({physical_slot(slot) for slot in selected})
            if not travel((*center,TABLE_Z+.085)):
                return None
            cache = UsdGeom.XformCache()
            payload = {}
            for slot in sorted(selected):
                channel = physical_slot(slot)
                tip = cup_position(channel,cache)
                if not remaining:
                    raise RuntimeError("No tubes remain under the gripper")
                index = min(remaining, key=lambda i: np.linalg.norm(np.array(tip[:2])-actual[i]))
                if (np.linalg.norm(np.array(tip[:2])-actual[index]) > .007
                        or abs(tip[2]-(TABLE_Z+.085)) > .006 or states[index] != state
                        or index in payload.values()):
                    raise RuntimeError(f"{state} {slot}: suction alignment failed, tip={tip}")
                payload[channel] = index
            remaining.difference_update(payload.values())
            labels = [f"{r+1}-{c+1}" for r,c in sorted(selected)]
            print(f"[sort] {state} batch pickup: {', '.join(labels)}",flush=True)
            destination = DESTINATIONS[state]
            if args.fill_empty_slots:
                for waypoint in (source_above, PICK_ENTRY, (2.54,3.48,SAFE_Z)):
                    if not travel(waypoint, payload):
                        return None
                for slot, (i, xy) in zip(sorted(selected), empty_by_color[state]):
                    channel = physical_slot(slot)
                    cache = UsdGeom.XformCache()
                    tool_pose = cache.GetLocalToWorldTransform(tool)
                    offset = cup_position(channel, cache) - tool_pose.Transform(Gf.Vec3d(0,0,.083))
                    target = np.asarray(xy) - np.array(offset[:2])
                    if i in occupied[state]:
                        raise RuntimeError(f"{state} destination {i+1} is occupied; aborted before descent")
                    for waypoint in ((*target,SAFE_Z), (*target,TABLE_Z+.083)):
                        if not travel(waypoint,payload):
                            return None
                    tip = cup_position(channel,UsdGeom.XformCache())
                    actual_xy = points(destination,0.)[i]
                    if (tip-Gf.Vec3d(*actual_xy,TABLE_Z+.083)).GetLength() > .007:
                        raise RuntimeError(f"{state} destination {i+1} failed alignment")
                    tubes[payload.pop(channel)][1].Set(Gf.Vec3d(*actual_xy,TABLE_Z+.008))
                    activate(set(payload))
                    counts[state] += 1
                    print(f"[sort] {state} {slot[0]+1}-{slot[1]+1} → {i//4+1}-{i%4+1}",flush=True)
                    if not travel((*target,SAFE_Z),payload):
                        return None
                for waypoint in ((2.54,3.48,SAFE_Z),PICK_ENTRY,source_above):
                    if not travel(waypoint):
                        return None
                continue
            for waypoint in (source_above, PICK_ENTRY, (2.54,3.48,SAFE_Z),
                             (*destination,SAFE_Z),(*destination,TABLE_Z+.083)):
                if not travel(waypoint,payload):
                    return None
            cache = UsdGeom.XformCache()
            destinations = points(destination,detected_yaw)
            for slot in sorted(selected):
                channel = physical_slot(slot)
                xy = destinations[SLOTS.index(slot)]
                if (cup_position(channel,cache)-Gf.Vec3d(*xy,TABLE_Z+.083)).GetLength() > .007:
                    raise RuntimeError(f"{state} {slot}: drop alignment failed")
                tubes[payload[channel]][1].Set(Gf.Vec3d(*xy,TABLE_Z+.008))
            counts[state] = len(payload)
            activate(set())
            print(f"[sort] {state} batch placed: {', '.join(labels)}",flush=True)
            for waypoint in ((*destination,SAFE_Z),(2.54,3.48,SAFE_Z),PICK_ENTRY,source_above):
                if not travel(waypoint):
                    return None
        if not travel(PICK_ENTRY) or not travel(PARK,target_wrist=0.):
            return None
        if remaining or counts != {key: states.count(key) for key in COLORS}:
            raise RuntimeError("Final rack counts failed")
        print(f"SORT PASS {token}: {counts}, empty input slots={states.count('EMPTY')}",flush=True)
        return True

    sim.play()
    try:
        while app.is_running():
            try:
                complete = attempt()
            except RuntimeError:
                traceback.print_exc()
                if args.headless:
                    return 1
                for attr,_ in surfaces:
                    attr.Set(Gf.Vec3f(0))
                complete = False
            if args.headless:
                return int(not complete)
            if complete is not None:
                sim.pause()
                print("Stop → Play starts a new randomized cycle.",flush=True)
                while app.is_running() and not timeline.is_stopped():
                    if timeline.is_playing():
                        sim.pause()
                    app.update()
            while app.is_running() and not timeline.is_playing():
                app.update()
    finally:
        del subscription
        if node:
            node.destroy_node()
            rclpy.shutdown()
    return 0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seed",type=int)
    parser.add_argument("--fill-empty-slots",action="store_true",help="Inspect half-filled table racks and fill free slots in order")
    parser.add_argument("--headless",action="store_true")
    parser.add_argument("--mock-vision",action="store_true",help="Motion-only regression with synthetic detections")
    args = parser.parse_args()
    if args.headless and not args.mock_vision:
        parser.error("Use GUI for CCTV rendering, or use --mock-vision for headless motion testing")
    from isaacsim import SimulationApp
    app = SimulationApp({"headless":args.headless,"fast_shutdown":True})
    try:
        return run(app,args)
    except Exception:
        traceback.print_exc()
        sys.stderr.flush()
        return 1
    finally:
        app.close()


if __name__ == "__main__":
    sys.exit(main())
