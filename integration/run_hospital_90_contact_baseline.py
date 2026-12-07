"""Fill TargetA, inspect it over ROS 2, and dispatch using its detected XY."""
import argparse
from pathlib import Path
import sys
import json
import os
import subprocess
import time
from uuid import uuid4

import numpy as np

FILES = Path(__file__).resolve().parent
HERE = Path(__file__).resolve().parents[1] / "isaacpjt/hospital"
sys.path.insert(0, str(HERE))
LAB = HERE.parent / "specimen_lab"
sys.path[:0] = [str(LAB), str(LAB / "vacuum")]
from test_specimen_table_ends import ARM, JAWS, SEATED_JAW, get_ik

COLLECTION = "/Hospital/Furniture/Collection"
RACKS = "/Hospital/SpecimenRacks"
TABLE_Z = .7502
DT = 1 / 120
OPEN = .025
ALL = [(r, c) for r in range(1, 4) for c in range(1, 5)]
LAST_ROW = [(3, c) for c in range(1, 5)]


def task_waypoints(pick_xy=None):
    """Return Cartesian poses, jaw opening, and actions after each leg."""
    vacuum_park = (.39, 3.35, .96)
    jaw_park = (1.62, 2.79, .96)
    corridor = [(.67, 3.79, .96), (.94, 3.79, .96), (1.21, 3.79, .96)]
    vacuum, jaw = [], []
    for y, drop_y in ((3.12, 2.87), (3.58, 3.83)):
        left = (.39, y, .96)
        right = (1.49, y, .96)
        vacuum.append([(p, None, action) for p, action in [
            (left, ""), ((.39, y, TABLE_Z + .0837), "suction"),
            (left, ""), *[(p, "") for p in corridor], (right, ""),
            ((1.49, y, TABLE_Z + .0847), "release"),
            (right, ""), *[(p, "") for p in reversed(corridor)],
            (left, ""), (vacuum_park, "park"),
        ]])
        px, py = pick_xy if pick_xy is not None and y == 3.12 else (1.49, y)
        pick = (px, py, TABLE_Z + .0715)
        drop = (1.60, drop_y, TABLE_Z + .0715)
        jaw.append([
            ((px, py, .92), OPEN, ""), (pick, OPEN, ""),
            (pick, SEATED_JAW, ""),
            ((px, py, pick[2] + .006), SEATED_JAW, "seat"),
            ((px, py, .92), SEATED_JAW, "lift"),
            ((1.60, drop_y, .92), SEATED_JAW, ""), (drop, SEATED_JAW, ""),
            (drop, OPEN, "place"), ((1.60, drop_y, .92), OPEN, ""),
            (jaw_park, OPEN, "park"),
        ])
    return (vacuum_park, vacuum), (jaw_park, jaw)


def plan(stage, pick_xy=None):
    from pxr import Gf, Usd, UsdGeom, UsdPhysics

    cache = UsdGeom.XformCache()
    model = Usd.Stage.Open(str(LAB / "M0609_2FG14_LTip.usd"))
    payload = model.GetDefaultPrim().GetCustomDataByKey("m0609Kinematics")
    planned = {}
    for role, stand, (park, tasks) in zip(
        ("vacuum", "jaw"), ("StandUpper", "StandLower"), task_waypoints(pick_xy)
    ):
        root = stage.GetPrimAtPath(f"{COLLECTION}/{stand}/ArmMount/M0609_2FG14")
        articulation, = [p for p in Usd.PrimRange(root) if p.HasAPI(UsdPhysics.ArticulationRootAPI)]
        inverse = cache.GetLocalToWorldTransform(root).GetInverse()
        ik = get_ik(payload)
        if role == "vacuum":
            ik.chain[-1][1][2] -= .024
        local = lambda xyz: np.array(inverse.Transform(Gf.Vec3d(*xyz)))
        previous = local(park)
        q = ik.solve(previous, np.zeros(6), restarts=True)
        initial = q.copy()
        opening = OPEN
        sequences = []
        for task in tasks:
            legs = []
            for xyz, requested, action in task:
                target = local(xyz)
                samples = [q.copy()]
                for t in np.linspace(0, 1, 26)[1:]:
                    q = ik.solve(previous + t * (target - previous), q)
                    samples.append(q)
                next_opening = opening if requested is None else requested
                seconds = max(1.1, np.linalg.norm(target - previous) / .105)
                legs.append((np.array(samples), opening, next_opening, seconds, action))
                previous, opening = target, next_opening
            sequences.append(legs)
            # Each cycle returns to the same physical parking pose and branch.
            if np.max(np.abs(q - initial)) > .003:
                raise RuntimeError(f"{role} parking branch changed")
        planned[role] = (str(root.GetPath()), str(articulation.GetPath()), initial, sequences)
    return planned


def run(app, options):
    import omni.physx
    import omni.timeline
    import omni.usd
    from isaacsim.core.api import SimulationContext
    from isaacsim.core.prims import SingleArticulation, SingleRigidPrim
    from isaacsim.core.utils.types import ArticulationAction
    from omni.kit.viewport.utility import get_active_viewport
    from pxr import Gf, PhysicsSchemaTools, PhysxSchema, Usd, UsdGeom, UsdPhysics, Vt
    from isaacsim.core.utils.extensions import enable_extension
    from isaacsim.core.utils.stage import is_stage_loading
    from open_hospital_lobby import setup_cctv_graph
    from selective_vacuum import SelectiveVacuum

    enable_extension("isaacsim.core.nodes")
    enable_extension("isaacsim.ros2.bridge")
    app.update()
    context = omni.usd.get_context()
    if not context.open_stage(str(HERE / "hospital_lobby_shared_reach.usda")):
        raise RuntimeError("Could not open hospital stage")
    stage = context.get_stage()
    app.update()
    while app.is_running() and is_stage_loading():
        app.update()
    setup_cctv_graph(stage)
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        for row, col in ALL:
            cap = UsdGeom.Gprim(stage.GetPrimAtPath(f"{RACKS}/FullA/Tube_{row}_{col}/Cap"))
            if not cap:
                raise RuntimeError(f"Missing FullA cap at slot {row}-{col}")
            cap.CreateDisplayColorAttr().Set(Vt.Vec3fArray([Gf.Vec3f(0.9, 0.05, 0.05)]))
    plans = plan(stage)
    print("IK: all hospital waypoints and return paths solved", flush=True)
    robots = {role: SingleArticulation(prim_path=data[1]) for role, data in plans.items()}
    rack_paths = {name: f"{RACKS}/{name}/Rack" for name in ("TargetA", "TargetB")}
    racks = {name: SingleRigidPrim(prim_path=path) for name, path in rack_paths.items()}
    vacuum, jaw = (plans[role][0] for role in ("vacuum", "jaw"))
    fingers = {f"{jaw}/fg14_{side}_finger" for side in ("left", "right")}
    grip = {name: SelectiveVacuum(stage, f"{vacuum}/VacuumRackTool", f"{RACKS}/{name}")
            for name in ("FullA", "FullB")}
    stage.SetEditTarget(stage.GetSessionLayer())
    for prim in stage.Traverse():
        path = str(prim.GetPath())
        robot_part = path.startswith((vacuum + "/", jaw + "/"))
        rack_part = path.startswith(RACKS + "/")
        if (robot_part or rack_part) and prim.HasAPI(UsdPhysics.RigidBodyAPI):
            PhysxSchema.PhysxContactReportAPI.Apply(prim).CreateThresholdAttr(0)
        if robot_part and prim.GetName() in ARM:
            drive = UsdPhysics.DriveAPI.Apply(prim, "angular")
            drive.CreateStiffnessAttr(900)
            drive.CreateDampingAttr(45)
        if path.startswith(jaw + "/") and prim.GetName() in JAWS:
            drive = UsdPhysics.DriveAPI.Apply(prim, "linear")
            drive.CreateTypeAttr("force")
            drive.CreateStiffnessAttr(12000)
            drive.CreateDampingAttr(110)
            drive.CreateMaxForceAttr(12)
        if prim.HasAPI(UsdPhysics.CollisionAPI) and (
            rack_part or any(path.startswith(f + "/") for f in fingers)
            or path.startswith(COLLECTION + "/Desk") and path.endswith("/Top")
        ):
            shape = PhysxSchema.PhysxCollisionAPI.Apply(prim)
            shape.CreateContactOffsetAttr(.001 if prim.GetName() == "RubberPad" else .0005)
            shape.CreateRestOffsetAttr(0)

    sim = SimulationContext(physics_dt=DT, rendering_dt=1/60, stage_units_in_meters=1,
                            physics_prim_path="/Hospital/PhysicsScene")
    if not options.headless:
        viewport = get_active_viewport()
        if viewport:
            viewport.camera_path = "/Presentation/Top" if options.overview else "/Presentation/CollectionCCTV"

    stopped = False
    unsafe = set()
    hook_hits = set()
    current_rack = None
    seating = False
    contact_phase = ""
    contact_frame = 0
    contact_reference = None
    baseline_contacts = {}
    baseline_report = FILES / "inspection_90_contact_baseline.json"

    def on_contacts(headers, contact_data):
        for h in headers:
            if not h.num_contact_data:
                continue
            a, b = (str(PhysicsSchemaTools.intToSdfPath(v)) for v in (h.actor0, h.actor1))
            if ((a.startswith(vacuum + "/") and b.startswith(jaw + "/")) or
                (b.startswith(vacuum + "/") and a.startswith(jaw + "/"))):
                unsafe.add("arm-to-arm contact")
            if any(actor.startswith(jaw + "/") for actor in (a, b)) and any(
                actor.startswith(RACKS + "/") and "/Tube_" in actor for actor in (a, b)
            ):
                unsafe.add("jaw-to-tube contact")
            if seating and current_rack in (a, b):
                if any(str(PhysicsSchemaTools.intToSdfPath(v)).endswith("/LTip")
                       for v in (h.collider0, h.collider1)):
                    touching = fingers.intersection((a, b))
                    hook_hits.update(touching)
                    if contact_reference is not None:
                        colliders = [
                            str(PhysicsSchemaTools.intToSdfPath(v))
                            for v in (h.collider0, h.collider1)
                        ]
                        points = []
                        for i in range(h.contact_data_offset,
                                       h.contact_data_offset + min(h.num_contact_data, 4)):
                            contact = contact_data[i]
                            xyz = Gf.Vec3d(*contact.position)
                            points.append({
                                "world_position_m": list(xyz),
                                "initial_rack_local_position_m": list(contact_reference.Transform(xyz)),
                                "world_normal": list(contact.normal),
                            })
                        phase_samples = baseline_contacts.setdefault(contact_phase, {})
                        for finger in touching:
                            entry = {"frame": contact_frame, "colliders": colliders, "points": points}
                            samples = phase_samples.setdefault(finger, {"first": entry})
                            samples["latest"] = entry

    def on_timeline(event):
        nonlocal stopped
        if int(event.type) == int(omni.timeline.TimelineEventType.STOP):
            stopped = True

    timeline = omni.timeline.get_timeline_interface()
    timeline_sub = timeline.get_timeline_event_stream().create_subscription_to_pop(on_timeline)
    contact_sub = omni.physx.get_physx_simulation_interface().subscribe_contact_report_events(on_contacts)

    def tick(frame=0):
        while app.is_running() and not stopped and not sim.is_playing() and not sim.is_stopped():
            sim.render()
        if not app.is_running() or stopped or sim.is_stopped():
            raise InterruptedError
        hook_hits.clear()
        sim.step(render=False, update_fabric=True)
        if not options.headless and frame % 2 == 0:
            sim.render()
        if unsafe:
            raise RuntimeError(", ".join(sorted(unsafe)))
        if stopped or sim.is_stopped():
            raise InterruptedError

    def tube_path(name, slot):
        return f"{RACKS}/{name}/Tube_{slot[0]}_{slot[1]}"

    def verify_slots(source, target, slots):
        # Rack bodies and tubes are independent rigid bodies. Check tube
        # positions relative to the actual rack before and after dispatch.
        cache = UsdGeom.XformCache()
        rack = stage.GetPrimAtPath(rack_paths[target])
        world_to_rack = cache.GetLocalToWorldTransform(rack).GetInverse()
        for r, c in ALL:
            group = source if (r, c) in slots else target
            tube = stage.GetPrimAtPath(tube_path(group, (r, c)))
            world = cache.GetLocalToWorldTransform(tube).ExtractTranslation()
            actual = world_to_rack.Transform(world)
            expected = Gf.Vec3d(.0225 + (c-1)*.025, .015 + (r-1)*.025, .008)
            if (actual - expected).GetLength() > .005:
                raise RuntimeError(f"{target} slot {(r, c)} not seated: {actual}")

    def get_detected_xy():
        inspection_id = f"target-a-{uuid4().hex[:12]}"
        print(f"Requesting CCTV inspection: {inspection_id}", flush=True)
        # Isaac Sim's launcher exports Python 3.11 and bundled library paths.
        # Source the system ROS 2 environment afresh for its Python 3.12 worker.
        env = os.environ.copy()
        for key in ("PYTHONHOME", "PYTHONPATH", "LD_LIBRARY_PATH", "AMENT_PREFIX_PATH",
                    "COLCON_PREFIX_PATH", "CMAKE_PREFIX_PATH", "VIRTUAL_ENV"):
            env.pop(key, None)
        command = [
            "/bin/bash", "-c",
            'source /opt/ros/jazzy/setup.bash && '
            'source "$1" && shift && exec /usr/bin/python3 "$@"',
            "ros-worker", str(FILES.parent / "install/local_setup.bash"), str(FILES / "receive_integrated_inspection.py"), inspection_id,
        ]
        with subprocess.Popen(command, env=env, stdout=subprocess.PIPE,
                              stderr=subprocess.PIPE, text=True) as worker:
            try:
                deadline = time.monotonic() + 50
                frame = 0
                while worker.poll() is None:
                    if time.monotonic() >= deadline:
                        raise RuntimeError("Inspection helper timed out")
                    tick(frame)
                    frame += 1
                output, error = worker.communicate()
                if worker.returncode:
                    raise RuntimeError(f"Inspection failed: {error.strip().splitlines()[-1] if error.strip() else worker.returncode}")
                pose = json.loads(output)
            finally:
                if worker.poll() is None:
                    worker.kill()
        print(f"{inspection_id}: TargetA OK, using detected XY {pose['x']:.6f}, {pose['y']:.6f}", flush=True)
        return pose["x"], pose["y"]

    def execute():
        nonlocal stopped, current_rack, seating
        nonlocal contact_phase, contact_frame, contact_reference
        baseline_contacts.clear()
        contact_reference = None
        for tool in grip.values():
            tool.reset()
        for path in rack_paths.values():
            UsdPhysics.RigidBodyAPI.Get(stage, path).GetKinematicEnabledAttr().Set(True)
        unsafe.clear()
        sim.reset()
        stopped = False
        ids = {}
        for role, robot in robots.items():
            robot.initialize()
            names = ARM if role == "vacuum" else ARM + JAWS
            ids[role] = np.array([robot.get_dof_index(n) for n in names])
            q = plans[role][2]
            q = q if role == "vacuum" else np.r_[q, OPEN, OPEN]
            robot.set_joint_positions(q, joint_indices=ids[role])
            robot.set_joint_velocities(np.zeros(len(q)), joint_indices=ids[role])
            robot.apply_action(ArticulationAction(joint_positions=q, joint_indices=ids[role]))
        for rack in racks.values():
            rack.initialize()
        for _ in range(45):
            tick()
        for index, (source, target, slots, drop_y) in enumerate((
            ("FullA", "TargetA", ALL, 2.87),
        )):
            for role in ("vacuum", "jaw"):
                print(f"{role}: {source} → {target} ({len(slots)} tubes)", flush=True)
                robot = robots[role]
                current_rack = rack_paths[target]
                seated = 0
                legs = plans[role][3][index]
                if role == "jaw":
                    verify_slots(source, target, slots)
                    detected = plan(stage, get_detected_xy())
                    if np.max(np.abs(detected["jaw"][2] - plans["jaw"][2])) > .003:
                        raise RuntimeError("Detected plan changes the jaw park branch")
                    legs = detected["jaw"][3][index]
                for samples, start, finish, seconds, action in legs:
                    seating = action in ("seat", "lift")
                    lost = 0
                    contact_phase = action if seating else ""
                    if action == "seat":
                        seated = 0
                        rack_prim = stage.GetPrimAtPath(current_rack)
                        contact_reference = UsdGeom.XformCache().GetLocalToWorldTransform(rack_prim).GetInverse()
                    frames = round(seconds / DT) + 40
                    for frame in range(1, frames + 1):
                        contact_frame = frame
                        t = min(frame / (frames - 40), 1.)
                        t = t*t*(3-2*t)
                        pos = t * (len(samples)-1)
                        i = min(int(pos), len(samples)-2)
                        q = samples[i] + (pos-i)*(samples[i+1]-samples[i])
                        opening = start + t * (finish-start)
                        if role == "jaw":
                            q = np.r_[q, opening, opening]
                        robot.apply_action(ArticulationAction(joint_positions=q, joint_indices=ids[role]))
                        tick(frame)
                        if action == "seat":
                            seated = seated + 1 if hook_hits == fingers else 0
                        if action == "lift":
                            lost = 0 if hook_hits == fingers else lost + 1
                            if lost > 24:
                                raise RuntimeError(f"{target}: lost bilateral hook support")
                    if action == "suction":
                        attached = [slot for slot in slots if grip[source].grip(*slot, cup_row=4-slot[0])]
                        if len(attached) != len(slots):
                            grip[source].reset()
                            raise RuntimeError(f"{source}: suction attached {len(attached)}/{len(slots)}")
                    elif action == "release":
                        grip[source].reset()
                        for frame in range(85):
                            tick(frame)
                        verify_slots(source, target, slots)
                        print(f"{target}: 12 slots confirmed", flush=True)
                    elif action == "seat" and seated < 5:
                        raise RuntimeError(f"{target}: both L-tips did not seat")
                    elif action == "lift" and racks[target].get_world_pose()[0][2] < TABLE_Z + .05:
                        raise RuntimeError(f"{target}: rack did not lift")
                    elif action == "place":
                        actual = racks[target].get_world_pose()[0]
                        if np.linalg.norm(actual - (1.64, drop_y-.06, TABLE_Z)) > .015:
                            raise RuntimeError(f"{target}: rack placement out of tolerance: {actual}")
                        verify_slots(source, target, slots)
                        print(f"{target}: dispatched with all 12 tubes", flush=True)
                    elif action == "park":
                        actual = robot.get_joint_positions(joint_indices=ids[role])[:6]
                        if np.max(np.abs(actual-plans[role][2])) > .035:
                            raise RuntimeError(f"{role}: park interlock failed")
                        if role == "vacuum":
                            UsdPhysics.RigidBodyAPI.Get(stage, current_rack).GetKinematicEnabledAttr().Set(False)
                seating = False
        print("PASS: TargetA inspected and dispatched with all 12 tubes", flush=True)

    try:
        while app.is_running():
            if not options.headless:
                while app.is_running() and not sim.is_playing():
                    sim.render()
                if not app.is_running():
                    break
            try:
                execute()
                result = 0
            except InterruptedError:
                if options.headless:
                    return 1
                continue
            except RuntimeError as error:
                result = 1
                print(f"STOP: {error}", flush=True)
            finally:
                baseline_report.write_text(
                    json.dumps({"yaw_deg": 90, "contact_samples": baseline_contacts}, indent=2),
                    encoding="utf-8",
                )
                print(f"CONTACT_BASELINE_SAVED: {baseline_report}", flush=True)
            if options.headless:
                return result
            sim.pause()
            print("Stop → Play: 처음부터 다시 실행", flush=True)
            while app.is_running() and not stopped:
                if sim.is_playing():
                    sim.pause()
                sim.render()
        return 0
    finally:
        del contact_sub, timeline_sub


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--headless", action="store_true")
    parser.add_argument("--overview", action="store_true")
    parser.add_argument("--check-plan", action="store_true")
    options = parser.parse_args()
    if options.check_plan:
        from pxr import Usd
        stage = Usd.Stage.Open(str(HERE / "hospital_lobby_shared_reach.usda"))
        plans = plan(stage)
        print("Validated", sum(len(legs) for data in plans.values() for legs in data[3]), "trajectory legs")
        return 0
    from isaacsim import SimulationApp
    app = SimulationApp({"headless": options.headless, "fast_shutdown": True})
    try:
        print("Play: 시작 | Pause → Play: 계속 | Stop → Play: 처음부터", flush=True)
        return run(app, options)
    finally:
        app.close()


if __name__ == "__main__":
    sys.exit(main())
