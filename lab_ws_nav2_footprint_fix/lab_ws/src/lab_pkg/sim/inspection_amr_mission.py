"""Fill TargetA, validate ThinkBook inspection, and load it onto Nova Carter."""
from pathlib import Path
import sys
import json
import os
import subprocess
import time
from uuid import uuid4

import numpy as np

FILES = Path(__file__).resolve().parent
HERE = Path.home() / "Documents/Codex/lab_ws/isaacpjt/hospital"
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


def task_waypoints(drop_xyz, pick_xy=None):
    """Return Cartesian poses, jaw opening, and actions after each leg."""
    vacuum_park = (.39, 3.35, .96)
    jaw_park = (1.62, 2.79, .96)
    corridor = [(.67, 3.79, .96), (.94, 3.79, .96), (1.21, 3.79, .96)]
    vacuum, jaw = [], []
    for y in (3.12,):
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
        x, y, z = drop_xyz
        drop = (x, y, z + .0715)
        over_deck = (x, y, z + .17)
        transit = [(1.62, 2.79, .96), (2.04, 2.80, .96), (2.40, 2.90, .96)]
        jaw.append([
            ((px, py, .92), OPEN, ""), (pick, OPEN, ""),
            (pick, SEATED_JAW, ""),
            ((px, py, pick[2] + .006), SEATED_JAW, "seat"),
            ((px, py, .92), SEATED_JAW, "lift"),
            *[(p, SEATED_JAW, "") for p in transit], (over_deck, SEATED_JAW, ""), (drop, SEATED_JAW, ""),
            (drop, OPEN, ""), (over_deck, OPEN, "place"),
            *[(p, OPEN, "") for p in reversed(transit[1:])], (jaw_park, OPEN, "park"),
        ])
    return (vacuum_park, vacuum), (jaw_park, jaw)


def plan(stage, drop_xyz, pick_xy=None):
    from pxr import Gf, Usd, UsdGeom, UsdPhysics

    cache = UsdGeom.XformCache()
    model = Usd.Stage.Open(str(LAB / "M0609_2FG14_LTip.usd"))
    payload = model.GetDefaultPrim().GetCustomDataByKey("m0609Kinematics")
    planned = {}
    for role, stand, (park, tasks) in zip(
        ("vacuum", "jaw"), ("StandUpper", "StandLower"), task_waypoints(drop_xyz, pick_xy)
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


def setup_physics(stage):
    from pxr import PhysxSchema, UsdPhysics

    vacuum = f"{COLLECTION}/StandUpper/ArmMount/M0609_2FG14"
    jaw = f"{COLLECTION}/StandLower/ArmMount/M0609_2FG14"
    fingers = {f"{jaw}/fg14_{side}_finger" for side in ("left", "right")}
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


def engage_loading_lock(stage, chassis_path):
    """Hold the current PhysX chassis pose without changing the articulation tree."""
    from pxr import Gf, Usd, UsdGeom, UsdPhysics

    chassis = stage.GetPrimAtPath(chassis_path)
    if not chassis.HasAPI(UsdPhysics.RigidBodyAPI):
        raise RuntimeError(f"AMR chassis rigid body missing: {chassis_path}")
    pose = UsdGeom.XformCache().GetLocalToWorldTransform(chassis)
    lock_path = "/World/LoadingPoseLock"
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        if stage.GetPrimAtPath(lock_path):
            raise RuntimeError("An AMR loading lock is already active")
        lock = UsdPhysics.FixedJoint.Define(stage, lock_path)
        # Body0 is the world frame; body1 is the chassis origin.
        lock.CreateBody1Rel().SetTargets([chassis.GetPath()])
        lock.CreateLocalPos0Attr(Gf.Vec3f(pose.ExtractTranslation()))
        lock.CreateLocalRot0Attr(Gf.Quatf(pose.ExtractRotationQuat()))
        lock.CreateExcludeFromArticulationAttr(True)
    print("[mission] AMR loading lock engaged", flush=True)
    return lock_path


def release_loading_lock(stage, lock_path):
    from pxr import Usd

    with Usd.EditContext(stage, stage.GetSessionLayer()):
        if not stage.RemovePrim(lock_path):
            raise RuntimeError("Could not release AMR loading lock")
    print("[mission] AMR loading lock released", flush=True)


def wake_vehicle(stage, articulation_path):
    from omni.physx import get_physx_simulation_interface
    from pxr import PhysicsSchemaTools, Sdf, UsdUtils

    stage_id = UsdUtils.StageCache.Get().GetId(stage).ToLongInt()
    encoded = PhysicsSchemaTools.sdfPathToInt(Sdf.Path(articulation_path))
    get_physx_simulation_interface().wake_up(stage_id, encoded)


def run(app, stage, sim, deck_path, articulation_path):
    import omni.physx
    import omni.timeline
    from isaacsim.core.prims import SingleArticulation, SingleRigidPrim
    from isaacsim.core.utils.types import ArticulationAction
    from pxr import Gf, PhysicsSchemaTools, Usd, UsdGeom, UsdPhysics, Vt
    from selective_vacuum import SelectiveVacuum

    def deck_transform():
        return UsdGeom.XformCache().GetLocalToWorldTransform(stage.GetPrimAtPath(deck_path))

    spawn = stage.GetPrimAtPath("/Hospital/AMR/NovaCarterSpawn")
    expected = UsdGeom.XformCache().GetLocalToWorldTransform(spawn)
    forward = Gf.Vec3d(1, 0, 0)
    parked_deck = None

    def check_amr_parked():
        current = deck_transform()
        reference = expected if parked_deck is None else parked_deck
        delta = current.ExtractTranslation() - reference.ExtractTranslation()
        heading_error = (current.TransformDir(forward) -
                         reference.TransformDir(forward)).GetLength()
        xy_error = np.hypot(delta[0], delta[1])
        if parked_deck is None:
            invalid = xy_error > .06 or heading_error > .06
        else:
            invalid = delta.GetLength() > .015 or heading_error > .035
        if invalid:
            raise RuntimeError(
                f"AMR left the loading pose: XY drift={xy_error * 1000:.1f} mm, "
                f"Z drift={delta[2] * 1000:+.1f} mm, heading-vector error={heading_error:.3f}"
            )
        if not sim.is_playing():
            raise InterruptedError
        return current

    drop = check_amr_parked().Transform(Gf.Vec3d(-.12, -.065, .75))

    with Usd.EditContext(stage, stage.GetSessionLayer()):
        for row, col in ALL:
            cap = UsdGeom.Gprim(stage.GetPrimAtPath(f"{RACKS}/FullA/Tube_{row}_{col}/Cap"))
            if not cap:
                raise RuntimeError(f"Missing FullA cap at slot {row}-{col}")
            cap.CreateDisplayColorAttr().Set(Vt.Vec3fArray([Gf.Vec3f(0.9, 0.05, 0.05)]))
    plans = plan(stage, drop)
    print("IK: all hospital waypoints and return paths solved", flush=True)
    robots = {role: SingleArticulation(prim_path=data[1]) for role, data in plans.items()}
    rack_paths = {name: f"{RACKS}/{name}/Rack" for name in ("TargetA", "TargetB")}
    racks = {name: SingleRigidPrim(prim_path=path) for name, path in rack_paths.items()}
    vacuum, jaw = (plans[role][0] for role in ("vacuum", "jaw"))
    fingers = {f"{jaw}/fg14_{side}_finger" for side in ("left", "right")}
    grip = {name: SelectiveVacuum(stage, f"{vacuum}/VacuumRackTool", f"{RACKS}/{name}")
            for name in ("FullA", "FullB")}
    stopped = False
    unsafe = set()
    hook_hits = set()
    current_rack = None
    seating = False

    def on_contacts(headers, _):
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
                    hook_hits.update(fingers.intersection((a, b)))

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
        if frame % 2 == 0:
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

    def ros_worker(filename, argument):
        # Isaac Sim's launcher exports Python 3.11 and bundled library paths.
        # Source the system ROS 2 environment afresh for its Python 3.12 worker.
        env = os.environ.copy()
        for key in ("PYTHONHOME", "PYTHONPATH", "LD_LIBRARY_PATH", "AMENT_PREFIX_PATH",
                    "COLCON_PREFIX_PATH", "CMAKE_PREFIX_PATH", "VIRTUAL_ENV"):
            env.pop(key, None)
        command = [
            "/bin/bash", "-c",
            'source /opt/ros/jazzy/setup.bash && '
            'source "$HOME/specimen_ai_ws/install/local_setup.bash" && '
            'exec /usr/bin/python3 "$@"',
            "ros-worker", str(FILES / filename), argument,
        ]
        with subprocess.Popen(command, env=env, stdout=subprocess.PIPE,
                              stderr=subprocess.PIPE, text=True) as worker:
            try:
                deadline = time.monotonic() + 50
                frame = 0
                while worker.poll() is None:
                    if time.monotonic() >= deadline:
                        raise RuntimeError(f"{filename} timed out")
                    tick(frame)
                    frame += 1
                output, error = worker.communicate()
                if worker.returncode:
                    raise RuntimeError(f"{filename} failed: {error.strip().splitlines()[-1] if error.strip() else worker.returncode}")
                return output
            finally:
                if worker.poll() is None:
                    worker.kill()
    def get_detected_xy():
        inspection_id = f"target-a-{uuid4().hex[:12]}"
        print(f"Requesting CCTV inspection: {inspection_id}", flush=True)
        pose = json.loads(ros_worker("receive_integrated_inspection.py", inspection_id))
        print(f"{inspection_id}: TargetA OK, using detected XY {pose['x']:.6f}, {pose['y']:.6f}", flush=True)
        return pose["x"], pose["y"]

    def execute():
        nonlocal stopped, current_rack, seating, parked_deck
        for tool in grip.values():
            tool.reset()
        for path in rack_paths.values():
            UsdPhysics.RigidBodyAPI.Get(stage, path).GetKinematicEnabledAttr().Set(True)
        unsafe.clear()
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
        for index, (source, target, slots) in enumerate((
            ("FullA", "TargetA", ALL),
        )):
            for role in ("vacuum", "jaw"):
                print(f"{role}: {source} → {target} ({len(slots)} tubes)", flush=True)
                robot = robots[role]
                current_rack = rack_paths[target]
                seated = 0
                legs = plans[role][3][index]
                if role == "jaw":
                    verify_slots(source, target, slots)
                    pick_xy = get_detected_xy()
                    sample = check_amr_parked()
                    for frame in range(60):
                        tick(frame)
                        measured = check_amr_parked()
                        if (measured.ExtractTranslation() - sample.ExtractTranslation()).GetLength() > .005:
                            raise RuntimeError("AMR deck is still settling before pickup")
                    parked_deck = measured
                    live_drop = parked_deck.Transform(Gf.Vec3d(-.12, -.065, .75))
                    print(f"Stable AMR deck placement: {live_drop}", flush=True)
                    detected = plan(stage, live_drop, pick_xy)
                    if np.max(np.abs(detected["jaw"][2] - plans["jaw"][2])) > .003:
                        raise RuntimeError("Detected plan changes the jaw park branch")
                    legs = detected["jaw"][3][index]
                for samples, start, finish, seconds, action in legs:
                    seating = action in ("seat", "lift")
                    lost = 0
                    if action == "seat":
                        seated = 0
                    frames = round(seconds / DT) + 40
                    for frame in range(1, frames + 1):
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
                        check_amr_parked()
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
                        verify_on_deck(source, target, slots)
                    elif action == "park":
                        actual = robot.get_joint_positions(joint_indices=ids[role])[:6]
                        if np.max(np.abs(actual-plans[role][2])) > .035:
                            raise RuntimeError(f"{role}: park interlock failed")
                        if role == "vacuum":
                            UsdPhysics.RigidBodyAPI.Get(stage, current_rack).GetKinematicEnabledAttr().Set(False)
                seating = False
        check_amr_parked()
        verify_on_deck("FullA", "TargetA", ALL)
        print("TargetA seated on deck; both arms parked", flush=True)
        release_loading_lock(stage, loading_lock)
        # Flush the removal through physics before sending a navigation goal.
        tick()
        wake_vehicle(stage, articulation_path)
        check_amr_parked()
        ros_worker("publish_amr_lab.py", "1")
        print("Published /lab_id=1 for LabA", flush=True)

    def verify_on_deck(source, target, slots):
        inverse = deck_transform().GetInverse()
        rack = stage.GetPrimAtPath(rack_paths[target])
        transform = UsdGeom.XformCache().GetLocalToWorldTransform(rack)
        corners = [inverse.Transform(transform.Transform(Gf.Vec3d(x, y, 0)))
                   for x in (0, .12) for y in (0, .08)]
        if any(abs(p[0]) >= .211 or abs(p[1]) >= .157 or abs(p[2] - .75) > .006
               for p in corners):
            raise RuntimeError(f"Rack is not seated inside AMR deck: {corners}")
        verify_slots(source, target, slots)

    try:
        loading_lock = engage_loading_lock(stage, deck_path.GetParentPath())
        execute()
    finally:
        del contact_sub, timeline_sub


if __name__ == "__main__":
    from pxr import Gf
    from mission_stage import planning_stage

    stage = planning_stage()
    spawn = stage.GetPrimAtPath("/Hospital/AMR/NovaCarterSpawn")
    from pxr import UsdGeom
    pose = UsdGeom.XformCache().GetLocalToWorldTransform(spawn)
    drop = pose.Transform(Gf.Vec3d(-.12, -.065, .75))
    print("Planned deck placement:", drop)
    print("Validated", sum(len(legs) for data in plan(stage, drop).values()
                           for legs in data[3]), "trajectory legs")
