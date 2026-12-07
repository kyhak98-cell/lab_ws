"""Prepare physical tubes and check open-jaw motion at the detected diagonal pose."""
import asyncio
import json
from pathlib import Path
import runpy
import traceback

HERE = Path(__file__).resolve().parent
LAB = Path(__file__).resolve().parents[1] / "isaacpjt/specimen_lab"
ROOT = "/Hospital/SpecimenRacks/TargetA"
REPORT = HERE / "inspection_diagonal_motion_result.txt"


def enable_test_physics():
    import omni.timeline
    import omni.usd
    from pxr import Usd, UsdPhysics

    timeline = omni.timeline.get_timeline_interface()
    stage = omni.usd.get_context().get_stage()
    if stage is None or not timeline.is_stopped():
        raise RuntimeError("Press Stop in the existing 45-degree test scene.")
    root = stage.GetPrimAtPath(ROOT)
    if not root.IsValid() or root.GetAttribute("xformOp:rotateZ").Get() != 45:
        raise RuntimeError("Prepare the 45-degree TargetA scene first.")
    tubes = [p for p in root.GetChildren() if p.GetName().startswith("InspectionTestTube")]
    if len(tubes) != 12 or not all(p.HasAPI(UsdPhysics.RigidBodyAPI) for p in tubes):
        raise RuntimeError("Expected 12 test tubes with rigid body schemas.")
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        for tube in tubes:
            body = UsdPhysics.RigidBodyAPI(tube)
            body.CreateRigidBodyEnabledAttr(True)
            for part in Usd.PrimRange(tube):
                if part.HasAPI(UsdPhysics.CollisionAPI):
                    UsdPhysics.CollisionAPI(part).CreateCollisionEnabledAttr(True)
    print("DIAGONAL_PHYSICS_READY: 12 tubes enabled")


async def run_diagonal(result_file="/tmp/pickup-diagonal-001.json", *, pickup_xy_offset=(0.0, 0.0)):
    import numpy as np
    import omni.physx
    import omni.timeline
    import omni.usd
    from isaacsim.core.prims import SingleArticulation
    from isaacsim.core.utils.types import ArticulationAction
    from pxr import Gf, PhysicsSchemaTools, PhysxSchema, Usd, UsdGeom, UsdPhysics

    timeline = omni.timeline.get_timeline_interface()
    stage = omni.usd.get_context().get_stage()
    record = {"state": "ERROR", "motion_started": False}
    contacts = []
    subscription = None
    try:
        if stage is None or not timeline.is_playing():
            raise RuntimeError("The diagonal hospital scene must be playing.")
        helper = runpy.run_path(str(HERE / "inspection_pickup_preview.py"))
        preview = helper["preview_in_isaac"](result_file)
        yaw = preview["rack_yaw_deg_mod_180"]
        record.update(inspection_id=preview["inspection_id"], detected_yaw_deg=yaw)
        if (abs(yaw - 45) > 3 or preview["rack_xy_error_mm"] > 5
                or preview["color_state"] != "RED_ONLY"):
            raise RuntimeError("Expected a valid red TargetA result near 45 degrees.")

        root_path = helper["ROBOT_PATH"]
        root = stage.GetPrimAtPath(root_path)
        group = stage.GetPrimAtPath(ROOT)
        rack = group.GetChild("Rack")
        tubes = [p for p in group.GetChildren() if p.GetName().startswith("InspectionTestTube")]
        if len(tubes) != 12 or any(
            not UsdPhysics.RigidBodyAPI(tube).GetRigidBodyEnabledAttr().Get() for tube in tubes
        ):
            raise RuntimeError("Run enable_test_physics before playing the scene.")
        if abs(group.GetAttribute("xformOp:rotateZ").Get() - 45) > 0.1:
            raise RuntimeError("The current TargetA rotation no longer matches this test.")

        def check_tubes():
            cache = UsdGeom.XformCache()
            world_to_rack = cache.GetLocalToWorldTransform(rack).GetInverse()
            for tube in tubes:
                name = tube.GetName()
                row, col = (1, 1) if name == "InspectionTestTube" else map(int, name.split("_")[1:])
                expected = Gf.Vec3d(.0225 + (col - 1) * .025,
                                    .015 + (row - 1) * .025, .008)
                actual = world_to_rack.Transform(
                    cache.GetLocalToWorldTransform(tube).ExtractTranslation()
                )
                if (actual - expected).GetLength() > .005:
                    raise RuntimeError(f"Physical tube outside its slot: {name}")

        check_tubes()
        articulation, = [p for p in Usd.PrimRange(root) if p.HasAPI(UsdPhysics.ArticulationRootAPI)]
        robot = SingleArticulation(prim_path=str(articulation.GetPath()))
        robot.initialize()

        module = runpy.run_path(str(LAB / "test_specimen_table_ends.py"))
        model = Usd.Stage.Open(str(LAB / "M0609_2FG14_LTip.usd"))
        ik = module["get_ik"](model.GetDefaultPrim().GetCustomDataByKey("m0609Kinematics"))
        globals_for_solver = type(ik).solve.__globals__
        orientation = globals_for_solver["ORIENTATION"].copy()
        ids = np.array([robot.get_dof_index(k) for k in module["ARM"] + module["JAWS"]])
        if len(set(ids)) != 8 or np.any(ids < 0):
            raise RuntimeError("Could not resolve the right arm and jaw joint indices.")
        joints = np.asarray(robot.get_joint_positions(joint_indices=ids))
        if joints.shape != (8,) or not np.isfinite(joints).all():
            raise RuntimeError("Could not read the eight arm and jaw positions.")
        inverse = UsdGeom.XformCache().GetLocalToWorldTransform(root).GetInverse()

        def local(point):
            return np.array(inverse.Transform(Gf.Vec3d(*point)))

        q = joints[:6].copy()
        current, actual_orientation, _, _ = ik.pose(q)
        if (np.linalg.norm(current - local((1.62, 2.79, 0.96))) > .012
                or np.linalg.norm(actual_orientation - orientation) > .06
                or np.any(np.abs(joints[6:] - .025) > .002)):
            raise RuntimeError("Initialize the right arm to its open-jaw parking pose first.")

        axis = np.array(inverse.TransformDir(Gf.Vec3d(0, 0, 1)))
        axis /= np.linalg.norm(axis)
        delta = (yaw - 90 + 90) % 180 - 90
        x, y, _ = preview["pickup_world"]
        x += pickup_xy_offset[0]
        y += pickup_xy_offset[1]
        record["pickup_xy_offset_m"] = list(pickup_xy_offset)
        targets = {"approach": local((x, y, .92)), "descent": local((x, y, .8217))}
        commands = {"rotate": [], "approach": [], "descent": []}
        try:
            for fraction in np.linspace(0, 1, 61)[1:]:
                globals_for_solver["ORIENTATION"] = module["rotation"](
                    axis, np.deg2rad(delta * fraction)
                ) @ orientation
                next_q = ik.solve(current, q)
                if np.max(np.abs(next_q - q)) > .05:
                    raise RuntimeError("Rotation joint step exceeds 0.05 rad.")
                commands["rotate"].append(next_q)
                q = next_q
            goal_orientation = globals_for_solver["ORIENTATION"].copy()
            for name, target in targets.items():
                for fraction in np.linspace(0, 1, 101)[1:]:
                    next_q = ik.solve(current + fraction * (target - current), q)
                    if np.max(np.abs(next_q - q)) > .05:
                        raise RuntimeError(f"{name} joint step exceeds 0.05 rad.")
                    commands[name].append(next_q)
                    q = next_q
                current = target
        finally:
            globals_for_solver["ORIENTATION"] = orientation

        finger_roots = [stage.GetPrimAtPath(f"{root_path}/fg14_{side}_finger")
                        for side in ("left", "right")]
        if not all(prim.IsValid() for prim in finger_roots):
            raise RuntimeError("Missing left or right finger prim.")
        with Usd.EditContext(stage, stage.GetSessionLayer()):
            for prim in (rack, *tubes, *finger_roots):
                PhysxSchema.PhysxContactReportAPI.Apply(prim).CreateThresholdAttr(0)
                for part in Usd.PrimRange(prim):
                    if part.HasAPI(UsdPhysics.CollisionAPI):
                        shape = PhysxSchema.PhysxCollisionAPI.Apply(part)
                        shape.CreateContactOffsetAttr(
                            .001 if part.GetName() == "RubberPad" else .0005
                        )
                        shape.CreateRestOffsetAttr(0)

        def on_contacts(headers, _):
            for header in headers:
                if not header.num_contact_data:
                    continue
                a, b = (str(PhysicsSchemaTools.intToSdfPath(v))
                        for v in (header.actor0, header.actor1))
                if ((a.startswith(root_path + "/") and b.startswith(ROOT + "/"))
                        or (b.startswith(root_path + "/") and a.startswith(ROOT + "/"))):
                    if not contacts:
                        shapes = [str(PhysicsSchemaTools.intToSdfPath(v))
                                  for v in (header.collider0, header.collider1)]
                        contacts.append({"actors": [a, b], "colliders": shapes})

        subscription = omni.physx.get_physx_simulation_interface().subscribe_contact_report_events(on_contacts)

        def check_active():
            if not timeline.is_playing() or omni.usd.get_context().get_stage() != stage:
                raise RuntimeError("Simulation paused or stage changed.")
            if contacts:
                timeline.pause()
                measured = np.asarray(robot.get_joint_positions(joint_indices=ids))
                position, _, _, _ = ik.pose(measured[:6])
                record["contact"] = contacts[0]
                record["tcp_world_at_contact"] = list(
                    inverse.GetInverse().Transform(Gf.Vec3d(*position))
                )
                raise RuntimeError("Gripper contacted TargetA during open-jaw motion.")

        record["jaw_rotation_from_90_deg"] = delta
        for name, path in commands.items():
            record["phase"] = name
            for command in path:
                check_active()
                robot.apply_action(ArticulationAction(
                    joint_positions=np.r_[command, .025, .025], joint_indices=ids
                ))
                record["motion_started"] = True
                await asyncio.sleep(.05)
            await asyncio.sleep(.4)
            check_active()
            check_tubes()
            if name in targets:
                measured = np.asarray(robot.get_joint_positions(joint_indices=ids))
                point, facing, _, _ = ik.pose(measured[:6])
                error = float(1000 * np.linalg.norm(point - targets[name]))
                record[f"{name}_error_mm"] = error
                if (error > (5 if name == "approach" else 3)
                        or np.linalg.norm(facing - goal_orientation) > .06
                        or np.any(np.abs(measured[6:] - .025) > .002)):
                    raise RuntimeError(f"{name} did not reach the open-jaw target pose.")
        record["state"] = "DIAGONAL_DESCENT_PASS"
    except Exception:
        record["error"] = traceback.format_exc()
    finally:
        subscription = None
        REPORT.write_text(json.dumps(record, indent=2), encoding="utf-8")
        print(f"{record['state']}: {REPORT}")
    return record
