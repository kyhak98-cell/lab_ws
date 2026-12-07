"""Seat the L-tips with a 6 mm lift in the open Isaac Sim scene."""
import asyncio
import json
from pathlib import Path
import runpy
import time
import traceback

HERE = Path(__file__).resolve().parent
REPORT = HERE / "inspection_pickup_seat_result.txt"
LAB = Path(__file__).resolve().parents[1] / "isaacpjt/specimen_lab"


async def seat_in_isaac(result_file="/tmp/pickup-preview-001.json"):
    import numpy as np
    import omni.physx
    import omni.timeline
    import omni.usd
    from isaacsim.core.prims import SingleArticulation
    from isaacsim.core.utils.types import ArticulationAction
    from pxr import Gf, PhysicsSchemaTools, PhysxSchema, Usd, UsdGeom, UsdPhysics

    state = {"state": "ERROR", "motion_started": False}
    subscription = None
    try:
        stage = omni.usd.get_context().get_stage()
        timeline = omni.timeline.get_timeline_interface()
        if stage is None or not timeline.is_playing():
            raise RuntimeError("The hospital scene must be playing.")
        helper = runpy.run_path(str(HERE / "inspection_pickup_preview.py"))
        preview = helper["preview_in_isaac"](result_file)
        if preview["rack_xy_error_mm"] > 5 or abs(preview["rack_yaw_deg_mod_180"] - 90) > 3:
            raise RuntimeError("TargetA moved or is outside the fixed jaw orientation.")
        state["inspection_id"] = preview["inspection_id"]
        root_path, rack_path = helper["ROBOT_PATH"], helper["RACK_PATH"]
        root, rack = (stage.GetPrimAtPath(p) for p in (root_path, rack_path))
        articulation, = [p for p in Usd.PrimRange(root) if p.HasAPI(UsdPhysics.ArticulationRootAPI)]
        robot = SingleArticulation(prim_path=str(articulation.GetPath()))
        robot.initialize()

        module = runpy.run_path(str(LAB / "test_specimen_table_ends.py"))
        model = Usd.Stage.Open(str(LAB / "M0609_2FG14_LTip.usd"))
        ik = module["get_ik"](model.GetDefaultPrim().GetCustomDataByKey("m0609Kinematics"))
        indices = np.array([robot.get_dof_index(n) for n in module["ARM"] + module["JAWS"]])
        joints = np.asarray(robot.get_joint_positions(joint_indices=indices))
        if joints.shape != (8,) or not np.isfinite(joints).all():
            raise RuntimeError("Could not read the eight arm and jaw joints.")

        world = UsdGeom.XformCache().GetLocalToWorldTransform(root)
        inverse = world.GetInverse()
        q = joints[:6].copy()
        start, orientation, _, _ = ik.pose(q)
        x, y, _ = preview["pickup_world"]
        pickup = np.array(inverse.Transform(Gf.Vec3d(x, y, 0.8217)))
        if (np.linalg.norm(start - pickup) > 0.003
                or np.linalg.norm(orientation - module["ORIENTATION"]) > 0.06
                or np.any(np.abs(joints[6:] - module["SEATED_JAW"]) > 0.002)):
            raise RuntimeError("Expected the closed gripper at the verified pickup point.")
        target = np.array(inverse.Transform(world.Transform(Gf.Vec3d(*start))
                                            + Gf.Vec3d(0, 0, 0.006)))
        commands = []
        for u in np.linspace(0, 1, 41)[1:]:
            next_q = ik.solve(start + u * (target - start), q)
            if np.max(np.abs(next_q - q)) > 0.05:
                raise RuntimeError("IK joint step exceeds 0.05 rad.")
            commands.append(next_q)
            q = next_q

        fingers = {f"{root_path}/fg14_{side}_finger" for side in ("left", "right")}
        finger_prims = [stage.GetPrimAtPath(path) for path in sorted(fingers)]
        if not all(prim.IsValid() for prim in finger_prims):
            raise RuntimeError("Missing left or right finger actor.")
        tube_prims = []
        for row in range(1, 4):
            for col in range(1, 5):
                path = f"{rack.GetParent().GetPath()}/Tube_{row}_{col}"
                tube = stage.GetPrimAtPath(path)
                if not tube.IsValid():
                    raise RuntimeError(f"Missing physical tube: {path}")
                expected = Gf.Vec3d(0.0225 + (col - 1) * 0.025,
                                    0.015 + (row - 1) * 0.025, 0.008)
                tube_prims.append((tube, expected))

        def check_tube_seating():
            cache = UsdGeom.XformCache()
            rack_inverse = cache.GetLocalToWorldTransform(rack).GetInverse()
            for tube, expected in tube_prims:
                tube_world = cache.GetLocalToWorldTransform(tube).ExtractTranslation()
                offset_mm = 1000 * (rack_inverse.Transform(tube_world) - expected).GetLength()
                if offset_mm > 5:
                    raise RuntimeError(f"Tube out of slot: {tube.GetName()} ({offset_mm:.1f} mm)")

        check_tube_seating()
        contacts = {}
        unwanted = set()

        def on_contacts(headers, _):
            for header in headers:
                if not header.num_contact_data:
                    continue
                a, b = (str(PhysicsSchemaTools.intToSdfPath(v))
                        for v in (header.actor0, header.actor1))
                if any(p.startswith(root_path + "/") for p in (a, b)) and any(
                    p.startswith("/Hospital/SpecimenRacks/") and "/Tube_" in p for p in (a, b)
                ):
                    unwanted.add("jaw-to-tube contact")
                if rack_path in (a, b) and any(
                    str(PhysicsSchemaTools.intToSdfPath(v)).endswith("/LTip")
                    for v in (header.collider0, header.collider1)
                ):
                    for finger in fingers.intersection((a, b)):
                        contacts[finger] = time.monotonic()

        subscription = omni.physx.get_physx_simulation_interface().subscribe_contact_report_events(on_contacts)
        initial_z = UsdGeom.XformCache().GetLocalToWorldTransform(rack).ExtractTranslation()[2]
        with Usd.EditContext(stage, stage.GetSessionLayer()):
            for prim in [rack, *finger_prims]:
                PhysxSchema.PhysxContactReportAPI.Apply(prim).CreateThresholdAttr(0)
            UsdPhysics.RigidBodyAPI(rack).CreateKinematicEnabledAttr(False)

        for command in commands:
            if not timeline.is_playing() or omni.usd.get_context().get_stage() != stage:
                raise RuntimeError("Simulation paused during seating.")
            check_tube_seating()
            if unwanted:
                raise RuntimeError(", ".join(sorted(unwanted)))
            robot.apply_action(ArticulationAction(
                joint_positions=np.r_[command, module["SEATED_JAW"], module["SEATED_JAW"]],
                joint_indices=indices,
            ))
            state["motion_started"] = True
            await asyncio.sleep(0.04)

        await asyncio.sleep(0.3)
        if not timeline.is_playing() or omni.usd.get_context().get_stage() != stage:
            raise RuntimeError("Simulation paused before seating verification.")
        check_tube_seating()
        final_z = UsdGeom.XformCache().GetLocalToWorldTransform(rack).ExtractTranslation()[2]
        state["rack_rise_mm"] = round(float(1000 * (final_z - initial_z)), 3)
        state["recent_ltip_contacts"] = sorted(p for p, t in contacts.items() if time.monotonic() - t < 0.3)
        if unwanted:
            raise RuntimeError(", ".join(sorted(unwanted)))
        seated = (3 <= state["rack_rise_mm"] <= 9
                  and set(state["recent_ltip_contacts"]) == fingers)
        state["state"] = "SEAT_PASS" if seated else "SEAT_UNCONFIRMED"
    except Exception:
        state["error"] = traceback.format_exc()
    finally:
        subscription = None
        REPORT.write_text(json.dumps(state, indent=2), encoding="utf-8")
        print(f"{state['state']}: {REPORT}")
    return state
