"""Close the simulated gripper at the diagonal pickup pose without lifting."""
import asyncio
import json
from pathlib import Path
import runpy
import traceback

HERE = Path(__file__).resolve().parent
REPORT = HERE / "inspection_diagonal_close_result.txt"
LAB = Path(__file__).resolve().parents[1] / "isaacpjt/specimen_lab"


async def close_in_isaac(result_file="/tmp/pickup-diagonal-001.json", *, diagnose_only=False, pickup_xy_offset=(0.0, 0.0)):
    import numpy as np
    import omni.timeline
    import omni.usd
    from isaacsim.core.prims import SingleArticulation
    from isaacsim.core.utils.types import ArticulationAction
    from pxr import Gf, Usd, UsdGeom, UsdPhysics

    state = {"state": "ERROR", "motion_started": False}
    try:
        stage = omni.usd.get_context().get_stage()
        timeline = omni.timeline.get_timeline_interface()
        if stage is None or not timeline.is_playing():
            raise RuntimeError("The hospital scene must be playing.")
        preview_module = runpy.run_path(str(HERE / "inspection_pickup_preview.py"))
        preview = preview_module["preview_in_isaac"](result_file)
        state["inspection_id"] = preview["inspection_id"]
        if preview["rack_xy_error_mm"] > 5 or abs(preview["rack_yaw_deg_mod_180"] - 45) > 3:
            raise RuntimeError("TargetA moved or is outside the 45-degree test range.")
        root = stage.GetPrimAtPath(preview_module["ROBOT_PATH"])
        rack = stage.GetPrimAtPath(preview_module["RACK_PATH"])
        articulation, = [p for p in Usd.PrimRange(root) if p.HasAPI(UsdPhysics.ArticulationRootAPI)]
        robot = SingleArticulation(prim_path=str(articulation.GetPath()))
        robot.initialize()

        module = runpy.run_path(str(LAB / "test_specimen_table_ends.py"))
        model = Usd.Stage.Open(str(LAB / "M0609_2FG14_LTip.usd"))
        ik = module["get_ik"](model.GetDefaultPrim().GetCustomDataByKey("m0609Kinematics"))
        indices = np.array([robot.get_dof_index(name) for name in module["ARM"] + module["JAWS"]])
        joints = np.asarray(robot.get_joint_positions(joint_indices=indices))
        if joints.shape != (8,) or not np.isfinite(joints).all():
            raise RuntimeError("Could not read the eight arm and jaw joints.")
        world = UsdGeom.XformCache().GetLocalToWorldTransform(root)
        local_tcp, facing, _, _ = ik.pose(joints[:6])
        point = world.Transform(Gf.Vec3d(*local_tcp))
        axis = np.array(world.GetInverse().TransformDir(Gf.Vec3d(0, 0, 1)))
        axis /= np.linalg.norm(axis)
        delta = (preview["rack_yaw_deg_mod_180"] - 90 + 90) % 180 - 90
        expected = module["rotation"](axis, np.deg2rad(delta)) @ module["ORIENTATION"]
        orientation_error = float(np.linalg.norm(facing - expected))
        relative = expected.T @ facing
        angle = np.arccos(np.clip((np.trace(relative) - 1) / 2, -1.0, 1.0))
        x, y, _ = preview["pickup_world"]
        x += pickup_xy_offset[0]
        y += pickup_xy_offset[1]
        state["pickup_xy_offset_m"] = list(pickup_xy_offset)
        state.update(
            orientation_error_deg=float(np.rad2deg(angle)),
            orientation_matrix_error=orientation_error,
            expected_yaw_adjustment_deg=delta,
            tcp_world=list(point),
            tcp_error_mm=1000 * (point - Gf.Vec3d(x, y, 0.8217)).GetLength(),
            jaw_positions_m=joints[6:].tolist(),
            joints_rad=joints[:6].tolist(),
        )
        if diagnose_only:
            state["state"] = "DIAGONAL_CLOSE_DIAGNOSTIC"
            return state
        if orientation_error > .06:
            raise RuntimeError("Gripper is not aligned to the diagonal rack.")
        if state["tcp_error_mm"] > 3 or np.any(np.abs(joints[6:] - 0.025) > 0.002):
            raise RuntimeError("Expected open fingers at the verified pickup point.")

        jaw_prims = {p.GetName(): p for p in Usd.PrimRange(root) if p.GetName() in module["JAWS"]}
        if len(jaw_prims) != 2:
            raise RuntimeError("Could not find both jaw drive prims.")
        with Usd.EditContext(stage, stage.GetSessionLayer()):
            for prim in jaw_prims.values():
                drive = UsdPhysics.DriveAPI.Apply(prim, "linear")
                drive.CreateTypeAttr("force")
                drive.CreateStiffnessAttr(12000)
                drive.CreateDampingAttr(110)
                drive.CreateMaxForceAttr(12)

        initial_rack = UsdGeom.XformCache().GetLocalToWorldTransform(rack).ExtractTranslation()
        goal = module["SEATED_JAW"]
        for step in range(1, 51):
            if not timeline.is_playing() or omni.usd.get_context().get_stage() != stage:
                raise RuntimeError("Simulation paused during close.")
            u = step / 50
            opening = joints[6:] + (goal - joints[6:]) * (u * u * (3 - 2 * u))
            robot.apply_action(ArticulationAction(
                joint_positions=np.r_[joints[:6], opening], joint_indices=indices
            ))
            state["motion_started"] = True
            await asyncio.sleep(0.04)
            moved = UsdGeom.XformCache().GetLocalToWorldTransform(rack).ExtractTranslation()
            state["rack_displacement_mm"] = float(1000 * (moved - initial_rack).GetLength())
            if state["rack_displacement_mm"] > 3:
                raise RuntimeError("Rack shifted over 3 mm during closure.")
        await asyncio.sleep(0.5)
        if not timeline.is_playing() or omni.usd.get_context().get_stage() != stage:
            raise RuntimeError("Simulation paused before checking the jaw positions.")
        measured = np.asarray(robot.get_joint_positions(joint_indices=indices))[6:]
        state["jaw_positions_m"] = measured.tolist()
        state["jaw_target_m"] = goal
        state["state"] = "DIAGONAL_CLOSE_PASS" if np.all(np.abs(measured - goal) <= 0.002) else "DIAGONAL_CLOSE_ERROR"
    except Exception:
        state["error"] = traceback.format_exc()
    finally:
        REPORT.write_text(json.dumps(state, indent=2), encoding="utf-8")
        print(f"{state['state']}: {REPORT}")
    return state
