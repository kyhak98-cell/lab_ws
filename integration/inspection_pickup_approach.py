"""Move the simulated jaw arm from its known parking pose to the rack approach."""
import asyncio
import json
from pathlib import Path
import runpy
import traceback

HERE = Path(__file__).resolve().parent
REPORT = HERE / "inspection_pickup_approach_result.txt"
LAB = Path(__file__).resolve().parents[1] / "isaacpjt/specimen_lab"


async def approach_in_isaac(result_file="/tmp/pickup-preview-001.json"):
    import numpy as np
    import omni.kit.app
    import omni.timeline
    import omni.usd
    from isaacsim.core.prims import SingleArticulation
    from isaacsim.core.utils.types import ArticulationAction
    from pxr import Gf, Usd, UsdGeom, UsdPhysics

    timeline = omni.timeline.get_timeline_interface()
    app = omni.kit.app.get_app()
    stage = omni.usd.get_context().get_stage()
    state = {"state": "PRECHECK", "motion_started": False}
    try:
        if stage is None or not timeline.is_playing():
            raise RuntimeError("Open the hospital scene and press Play first.")
        preview_module = runpy.run_path(str(HERE / "inspection_pickup_preview.py"))
        preview = preview_module["preview_in_isaac"](result_file)
        state["inspection_id"] = preview["inspection_id"]
        if preview["rack_xy_error_mm"] > 5 or abs(preview["rack_yaw_deg_mod_180"] - 90) > 3:
            raise RuntimeError("TargetA moved or is outside the fixed gripper orientation.")

        root = stage.GetPrimAtPath(preview_module["ROBOT_PATH"])
        articulation, = [p for p in Usd.PrimRange(root)
                         if p.HasAPI(UsdPhysics.ArticulationRootAPI)]
        robot = SingleArticulation(prim_path=str(articulation.GetPath()))
        robot.initialize()
        modules = runpy.run_path(str(LAB / "test_specimen_table_ends.py"))
        indices = np.array([robot.get_dof_index(name)
                            for name in modules["ARM"] + modules["JAWS"]])
        positions = np.asarray(robot.get_joint_positions(joint_indices=indices))
        if positions.shape != (8,) or not np.isfinite(positions).all():
            raise RuntimeError("Could not read the jaw arm's eight joint positions.")

        model = Usd.Stage.Open(str(LAB / "M0609_2FG14_LTip.usd"))
        ik = modules["get_ik"](model.GetDefaultPrim().GetCustomDataByKey("m0609Kinematics"))
        world = UsdGeom.XformCache(Usd.TimeCode.Default()).GetLocalToWorldTransform(root)
        inverse = world.GetInverse()
        park = np.array(inverse.Transform(Gf.Vec3d(1.62, 2.79, 0.96)))
        target = np.array(preview["approach_robot_base"])
        q = positions[:6].copy()
        start, orientation, _, _ = ik.pose(q)
        state["current_tcp_world"] = list(world.Transform(Gf.Vec3d(*start)))
        state["park_error_mm"] = float(1000 * np.linalg.norm(start - park))
        endpoint_error = float(1000 * np.linalg.norm(start - target))
        if (endpoint_error <= 5
                and np.linalg.norm(orientation - modules["ORIENTATION"]) <= 0.06
                and np.all(np.abs(positions[6:] - 0.025) <= 0.002)):
            state.update(
                state="ALREADY_AT_APPROACH",
                tcp_world=state["current_tcp_world"],
                target_world=preview["approach_world"],
                endpoint_error_mm=endpoint_error,
                jaw_positions_m=positions[6:].tolist(),
            )
            return state
        if state["park_error_mm"] > 12 or np.linalg.norm(orientation - modules["ORIENTATION"]) > 0.06:
            raise RuntimeError("Jaw arm is not at the existing parking pose. No joint targets sent.")

        commands = []
        for fraction in np.linspace(0.0, 1.0, 101)[1:]:
            point = start + fraction * (target - start)
            next_q = ik.solve(point, q)
            if np.max(np.abs(next_q - q)) > 0.05:
                raise RuntimeError("IK joint step exceeds 0.05 rad. No joint targets sent.")
            commands.append(next_q.copy())
            q = next_q

        def active():
            return timeline.is_playing() and omni.usd.get_context().get_stage() == stage

        def send(values):
            robot.apply_action(ArticulationAction(joint_positions=values, joint_indices=indices))

        if not active():
            raise RuntimeError("Simulation paused during precheck.")
        state["motion_started"] = True
        send(np.r_[positions[:6], 0.025, 0.025])
        await asyncio.sleep(0.8)
        for command in commands:
            if not active():
                raise RuntimeError("Simulation paused during approach.")
            send(np.r_[command, 0.025, 0.025])
            await asyncio.sleep(0.06)
            await app.next_update_async()
        await asyncio.sleep(0.5)
        if not active():
            raise RuntimeError("Simulation paused before the endpoint check.")
        measured = np.asarray(robot.get_joint_positions(joint_indices=indices))
        actual, _, _, _ = ik.pose(measured[:6])
        state["tcp_world"] = list(world.Transform(Gf.Vec3d(*actual)))
        state["target_world"] = preview["approach_world"]
        state["endpoint_error_mm"] = float(1000 * np.linalg.norm(actual - target))
        state["jaw_positions_m"] = measured[6:].tolist()
        state["state"] = "APPROACH_PASS" if state["endpoint_error_mm"] <= 5 else "APPROACH_ERROR"
    except Exception:
        state["state"] = "ERROR"
        state["error"] = traceback.format_exc()
    finally:
        REPORT.write_text(json.dumps(state, indent=2), encoding="utf-8")
        print(f"{state['state']}: {REPORT}")
    return state
