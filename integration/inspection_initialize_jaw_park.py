"""Initialize the right Isaac Sim arm at the existing controller's park pose."""
import json
from pathlib import Path
import runpy
import traceback


def initialize_in_isaac():
    import numpy as np
    import omni.timeline
    import omni.usd
    from isaacsim.core.prims import SingleArticulation
    from isaacsim.core.utils.types import ArticulationAction
    from pxr import Gf, Usd, UsdGeom, UsdPhysics

    report = Path(__file__).with_name("inspection_initialize_jaw_park_result.txt")
    state = {"state": "ERROR"}
    try:
        stage = omni.usd.get_context().get_stage()
        if stage is None or not omni.timeline.get_timeline_interface().is_playing():
            raise RuntimeError("Open the hospital scene and press Play first.")
        root_path = "/Hospital/Furniture/Collection/StandLower/ArmMount/M0609_2FG14"
        root = stage.GetPrimAtPath(root_path)
        if not root.IsValid():
            raise RuntimeError(f"Missing simulated arm: {root_path}")
        articulation, = [
            p for p in Usd.PrimRange(root) if p.HasAPI(UsdPhysics.ArticulationRootAPI)
        ]
        lab = Path(__file__).resolve().parents[1] / "isaacpjt/specimen_lab"
        module = runpy.run_path(str(lab / "test_specimen_table_ends.py"))
        model = Usd.Stage.Open(str(lab / "M0609_2FG14_LTip.usd"))
        ik = module["get_ik"](model.GetDefaultPrim().GetCustomDataByKey("m0609Kinematics"))
        world = UsdGeom.XformCache(Usd.TimeCode.Default()).GetLocalToWorldTransform(root)
        park = Gf.Vec3d(1.62, 2.79, 0.96)
        target = np.array(world.GetInverse().Transform(park))
        q = ik.solve(target, np.zeros(6), restarts=True)
        robot = SingleArticulation(prim_path=str(articulation.GetPath()))
        robot.initialize()
        indices = np.array([robot.get_dof_index(name) for name in module["ARM"] + module["JAWS"]])
        if len(set(indices)) != 8 or np.any(indices < 0):
            raise RuntimeError("Could not resolve the right arm and jaw joint indices.")
        positions = np.r_[q, 0.025, 0.025]
        robot.set_joint_positions(positions, joint_indices=indices)
        robot.set_joint_velocities(np.zeros(8), joint_indices=indices)
        robot.apply_action(ArticulationAction(joint_positions=positions, joint_indices=indices))
        measured = robot.get_joint_positions(joint_indices=indices)
        actual = world.Transform(Gf.Vec3d(*ik.pose(np.asarray(measured[:6]))[0]))
        error = float(1000 * (actual - park).GetLength())
        state.update(state="PARK_READY" if error <= 12 else "PARK_ERROR",
                     tcp_world=list(actual), park_error_mm=error)
    except Exception:
        state["error"] = traceback.format_exc()
    finally:
        report.write_text(json.dumps(state, indent=2), encoding="utf-8")
        print(f"{state['state']}: {report}")
    return state
