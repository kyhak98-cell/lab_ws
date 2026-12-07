"""Prepare and calculate IK for a 45-degree TargetA in the open Isaac Sim scene."""
import json
from pathlib import Path
import runpy
import traceback

HERE = Path(__file__).resolve().parent
LAB = Path(__file__).resolve().parents[1] / "isaacpjt/specimen_lab"
REPORT = HERE / "inspection_diagonal_result.txt"


def prepare_in_isaac():
    import omni.timeline
    import omni.usd
    from pxr import Gf, Usd, UsdGeom

    if omni.timeline.get_timeline_interface().is_playing():
        raise RuntimeError("Stop the hospital scene before preparing the test rack.")
    stage = omni.usd.get_context().get_stage()
    if stage is None:
        raise RuntimeError("Open the original hospital scene.")
    root = stage.GetPrimAtPath("/Hospital/SpecimenRacks/TargetA")
    rack = root.GetChild("Rack") if root.IsValid() else None
    if not rack or not rack.IsValid():
        raise RuntimeError("TargetA rack is missing.")
    rotation = root.GetAttribute("xformOp:rotateZ")
    translation = root.GetAttribute("xformOp:translate")
    if not rotation or not translation or abs(rotation.Get() - 90.0) > 0.01:
        raise RuntimeError("Use the original 90-degree hospital scene.")

    def center():
        bounds = UsdGeom.BBoxCache(
            Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render]
        ).ComputeWorldBound(rack).ComputeAlignedRange()
        return bounds.GetMidpoint()

    before = center()
    runpy.run_path(str(HERE / "configure_pickup_full_red.py"))
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        rotation.Set(45.0)
        delta = before - center()
        parent = UsdGeom.XformCache().GetLocalToWorldTransform(root.GetParent())
        translation.Set(translation.Get() + parent.GetInverse().TransformDir(Gf.Vec3d(delta[0], delta[1], 0)))
    print(f"DIAGONAL_READY: TargetA yaw=45 deg, XY={tuple(center())[:2]}")


def check_in_isaac(result_file="/tmp/pickup-diagonal-001.json"):
    result = {"state": "ERROR"}
    try:
        result.update(_check(result_file))
    except Exception:
        result["error"] = traceback.format_exc()
    REPORT.write_text(json.dumps(result, indent=2), encoding="utf-8")
    print(f"{result['state']}: {REPORT}")
    return result


def _check(result_file):
    import numpy as np
    import omni.usd
    from pxr import Gf, Usd, UsdGeom

    helper = runpy.run_path(str(HERE / "inspection_pickup_preview.py"))
    preview = helper["preview_in_isaac"](result_file)
    yaw = preview["rack_yaw_deg_mod_180"]
    if preview["color_state"] != "RED_ONLY" or abs(yaw - 45.0) > 3:
        raise RuntimeError(f"Expected red TargetA near 45 degrees, got {preview}")
    if preview["rack_xy_error_mm"] > 5:
        raise RuntimeError("Detected TargetA is more than 5 mm from the scene rack.")

    stage = omni.usd.get_context().get_stage()
    robot = stage.GetPrimAtPath(helper["ROBOT_PATH"])
    inverse = UsdGeom.XformCache().GetLocalToWorldTransform(robot).GetInverse()

    def local(point):
        return np.array(inverse.Transform(Gf.Vec3d(*point)))

    module = runpy.run_path(str(LAB / "test_specimen_table_ends.py"))
    model = Usd.Stage.Open(str(LAB / "M0609_2FG14_LTip.usd"))
    ik = module["get_ik"](model.GetDefaultPrim().GetCustomDataByKey("m0609Kinematics"))
    globals_for_solver = type(ik).solve.__globals__
    reference = globals_for_solver["ORIENTATION"].copy()
    axis = np.array(inverse.TransformDir(Gf.Vec3d(0, 0, 1)))
    axis /= np.linalg.norm(axis)
    yaw_delta = (yaw - 90.0 + 90.0) % 180.0 - 90.0
    park = local((1.62, 2.79, 0.96))
    x, y, _ = preview["pickup_world"]
    approach = local((x, y, 0.92))
    pickup = local((x, y, 0.8217))
    q = ik.solve(park, np.zeros(6), restarts=True)
    max_error = 0.0
    try:
        for fraction in np.linspace(0, 1, 26)[1:]:
            globals_for_solver["ORIENTATION"] = module["rotation"](
                axis, np.deg2rad(yaw_delta * fraction)
            ) @ reference
            q = ik.solve(park, q)
        previous = park
        for target in (approach, pickup):
            for fraction in np.linspace(0, 1, 26)[1:]:
                point = previous + fraction * (target - previous)
                q = ik.solve(point, q)
                max_error = max(max_error, 1000 * float(np.linalg.norm(ik.pose(q)[0] - point)))
            previous = target
        return {
            "state": "DIAGONAL_IK_PASS",
            "inspection_id": preview["inspection_id"],
            "detected_yaw_deg": yaw,
            "jaw_rotation_from_90_deg": yaw_delta,
            "rack_xy_error_mm": preview["rack_xy_error_mm"],
            "max_position_error_mm": max_error,
            "pickup_robot_base": pickup.tolist(),
        }
    finally:
        globals_for_solver["ORIENTATION"] = reference
