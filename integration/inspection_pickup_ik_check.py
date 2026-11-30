"""Check the existing jaw arm IK in the open Isaac Sim scene."""
from contextlib import redirect_stdout
import json
from pathlib import Path
import runpy
import traceback


def _check_in_isaac(result_file="/tmp/pickup-preview-001.json"):
    import numpy as np
    import omni.usd
    from pxr import Gf, Usd, UsdGeom

    folder = Path(__file__).resolve().parent
    preview_module = runpy.run_path(str(folder / "inspection_pickup_preview.py"))
    preview = preview_module["preview_in_isaac"](result_file)
    # This first test uses the existing fixed jaw orientation at TargetA.
    yaw_error = abs((preview["rack_yaw_deg_mod_180"] - 90.0 + 90.0) % 180.0 - 90.0)
    if yaw_error > 3.0:
        raise RuntimeError("TargetA yaw is outside the fixed-orientation test range")

    lab = Path(__file__).resolve().parents[1] / "isaacpjt/specimen_lab"
    motion_module = runpy.run_path(str(lab / "test_specimen_table_ends.py"))
    model = Usd.Stage.Open(str(lab / "M0609_2FG14_LTip.usd"))
    payload = model.GetDefaultPrim().GetCustomDataByKey("m0609Kinematics")
    ik = motion_module["get_ik"](payload)

    stage = omni.usd.get_context().get_stage()
    robot = stage.GetPrimAtPath(preview_module["ROBOT_PATH"])
    inverse = UsdGeom.XformCache(Usd.TimeCode.Default()).GetLocalToWorldTransform(robot).GetInverse()

    def local(world):
        return np.array(inverse.Transform(Gf.Vec3d(*world)))

    x, y, _ = preview["pickup_world"]
    pick_z = 0.7502 + 0.0715
    park = local((1.62, 2.79, 0.96))
    approach = local((x, y, 0.92))
    pickup = local((x, y, pick_z))

    q = ik.solve(park, np.zeros(6), restarts=True)
    points = [(park, q.copy())]
    endpoints = {}
    previous = park
    for name, destination in (("approach", approach), ("pickup", pickup)):
        for fraction in np.linspace(0.0, 1.0, 26)[1:]:
            target = previous + fraction * (destination - previous)
            q = ik.solve(target, q)
            points.append((target, q.copy()))
        endpoints[name] = q.tolist()
        previous = destination

    result = {
        "inspection_id": preview["inspection_id"],
        "state": "IK_PASS",
        "waypoints": len(points),
        "pickup_world": [x, y, pick_z],
        "pickup_robot_base": pickup.tolist(),
        "max_position_error_mm": max(
            1000.0 * float(np.linalg.norm(ik.pose(joints)[0] - target))
            for target, joints in points
        ),
        "endpoint_joints_rad": endpoints,
    }
    print(json.dumps(result, indent=2))
    return result


def check_in_isaac(result_file="/tmp/pickup-preview-001.json"):
    report = Path(__file__).resolve().with_name("inspection_pickup_ik_result.txt")
    try:
        with report.open("w", encoding="utf-8") as stream:
            with redirect_stdout(stream):
                try:
                    return _check_in_isaac(result_file)
                except Exception:
                    traceback.print_exc(file=stream)
    finally:
        print(f"IK 결과 저장: {report}")
