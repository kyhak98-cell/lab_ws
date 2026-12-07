"""Capture a live ROS 2 result and preview pickup coordinates in Isaac Sim."""
import argparse
import json
import math
from pathlib import Path
import time

RESULT_FILE = Path("/tmp/specimen_pickup_preview.json")
RACK_PATH = "/Hospital/SpecimenRacks/TargetA/Rack"
ROBOT_PATH = "/Hospital/Furniture/Collection/StandLower/ArmMount/M0609_2FG14"


def capture(inspection_id, output):
    import rclpy
    from specimen_interfaces.msg import SpecimenResult

    if output.exists():
        raise FileExistsError(f"Choose a new output path: {output}")
    rclpy.init(args=[])
    node = rclpy.create_node("inspection_pickup_preview")
    candidates = []

    def receive(msg):
        if (msg.inspection_id != inspection_id or msg.header.frame_id != "world"
                or msg.result != "OK" or not msg.pose_valid or not msg.yaw_valid):
            return
        p = msg.rack_pose.position
        if not all(math.isfinite(value) for value in (p.x, p.y, p.z, msg.yaw_deg)):
            return
        candidates.append({
            "rack_id": msg.rack_id, "world_position": [p.x, p.y, p.z],
            "yaw_deg": msg.yaw_deg, "color_state": msg.color_state,
        })

    try:
        subscription = node.create_subscription(SpecimenResult, "/inspection/result", receive, 10)
        print(f"Ready. Waiting for inspection_id={inspection_id}", flush=True)
        deadline = time.monotonic() + 45
        while not candidates and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        if not candidates:
            raise TimeoutError("No matching OK result with valid pose within 45 seconds")
        # Collect other rack results from the same inspection before matching TargetA.
        deadline = time.monotonic() + 1
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        with output.open("x", encoding="utf-8") as stream:
            json.dump({"inspection_id": inspection_id, "candidates": candidates}, stream, indent=2)
        print(f"Saved {len(candidates)} candidate(s) to {output}", flush=True)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def preview_in_isaac(result_file=RESULT_FILE):
    import omni.usd
    from pxr import Gf, Usd, UsdGeom

    stage = omni.usd.get_context().get_stage()
    if stage is None:
        raise RuntimeError("Open the hospital scene first")
    rack, robot = (stage.GetPrimAtPath(path) for path in (RACK_PATH, ROBOT_PATH))
    if not rack.IsValid() or not robot.IsValid():
        raise RuntimeError(f"Missing pickup rack or gripper arm: {RACK_PATH}, {ROBOT_PATH}")

    data = json.loads(Path(result_file).read_text(encoding="utf-8"))
    time_code = Usd.TimeCode.Default()
    bounds = UsdGeom.BBoxCache(
        time_code, [UsdGeom.Tokens.default_, UsdGeom.Tokens.render]
    ).ComputeWorldBound(rack).ComputeAlignedRange()
    center = bounds.GetMidpoint()
    matches = [
        (math.hypot(item["world_position"][0] - center[0],
                    item["world_position"][1] - center[1]), item)
        for item in data["candidates"]
    ]
    nearby = [(error, item) for error, item in matches if error <= 0.02]
    if len(nearby) != 1:
        raise RuntimeError(f"Expected exactly one OK candidate within 20 mm of TargetA, got {len(nearby)}")

    error, item = nearby[0]
    x, y, z = item["world_position"]
    world_to_base = UsdGeom.XformCache(time_code).GetLocalToWorldTransform(robot).GetInverse()
    # Preserve the existing jaw plan's clearance and its 71.5 mm offset.
    approach = Gf.Vec3d(x, y, 0.92)
    pickup = Gf.Vec3d(x, y, z + 0.0715)
    result = {
        "inspection_id": data["inspection_id"], "rack_id": item["rack_id"],
        "rack_xy_error_mm": round(error * 1000, 3),
        "rack_yaw_deg_mod_180": item["yaw_deg"],
        "color_state": item["color_state"],
        "approach_world": list(approach), "pickup_world": list(pickup),
        "approach_robot_base": list(world_to_base.Transform(approach)),
        "pickup_robot_base": list(world_to_base.Transform(pickup)),
    }
    print(json.dumps(result, indent=2))
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("inspection_id")
    parser.add_argument("output", type=Path, nargs="?", default=RESULT_FILE)
    args = parser.parse_args()
    capture(args.inspection_id, args.output)
