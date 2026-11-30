"""Run diagonal seating with a 10 mm shift along the rack's negative long axis."""
from pathlib import Path
import runpy

HERE = Path(__file__).resolve().parent


def prepare():
    runpy.run_path(str(HERE / "inspection_diagonal_seat_retry.py"))["prepare"]()


async def run(result_file="/tmp/pickup-diagonal-001.json"):
    import math
    import omni.usd
    from pxr import Gf, UsdGeom

    stage = omni.usd.get_context().get_stage()
    if stage is None:
        raise RuntimeError("Open the prepared 45-degree scene.")
    rack = stage.GetPrimAtPath("/Hospital/SpecimenRacks/TargetA/Rack")
    if not rack.IsValid():
        raise RuntimeError("TargetA rack missing.")
    world = UsdGeom.XformCache().GetLocalToWorldTransform(rack)
    direction = world.TransformDir(Gf.Vec3d(1, 0, 0))
    norm = math.hypot(direction[0], direction[1])
    if norm < 1e-9:
        raise RuntimeError("Cannot resolve TargetA long axis in the XY plane.")
    offset = (-0.010 * direction[0] / norm, -0.010 * direction[1] / norm)
    print(f"DIAGONAL_OFFSET: world XY ({offset[0]:.6f}, {offset[1]:.6f}) m")
    park = runpy.run_path(str(HERE / "inspection_initialize_jaw_park.py"))
    descent = runpy.run_path(str(HERE / "inspection_diagonal_approach.py"))
    close = runpy.run_path(str(HERE / "inspection_diagonal_close.py"))
    seat = runpy.run_path(str(HERE / "inspection_diagonal_seat.py"))

    result = park["initialize_in_isaac"]()
    if result["state"] != "PARK_READY":
        return result
    result = await descent["run_diagonal"](result_file, pickup_xy_offset=offset)
    if result["state"] != "DIAGONAL_DESCENT_PASS":
        return result
    result = await close["close_in_isaac"](result_file, pickup_xy_offset=offset)
    if result["state"] != "DIAGONAL_CLOSE_PASS":
        return result
    return await seat["seat_in_isaac"](result_file, pickup_xy_offset=offset, check_extended_lift=True)
