"""Reset the diagonal seating test and run its stages in one coroutine."""
from pathlib import Path
import runpy

HERE = Path(__file__).resolve().parent


def prepare():
    import omni.timeline
    import omni.usd
    from pxr import Usd, UsdPhysics

    stage = omni.usd.get_context().get_stage()
    if stage is None or not omni.timeline.get_timeline_interface().is_stopped():
        raise RuntimeError("Press Stop in the 45-degree hospital test scene.")
    motion = runpy.run_path(str(HERE / "inspection_diagonal_approach.py"))
    motion["enable_test_physics"]()
    rack = stage.GetPrimAtPath("/Hospital/SpecimenRacks/TargetA/Rack")
    if not rack.IsValid() or not rack.HasAPI(UsdPhysics.RigidBodyAPI):
        raise RuntimeError("TargetA rack rigid body is missing.")
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        UsdPhysics.RigidBodyAPI(rack).CreateKinematicEnabledAttr(True)
    print("DIAGONAL_RETRY_READY")


async def run(result_file="/tmp/pickup-diagonal-001.json"):
    preparation = runpy.run_path(str(HERE / "inspection_diagonal_descent_and_close.py"))
    seat = runpy.run_path(str(HERE / "inspection_diagonal_seat.py"))
    result = await preparation["run_in_isaac"](result_file)
    if result["state"] != "DIAGONAL_CLOSE_PASS":
        return result
    return await seat["seat_in_isaac"](result_file)
