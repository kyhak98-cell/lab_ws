"""Prepare TargetA and run the full 45-degree transport using a relayed ROS 2 goal."""
import json
from pathlib import Path
import runpy

HERE = Path(__file__).resolve().parent
EXISTING = HERE.parents[1]
DEFAULT_GOAL = Path("/tmp/diagonal_transfer_goal.json")


def prepare():
    import omni.usd
    stage = omni.usd.get_context().get_stage()
    rack = stage.GetPrimAtPath("/Hospital/SpecimenRacks/TargetA") if stage else None
    if not rack or not rack.IsValid():
        raise RuntimeError("Open the original hospital scene.")
    yaw = rack.GetAttribute("xformOp:rotateZ").Get()
    if yaw is not None and abs(yaw - 90) < .01:
        runpy.run_path(str(EXISTING / "inspection_diagonal_check.py"))["prepare_in_isaac"]()
    runpy.run_path(str(EXISTING / "inspection_diagonal_offset_retry.py"))["prepare"]()


async def run(goal_file=DEFAULT_GOAL):
    goal_file = Path(goal_file)
    data = json.loads(goal_file.read_text(encoding="utf-8"))
    print(f"ISAAC_GOAL_LOADED {data['inspection_id']} {data['candidates']}", flush=True)
    offset = runpy.run_path(str(EXISTING / "inspection_diagonal_offset_retry.py"))
    seat = await offset["run"](str(goal_file))
    if seat["state"] != "DIAGONAL_SEAT_PASS":
        return seat
    transport = runpy.run_path(str(HERE / "transport_from_temp_goal.py"))
    return await transport["transport_in_isaac"](str(goal_file))
