"""Run 45-degree parking, descent and closing without a pause between scripts."""
from pathlib import Path
import runpy

HERE = Path(__file__).resolve().parent


async def run_in_isaac(result_file="/tmp/pickup-diagonal-001.json"):
    init = runpy.run_path(str(HERE / "inspection_initialize_jaw_park.py"))
    motion = runpy.run_path(str(HERE / "inspection_diagonal_approach.py"))
    close = runpy.run_path(str(HERE / "inspection_diagonal_close.py"))
    park = init["initialize_in_isaac"]()
    if park["state"] != "PARK_READY":
        return park
    descent = await motion["run_diagonal"](result_file)
    if descent["state"] != "DIAGONAL_DESCENT_PASS":
        return descent
    return await close["close_in_isaac"](result_file)
