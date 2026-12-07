"""Capture the same six cases at three points on the straight conveyor lane."""
from pathlib import Path
import runpy

HERE = Path(__file__).resolve().parent


async def capture_positions():
    pilot = runpy.run_path(str(HERE.parent / "01_컨베이어_기준데이터_수집/capture_conveyor_pilot.py"))
    await pilot["capture"](
        positions={"y265": (1.60, 2.65, 0.750),
                   "y300": (1.60, 3.00, 0.750),
                   "y335": (1.60, 3.35, 0.750)},
        output_root=HERE / "captures",
    )
