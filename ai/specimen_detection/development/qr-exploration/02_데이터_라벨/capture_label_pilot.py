"""Capture three gray-map rack poses using the existing Replicator helper."""
from pathlib import Path
import runpy

HERE = Path(__file__).resolve().parent
HELPER = (HERE.parents[1] / "객체탐지"
          / "01_컨베이어_기준데이터_수집/capture_conveyor_pilot.py")


async def capture_label_pilot():
    helper = runpy.run_path(str(HELPER))
    await helper["capture"](
        cases={"partial_mixed": helper["CASES"]["partial_mixed"]},
        angles=(0, 45, 90),
        output_root=HERE / "captures",
    )
    print(f"LABEL_PILOT_CAPTURE_DONE: {HERE / 'captures'}", flush=True)
