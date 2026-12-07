"""Capture 36 conveyor frames for future empty-slot and tube training."""
from pathlib import Path
import runpy

HERE = Path(__file__).resolve().parent
POSITIONS = {
    "y272": (1.60, 2.72, .750),
    "y307": (1.60, 3.07, .750),
    "y329": (1.60, 3.29, .750),
}
CASES = {
    "empty": {},
    "red_single": {"Tube_3_4": "red"},
    "blue_single": {"Tube_1_3": "blue"},
    "partial_mixed": {"Tube_1_4": "red", "Tube_2_2": "blue", "Tube_3_1": "blue"},
}


async def capture_training():
    module = runpy.run_path(str(HERE.parent / "01_컨베이어_기준데이터_수집/capture_conveyor_pilot.py"))
    await module["capture"](positions=POSITIONS, output_root=HERE / "captures",
                            cases=CASES, angles=(45, 55, 90))
