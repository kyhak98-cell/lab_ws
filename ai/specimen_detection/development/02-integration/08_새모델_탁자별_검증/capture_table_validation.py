"""Capture independent test frames on the two inspection tables."""
from pathlib import Path
import runpy

HERE = Path(__file__).resolve().parent
CASES = {
    "empty": {},
    "partial_blue": {"Tube_2_4": "blue"},
    "partial_mixed": {"Tube_1_2": "blue", "Tube_3_3": "red"},
    "full_red": {f"Tube_{row}_{col}": "red"
                 for row in range(1, 4) for col in range(1, 5)},
}
TABLES = {
    "CollectionTable": {"center": (2.58, 3.00, .750), "offset": (2.58, 3.28, .750)},
    "LabATable": {"center": (13.02, 4.50, .750), "offset": (13.02, 4.78, .750)},
}


async def capture_tables(output_root=HERE / "captures"):
    capture = runpy.run_path(str(HERE.parent / "01_컨베이어_기준데이터_수집/capture_conveyor_pilot.py"))["capture"]
    for name, positions in TABLES.items():
        await capture(positions=positions, cases=CASES, angles=(55, 90),
                      output_root=Path(output_root) / name,
                      camera_path=f"/Presentation/WorkCCTV/{name}",
                      expected_aperture=(16.5, 9.28125))
    print(f"TABLE_VALIDATION_DONE: {output_root}", flush=True)
