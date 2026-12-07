"""First training batch for nominal 0, 45 and 90 degree rack poses."""
from pathlib import Path
import runpy

HERE = Path(__file__).resolve().parent
SLOTS = [f"Tube_{row}_{col}" for row in range(1, 4) for col in range(1, 5)]
CASES = {
    "empty": {},
    "partial_red": {"Tube_1_1": "red", "Tube_3_3": "red"},
    "partial_blue": {"Tube_1_4": "blue", "Tube_2_2": "blue"},
    "mixed": {"Tube_1_3": "red", "Tube_2_4": "blue", "Tube_3_2": "red"},
    "full_red": dict.fromkeys(SLOTS, "red"),
    "full_blue": dict.fromkeys(SLOTS, "blue"),
}
CAMERAS = {
    "ConveyorPickup": (1.60, 3.00, (14.0, 7.875)),
    "CollectionTable": (2.58, 3.00, (16.5, 9.28125)),
    "LabATable": (13.02, 4.50, (16.5, 9.28125)),
}


async def capture_nominal():
    helper = runpy.run_path(str(HERE.parent / "01_컨베이어_기준데이터_수집/capture_conveyor_pilot.py"))
    for camera, (x, y, aperture) in CAMERAS.items():
        await helper["capture"](
            positions={"minus18": (x, y - .18, .750), "plus18": (x, y + .18, .750)},
            cases=CASES,
            angles=(0, 45, 90),
            output_root=HERE / "captures" / camera,
            camera_path=f"/Presentation/WorkCCTV/{camera}",
            expected_aperture=aperture,
        )
    print(f"OPERATING_ANGLES_DONE: {HERE / 'captures'}", flush=True)
