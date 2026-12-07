"""Capture new positions for the three required operating angles."""
from pathlib import Path
import runpy

HERE = Path(__file__).resolve().parent
ANGLES = (0, 45, 90)
CAMERAS = {
    "ConveyorPickup": ((1.60, 2.89, .750), (14.0, 7.875)),
    "CollectionTable": ((2.58, 2.89, .750), (16.5, 9.28125)),
    "LabATable": ((13.02, 4.39, .750), (16.5, 9.28125)),
}
CASES = {
    "empty": {},
    "partial_blue": {"Tube_2_1": "blue", "Tube_3_4": "blue"},
    "mixed": {"Tube_1_4": "red", "Tube_3_2": "blue"},
    "full_red": {f"Tube_{r}_{c}": "red" for r in range(1, 4) for c in range(1, 5)},
}


async def capture_three():
    module = runpy.run_path(str(HERE.parent / "01_컨베이어_기준데이터_수집/capture_conveyor_pilot.py"))
    for camera, (center, aperture) in CAMERAS.items():
        await module["capture"](
            positions={"unseen": center}, cases=CASES, angles=ANGLES,
            output_root=HERE / "captures" / camera,
            camera_path=f"/Presentation/WorkCCTV/{camera}", expected_aperture=aperture,
        )
    print(f"THREE_ANGLES_DONE: {HERE / 'captures'}", flush=True)
