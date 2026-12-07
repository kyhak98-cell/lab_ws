"""Capture 360-degree rack views on the existing gray-table CCTV scene."""
from datetime import datetime
from pathlib import Path
import runpy

HERE = Path(__file__).resolve().parent
TRAIN_ANGLES = tuple(range(0, 360, 15))
VAL_ANGLES = tuple(angle + 7.5 for angle in TRAIN_ANGLES)


async def capture_all_angles():
    batches = HERE / "captures" / datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    previous = HERE.parent
    pilot = runpy.run_path(str(previous / "01_컨베이어_기준데이터_수집/capture_conveyor_pilot.py"))
    training = runpy.run_path(str(previous / "11_운영각도_새모델_학습데이터/capture_operating_angles.py"))
    validation = runpy.run_path(str(previous / "15_운영각도_최종검증/capture_three_angles.py"))
    for camera, (x, y, aperture) in training["CAMERAS"].items():
        for split, positions, angles, cases in (
            ("train", {"near": (x, y - .18, .750), "far": (x, y + .18, .750)},
             TRAIN_ANGLES, training["CASES"]),
            ("val", {"unseen": validation["CAMERAS"][camera][0]}, VAL_ANGLES,
             {**validation["CASES"], "full_blue": training["CASES"]["full_blue"]}),
        ):
            await pilot["capture"](
                positions=positions, cases=cases, angles=angles,
                output_root=batches / split / camera,
                camera_path=f"/Presentation/WorkCCTV/{camera}", expected_aperture=aperture,
            )
    (batches / "COMPLETE").touch()
    print(f"ALL_ANGLES_DONE: {batches}", flush=True)
