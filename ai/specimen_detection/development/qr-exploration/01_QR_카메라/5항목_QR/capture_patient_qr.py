"""Capture the synthetic five-field QR labels on the existing black-belt scene."""
import json
from pathlib import Path
import runpy

HERE = Path(__file__).resolve().parent


async def capture_patient_qr(korean=False, retest=False, close_4k=False):
    filename = "qr_truth_korean.json" if korean else "qr_truth_compact.json"
    textures = "QR_텍스처_한글" if korean else "QR_텍스처_압축형"
    truth = json.loads((HERE / filename).read_text())
    slots = {slot: Path(item["texture"]).stem for slot, item in truth.items()}
    pilot = runpy.run_path(str(HERE.parent / "capture_qr_pilot.py"))
    options = {"slots": slots, "texture_dir": HERE / textures}
    if close_4k:
        if not retest:
            raise ValueError("The 4K capture must use the retest placements.")
        options["close_resolution"] = (3840, 2160)
    if retest:
        if not korean:
            raise ValueError("The new-position trial requires Korean QR labels.")
        for key, center in (("position_1", (1.608, 3.025, .750)),
                            ("position_2", (1.592, 2.975, .750))):
            print(f"KOREAN_QR_RETEST {key}: {center}", flush=True)
            folder = "captures_korean_retest_4k" if close_4k else "captures_korean_retest"
            await pilot["capture_qr_pilot"](**options, center=center,
                                           capture_root=HERE / folder / key)
        print("KOREAN_QR_RETEST_DONE", flush=True)
    else:
        root = HERE / ("captures_korean" if korean else "captures")
        await pilot["capture_qr_pilot"](**options, capture_root=root)
