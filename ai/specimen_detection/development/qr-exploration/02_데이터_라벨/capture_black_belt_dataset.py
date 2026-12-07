"""Capture disjoint black-belt rack placements for the detector comparison."""
from datetime import datetime
import json
from pathlib import Path
import runpy

HERE = Path(__file__).resolve().parent
RACK_QR = HERE.parent / "01_QR_카메라/capture_qr_pilot.py"
PATIENT_QR = RACK_QR.parent / "5항목_QR"
POSITIONS = {
    "train": ((-.12, -.20), (-.12, .20), (0, -.12), (0, .12), (.12, -.20), (.12, .20)),
    "val": ((-.07, -.06), (.07, .06)),
    "test": ((-.09, .10), (.09, -.10)),
}
ANGLES = {
    "train": tuple(range(0, 360, 15)),
    "val": tuple(range(5, 360, 15)),
    "test": tuple(range(10, 360, 15)),
}


async def capture_black_belt_dataset():
    import omni.usd

    stage = omni.usd.get_context().get_stage()
    if stage is None or "lab_ws_social_random_researchers_v5_black_belt" not in stage.GetRootLayer().identifier:
        raise RuntimeError("Open the black-belt map before dataset capture.")
    qr = runpy.run_path(str(RACK_QR))
    helper = runpy.run_path(str(qr["HELPER"]))
    truth = json.loads((PATIENT_QR / "qr_truth_compact.json").read_text())
    slot_ids = {slot: Path(item["texture"]).stem for slot, item in truth.items()}
    slots = tuple(slot_ids)
    cases = {
        "empty": {},
        "single": {slots[0]: "red"},
        "partial": dict.fromkeys(slots, "red"),
    }
    out = HERE / "black_belt_captures" / datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    for split, offsets in POSITIONS.items():
        positions = {f"{split}{i}": (1.60 + dx, 3.00 + dy, .750)
                     for i, (dx, dy) in enumerate(offsets, start=1)}
        await helper["capture"](positions=positions, cases=cases, angles=ANGLES[split],
                                output_root=out / split, decorate=lambda scene, asset: qr["decorate"](
                                    scene, asset, slot_ids, PATIENT_QR / "QR_텍스처_압축형"))
    manifest = {split: sorted(str(path.relative_to(out))
                               for path in (out / split).rglob("*.json"))
                for split in POSITIONS}
    (out / "capture_manifest.json").write_text(json.dumps(manifest, indent=2))
    (out / "patient_qr_truth.json").write_text(json.dumps(truth, indent=2))
    print(f"BLACK_BELT_DATASET_DONE: {out}", flush=True)
