"""Write AABB and OBB YOLO datasets sharing the same black-belt RGB frames."""
import argparse
import json
from pathlib import Path
import runpy
import shutil

import cv2

HERE = Path(__file__).resolve().parent
EXPECTED = {"train": 432, "val": 144, "test": 144}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("capture", type=Path, nargs="?")
    args = parser.parse_args()
    capture = args.capture
    if capture is None:
        complete = sorted((HERE / "black_belt_captures").glob("*/capture_manifest.json"))
        if not complete:
            parser.error("No completed black-belt capture.")
        capture = complete[-1].parent
    manifest = json.loads((capture / "capture_manifest.json").read_text())
    truth_path = capture / "patient_qr_truth.json"
    qr_slots = json.loads(truth_path.read_text()).keys()
    output = HERE / "black_belt_datasets" / capture.name
    labels = runpy.run_path(str(HERE / "build_label_pilot.py"))["labels"]
    selected = {}

    for split, expected in EXPECTED.items():
        sources = []
        for relative in manifest[split]:
            meta = json.loads((capture / relative).read_text())
            occupied = {slot for slot, state in meta["slots_by_asset_name"].items()
                        if state != "empty"}
            if occupied <= qr_slots:
                sources.append(relative)
        selected[split] = sources
        if len(sources) != expected or len(set(sources)) != expected:
            raise ValueError(f"{split}: expected {expected} distinct frames")
        for name in ("aabb", "obb"):
            for folder in ("images", "labels"):
                (output / name / folder / split).mkdir(parents=True, exist_ok=True)
        for relative in sources:
            path = capture / relative
            meta = json.loads(path.read_text())
            rgb = path.parent / meta["image"]
            image = cv2.imread(str(rgb))
            if image is None or image.shape[:2][::-1] != tuple(meta["resolution"]):
                raise ValueError(f"Missing or invalid RGB: {rgb}")
            _, aabb, obb = labels(meta)
            for kind, values in (("aabb", aabb), ("obb", obb)):
                folder = output / kind
                shutil.copyfile(rgb, folder / "images" / split / rgb.name)
                (folder / "labels" / split / f"{rgb.stem}.txt").write_text(
                    "0 " + " ".join(f"{value:.8f}" for value in values) + "\n")
    for kind in ("aabb", "obb"):
        folder = output / kind
        (folder / "data.yaml").write_text(
            f"path: {json.dumps(str(folder), ensure_ascii=False)}\n"
            "train: images/train\nval: images/val\ntest: images/test\nnames:\n  0: rack\n")
    (output / "capture_manifest.json").write_text(json.dumps(selected, indent=2))
    shutil.copyfile(truth_path, output / truth_path.name)
    print(f"BLACK_BELT_LABELS_DONE: {output}")


if __name__ == "__main__":
    main()
