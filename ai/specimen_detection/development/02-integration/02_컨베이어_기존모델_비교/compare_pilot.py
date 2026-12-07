"""Compare existing YOLO weights against the conveyor pilot capture."""
import argparse
from collections import Counter
import json
from pathlib import Path
import sys

import cv2
from ultralytics import YOLO

project = Path.home() / "specimen_ai_ws/ai/specimen_detection"
sys.path.insert(0, str(project / "scripts"))
import demo_slot_inspection as demo
import estimate_rack_yaw as yaw_module


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("capture", type=Path)
    parser.add_argument("--output", type=Path)
    parser.add_argument("--tube-weight", type=Path, default=project / "weights/tube_best.pt")
    parser.add_argument("--rack-weight", type=Path, default=project / "weights/rack_best.pt")
    args = parser.parse_args()
    output = args.output or Path(__file__).resolve().parent / "results" / args.capture.name
    output.mkdir(parents=True, exist_ok=True)
    rack_model = YOLO(str(args.rack_weight))
    tube_model = YOLO(str(args.tube_weight))
    report = []
    for label in sorted(args.capture.glob("*.json")):
        truth = json.loads(label.read_text())
        width, height = truth["resolution"]
        span_u, span_v = (value / 10 for value in truth["aperture"])
        x, y, _, _ = truth["camera_world_transform"][3]
        yaw_module.M_PER_PIXEL_U = span_u / width
        yaw_module.M_PER_PIXEL_V = span_v / height
        yaw_module.EXPECTED_LONG_PX = yaw_module.RACK_LENGTH / yaw_module.M_PER_PIXEL_U
        yaw_module.EXPECTED_SHORT_PX = yaw_module.RACK_WIDTH / yaw_module.M_PER_PIXEL_U

        def world(u, v, w, h):
            return {"x": x - (v - h / 2) * span_v / h,
                    "y": y - (u - w / 2) * span_u / w,
                    "z": truth["rack_base_z_m"]}

        demo.pixel_to_world = world
        image = cv2.imread(str(args.capture / truth["image"]))
        preview, result = demo.inspect_image(image, rack_model, tube_model, "cpu")
        cv2.imwrite(str(output / f"{label.stem}_overlay.png"), preview)
        report.append({"image": truth["image"], "expected_counts": dict(Counter(
            truth["slots_by_asset_name"].values())), "expected_yaw": truth["yaw_deg"], **result})
    (output / "comparison.json").write_text(json.dumps(report, indent=2))
    print(output)


if __name__ == "__main__":
    main()
