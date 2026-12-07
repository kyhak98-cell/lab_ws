"""Build and preview tube labels for the fixed overhead conveyor captures."""
import argparse
import json
import math
from pathlib import Path

import cv2
import numpy as np
from ultralytics import YOLO

WEIGHT = Path.home() / "specimen_ai_ws/ai/specimen_detection/weights/rack_best.pt"
COLORS = {"red": (0, 0, 255), "blue": (255, 0, 0)}
IDS = {"red": 0, "blue": 1}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("captures", type=Path)
    args = parser.parse_args()
    out = Path(__file__).resolve().parent / "dataset" / args.captures.name
    model = YOLO(str(WEIGHT))
    records = []
    for label in sorted(args.captures.glob("*.json")):
        truth = json.loads(label.read_text())
        image = cv2.imread(str(args.captures / truth["image"]))
        width, height = truth["resolution"]
        assert image.shape[:2] == (height, width)
        boxes = model.predict(image, imgsz=1280, conf=.5, device="cpu", verbose=False)[0].boxes
        if len(boxes) != 1:
            raise RuntimeError(f"{label.stem}: expected one rack, found {len(boxes)}")
        a, b, c, d = boxes.xyxy[0].tolist()
        x1, y1 = max(0, math.floor(a)-8), max(0, math.floor(b)-8)
        x2, y2 = min(width, math.ceil(c)+8), min(height, math.ceil(d)+8)
        crop = image[y1:y2, x1:x2]
        preview = crop.copy()
        cw, ch = x2-x1, y2-y1
        camera = np.array(truth["camera_world_transform"])
        rack = np.array(truth["rack_world_transform"])
        if not np.allclose(camera[:3, 2], [0, 0, 1], atol=1e-6):
            raise RuntimeError("Only an overhead camera is supported")
        sx, sy = 10*width/truth["aperture"][0], 10*height/truth["aperture"][1]
        inverse = np.linalg.inv(camera)
        labels = []
        for slot, color in truth["slots_by_asset_name"].items():
            if color == "empty":
                continue
            _, row, col = slot.split("_")
            point = np.array([.0225+(int(col)-1)*.025, .015+(int(row)-1)*.025, .079, 1])
            local = point @ rack @ inverse
            u, v = width/2 + sx*local[0]-x1, height/2 - sy*local[1]-y1
            rx, ry = .008*sx, .008*sy
            if not (rx <= u <= cw-rx and ry <= v <= ch-ry):
                raise RuntimeError(f"{label.stem}: cap {slot} outside crop")
            hsv = cv2.cvtColor(crop, cv2.COLOR_BGR2HSV)
            h, s, value = hsv[round(v), round(u)]
            expected_color = (h <= 12 or h >= 165) if color == "red" else 95 <= h <= 135
            if not (expected_color and s >= 85 and value >= 60):
                raise RuntimeError(f"{label.stem}: projected {color} cap {slot} misses image color")
            labels.append(f"{IDS[color]} {u/cw:.8f} {v/ch:.8f} {2*rx/cw:.8f} {2*ry/ch:.8f}")
            cv2.rectangle(preview, (round(u-rx), round(v-ry)), (round(u+rx), round(v+ry)), COLORS[color], 1)
        split = "val" if truth["position_name"] == "y329" else "train"
        for kind in ("images", "labels", "previews"):
            (out / kind / split).mkdir(parents=True, exist_ok=True)
        for kind, pixels in (("images", crop), ("previews", preview)):
            if not cv2.imwrite(str(out / kind / split / truth["image"]), pixels):
                raise OSError(f"Could not save {kind} for {label.stem}")
        (out / "labels" / split / f"{label.stem}.txt").write_text(
            "\n".join(labels) + ("\n" if labels else ""), encoding="utf-8")
        records.append({"image": truth["image"], "split": split, "boxes": len(labels)})
    (out / "summary.json").write_text(json.dumps(records, indent=2), encoding="utf-8")
    (out / "data.yaml").write_text(f"path: {json.dumps(str(out))}\ntrain: images/train\nval: images/val\nnames:\n  0: red\n  1: blue\n")
    print(out, len(records), sum(r["boxes"] for r in records), sum(not r["boxes"] for r in records))


if __name__ == "__main__":
    main()
