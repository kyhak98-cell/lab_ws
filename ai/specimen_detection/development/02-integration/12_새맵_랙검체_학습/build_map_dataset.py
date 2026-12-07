"""Project known USD rack and cap geometry into images and produce YOLO datasets."""
from itertools import product
import json
import math
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
SOURCES = {
    "train": ("11_운영각도_새모델_학습데이터",),
    "val": ("03_컨베이어_위치별_검증", "10_회색탁자_검출_재검증"),
}
COLORS = {"red": 0, "blue": 1}


def normalized_box(box, width, height):
    x1, y1, x2, y2 = box
    if not (0 <= x1 < x2 <= width and 0 <= y1 < y2 <= height):
        raise ValueError(f"Box {box} outside image ({width}, {height})")
    return ((x1+x2)/(2*width), (y1+y2)/(2*height), (x2-x1)/width, (y2-y1)/height)


def box_line(class_id, box, width, height):
    return str(class_id) + " " + " ".join(f"{x:.8f}" for x in normalized_box(box, width, height))


def compile_frame(meta_path):
    meta = json.loads(meta_path.read_text())
    image_path = meta_path.parent / meta["image"]
    image = cv2.imread(str(image_path))
    w, h = meta["resolution"]
    if image is None or image.shape[:2] != (h, w):
        raise ValueError(f"Invalid source image: {image_path}")
    camera = np.asarray(meta["camera_world_transform"])
    if not np.allclose(camera[:3, 2], [0, 0, 1], atol=1e-6):
        raise ValueError("Expected overhead camera")
    transform = np.asarray(meta["rack_world_transform"]) @ np.linalg.inv(camera)
    sx, sy = 10*w/meta["aperture"][0], 10*h/meta["aperture"][1]

    def pixel(x, y, z):
        u, v, _, _ = np.array([x, y, z, 1]) @ transform
        return w/2 + sx*u, h/2 - sy*v

    corners = np.array([pixel(x, y, z) for x, y, z in product(
        (0.0, .12), (0.0, .08), (0.0, .078)
    )])
    rack_box = [*corners.min(axis=0), *corners.max(axis=0)]
    full_overlay = image.copy()
    a, b, c, d = rack_box
    cv2.rectangle(full_overlay, (round(a), round(b)), (round(c), round(d)), (0, 255, 0), 2)
    x1, y1, x2, y2 = max(0, math.floor(a)-8), max(0, math.floor(b)-8), min(w, math.ceil(c)+8), min(h, math.ceil(d)+8)
    crop = image[y1:y2, x1:x2]
    overlay = crop.copy()
    cw, ch = x2-x1, y2-y1
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    tube_labels = []
    for slot, color in meta["slots_by_asset_name"].items():
        if color == "empty":
            continue
        _, row, col = slot.split("_")
        u, v = pixel(.0225+(int(col)-1)*.025, .015+(int(row)-1)*.025, .079)
        hue, sat, brightness = hsv[round(v), round(u)]
        expected = (hue <= 12 or hue >= 165) if color == "red" else 95 <= hue <= 135
        if not (expected and sat >= 85 and brightness >= 60):
            raise ValueError(f"Projected cap color disagrees with image: {image_path} {slot}")
        u, v = u-x1, v-y1
        rx, ry = sx*.008, sy*.008
        box = [u-rx, v-ry, u+rx, v+ry]
        tube_labels.append(box_line(COLORS[color], box, cw, ch))
        cv2.rectangle(overlay, (round(box[0]), round(box[1])),
                      (round(box[2]), round(box[3])),
                      (0, 0, 255) if color == "red" else (255, 0, 0), 1)
    return (image, [box_line(0, rack_box, w, h)], full_overlay), (crop, tube_labels, overlay)


def build_dataset(destination, sources):
    summary = {}
    for split, groups in sources.items():
        counts = {"images": 0, "tube_boxes": 0, "empty_crops": 0}
        for index, group in enumerate(groups):
            meta_paths = sorted(group.rglob("*.json"))
            if not meta_paths:
                raise RuntimeError(f"No capture labels: {group}")
            for meta_path in meta_paths:
                for kind, (pixels, labels, preview) in zip(("rack", "tube"), compile_frame(meta_path)):
                    folder = destination / "datasets" / kind
                    stem = f"{index}_{meta_path.parent.name}_{meta_path.stem}"
                    for sub in ("images", "labels", "previews"):
                        (folder / sub / split).mkdir(parents=True, exist_ok=True)
                    for sub, bitmap in (("images", pixels), ("previews", preview)):
                        if not cv2.imwrite(str(folder / sub / split / f"{stem}.png"), bitmap):
                            raise OSError(f"Cannot save {stem}")
                    (folder / "labels" / split / f"{stem}.txt").write_text(
                        "\n".join(labels) + ("\n" if labels else ""), encoding="utf-8")
                    if kind == "tube":
                        counts["tube_boxes"] += len(labels)
                        counts["empty_crops"] += not labels
                counts["images"] += 1
        summary[split] = counts
    for kind, names in (("rack", "  0: rack"), ("tube", "  0: red\n  1: blue")):
        folder = destination / "datasets" / kind
        (folder / "data.yaml").write_text(f"path: {json.dumps(str(folder), ensure_ascii=False)}\n"
                                          f"train: images/train\nval: images/val\nnames:\n{names}\n")
    (destination / "dataset_summary.json").write_text(json.dumps(summary, indent=2))
    print(summary)


if __name__ == "__main__":
    build_dataset(HERE, {
        split: [ROOT / group / "captures" for group in groups]
        for split, groups in SOURCES.items()
    })
