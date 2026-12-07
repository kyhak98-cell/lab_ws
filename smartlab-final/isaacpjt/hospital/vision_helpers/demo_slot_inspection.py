"""Run offline inspection for the fixed CollectionCCTV camera."""

import argparse
from collections import Counter
from datetime import datetime
import json
import math
from pathlib import Path
import time

import cv2
import numpy as np
from ultralytics import YOLO

from demo_inspection import (
    CROP_PADDING, PROJECT, RACK_CONF, RACK_WEIGHT, TEST_DIR,
    TUBE_CONF, TUBE_LOW_CONF, TUBE_WEIGHT, pixel_to_world,
)
from estimate_rack_yaw import IMAGE_HEIGHT, IMAGE_WIDTH, estimate_rack_yaw


STATE_IDS = {"EMPTY": 0, "RED": 1, "BLUE": 2, "UNKNOWN": 3}
RACK_IDS = {
    "EMPTY": 0, "FULL_SINGLE": 1, "PARTIAL_SINGLE": 2,
    "FULL_MIXED": 3, "PARTIAL_MIXED": 4, "UNKNOWN": 5,
}
DRAW_COLORS = {
    "RED": (0, 0, 255), "BLUE": (255, 100, 0),
    "EMPTY": (180, 180, 180), "UNKNOWN": (0, 220, 255),
}
CAPACITY = 12
MAX_SLOT_DISTANCE = 7
YY, XX = np.mgrid[-9:10, -9:10]
DISTANCE_SQ = XX**2 + YY**2
INNER = DISTANCE_SQ <= 16
OUTER = (DISTANCE_SQ >= 49) & (DISTANCE_SQ <= 81)


def slot_centers(estimate):
    angle = math.radians(estimate["yaw_deg"])
    long_axis = np.array([-math.sin(angle), -math.cos(angle)])
    short_axis = np.array([-math.cos(angle), math.sin(angle)])
    return np.array([
        estimate["center"]
        + long_axis * estimate["long_side_px"] * col / 9.6
        + short_axis * estimate["short_side_px"] * row / 3.2
        for row in (-1, 0, 1) for col in (-3, -1, 1, 3)
    ])


def inspect_pixels(hsv, center):
    u, v = np.rint(center).astype(int)
    height, width = hsv.shape[:2]
    if not (9 <= u < width - 9 and 9 <= v < height - 9):
        return "UNKNOWN"
    patch = hsv[v-9:v+10, u-9:u+10]
    hue, saturation, value = patch[INNER].T
    outer = patch[OUTER]
    colored = (saturation >= 85) & (value >= 60)
    red = np.mean(colored & ((hue <= 12) | (hue >= 165)))
    blue = np.mean(colored & (hue >= 95) & (hue <= 135))
    if red >= 0.60 and blue <= 0.10:
        return "RED"
    if blue >= 0.60 and red <= 0.10:
        return "BLUE"

    outer_value = np.median(outer[:, 2])
    if (red <= 0.08 and blue <= 0.08
            and np.mean(saturation <= 85) >= 0.80
            and np.mean(outer[:, 1] <= 85) >= 0.60
            and outer_value >= 150 and outer_value - np.median(value) >= 5):
        return "EMPTY"
    return "UNKNOWN"


def contains(bbox, u, v):
    x1, y1, x2, y2 = bbox
    return x1 <= u <= x2 and y1 <= v <= y2


def match_tubes(image, bounds, bbox, centers, model, device):
    x1, y1, x2, y2 = bbox
    height, width = image.shape[:2]
    left, top = max(0, x1 - CROP_PADDING), max(0, y1 - CROP_PADDING)
    right, bottom = min(width, x2 + CROP_PADDING), min(height, y2 + CROP_PADDING)
    crop = image[top:bottom, left:right]
    matches = [[] for _ in range(CAPACITY)]
    ambiguous = False
    boxes = model.predict(crop, imgsz=320, conf=TUBE_LOW_CONF,
                          device=device, verbose=False)[0].boxes
    for box in boxes:
        tx1, ty1, tx2, ty2 = box.xyxy[0].tolist()
        u, v = (tx1 + tx2) / 2 + left, (ty1 + ty2) / 2 + top
        if not contains(bbox, u, v):
            continue
        distances = np.linalg.norm(centers - (u, v), axis=1)
        index = int(np.argmin(distances))
        if distances[index] > MAX_SLOT_DISTANCE or sum(
            contains(other, u, v) for other in bounds
        ) != 1:
            ambiguous = True
            continue
        color = str(model.names[int(box.cls.item())]).upper()
        if box.conf.item() < TUBE_CONF or color not in ("RED", "BLUE"):
            color = "UNKNOWN"
        matches[index].append(color)
    return matches, ambiguous


def classify(states):
    counts = Counter(states.values())
    red, blue = counts["RED"], counts["BLUE"]
    empty, unknown = counts["EMPTY"], counts["UNKNOWN"]
    total = red + blue
    mixed = red > 0 and blue > 0
    if unknown:
        fill, rack_class = "UNKNOWN", "UNKNOWN"
    elif total == 0:
        fill, rack_class = "EMPTY", "EMPTY"
    else:
        fill = "FULL" if total == CAPACITY else "PARTIAL"
        rack_class = f"{fill}_{'MIXED' if mixed else 'SINGLE'}"

    color = "MIXED" if mixed else "UNKNOWN" if unknown else (
        "RED_ONLY" if red else "BLUE_ONLY" if blue else "NONE"
    )
    result = "NO" if mixed else "UNKNOWN" if unknown else "EMPTY" if not total else "OK"
    return {
        "rack_class": rack_class, "rack_class_id": RACK_IDS[rack_class],
        "fill_state": fill, "color_state": color, "result": result,
        "red_count": red, "blue_count": blue, "empty_count": empty,
        "unknown_count": unknown, "total_count": total, "capacity": CAPACITY,
        "fill_ratio": None if unknown else round(total / CAPACITY, 4),
        "fill_ratio_valid": unknown == 0,
        "is_full": False if empty else None if unknown else total == CAPACITY,
        "is_empty": False if total else None if unknown else True,
        "is_mixed": True if mixed else None if unknown else False,
        "slots": states, "slot_states": [STATE_IDS[state] for state in states.values()],
    }


def inspect_image(image, rack_model, tube_model, device):
    height, width = image.shape[:2]
    if (width, height) != (IMAGE_WIDTH, IMAGE_HEIGHT):
        raise ValueError(f"Expected CollectionCCTV {IMAGE_WIDTH}x{IMAGE_HEIGHT} image")
    start = time.perf_counter()
    preview = image.copy()
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    output = rack_model.predict(image, imgsz=1280, conf=RACK_CONF,
                                device=device, verbose=False)[0]
    bounds = []
    for box in output.boxes:
        x1, y1, x2, y2 = box.xyxy[0].tolist()
        bbox = (max(0, math.floor(x1)), max(0, math.floor(y1)),
                min(width, math.ceil(x2)), min(height, math.ceil(y2)))
        if bbox[0] < bbox[2] and bbox[1] < bbox[3]:
            bounds.append(bbox)
    bounds.sort()
    results = []
    for rack_id, bbox in enumerate(bounds, start=1):
        states = {f"{row}-{col}": "UNKNOWN" for row in range(1, 4) for col in range(1, 5)}
        details = []
        estimate = estimate_rack_yaw(image, bbox)
        ambiguous = False
        if estimate is not None:
            centers = slot_centers(estimate)
            matches, ambiguous = match_tubes(image, bounds, bbox, centers, tube_model, device)
            for slot_id, center, detections in zip(states, centers, matches):
                visual = inspect_pixels(hsv, center)
                state = "UNKNOWN"
                if not ambiguous:
                    if not detections and visual == "EMPTY":
                        state = "EMPTY"
                    elif visual in ("RED", "BLUE") and detections == [visual]:
                        state = visual
                states[slot_id] = state
                details.append({
                    "slot_id": slot_id, "pixel_center": np.round(center, 3).tolist(),
                    "state": state, "class_id": STATE_IDS[state],
                    "visual_state": visual, "yolo_states": detections,
                })
                u, v = np.rint(center).astype(int)
                color = DRAW_COLORS[state]
                cv2.circle(preview, (u, v), 7, color, 1)
                cv2.putText(preview, slot_id, (u-8, v+11),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.28, color, 1, cv2.LINE_AA)

        x1, y1, x2, y2 = bbox
        position = pixel_to_world((x1+x2)/2, (y1+y2)/2, width, height)
        yaw = estimate["yaw_deg"] if estimate is not None else None
        result = classify(states)
        result.update(
            rack_id=rack_id, bbox=list(bbox), world_position=position,
            pose_valid=position is not None and yaw is not None, yaw_valid=yaw is not None,
            yaw_deg=None if yaw is None else round(yaw, 4),
            yaw_rad=None if yaw is None else round(math.radians(yaw), 8),
            yaw_period_deg=180, slot_numbering="WORLD_YAW_MOD_180",
            slot_details=details, ambiguous_tube_match=ambiguous,
        )
        color = {**DRAW_COLORS, "OK": (0, 255, 80), "NO": (0, 0, 255)}[result["result"]]
        cv2.rectangle(preview, (x1, y1), (x2, y2), color, 2)
        cv2.putText(preview, f"R{rack_id} {result['rack_class']}", (x1, max(15, y1-8)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, color, 1, cv2.LINE_AA)
        results.append(result)

    return preview, {
        "camera_id": "camera_a", "frame_id": "world", "rack_count": len(results),
        "processing_ms": round((time.perf_counter() - start) * 1000, 3), "racks": results,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", type=Path, default=TEST_DIR)
    parser.add_argument("--device", default="0", help="Ultralytics inference device")
    parser.add_argument("--output", type=Path, default=(
        PROJECT / "runs/slot_inspection_demo" / datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    ))
    args = parser.parse_args()
    images = [args.source] if args.source.is_file() else sorted(args.source.glob("*.png"))
    if not images:
        parser.error(f"No input images in {args.source}")

    rack_model = YOLO(str(RACK_WEIGHT))
    tube_model = YOLO(str(TUBE_WEIGHT))
    args.output.mkdir(parents=True, exist_ok=True)
    frames, rack_classes, slot_classes, inspection = [], Counter(), Counter(), Counter()
    for path in images:
        image = cv2.imread(str(path))
        if image is None:
            raise RuntimeError(f"Cannot read {path}")
        preview, frame = inspect_image(image, rack_model, tube_model, args.device)
        frame["image"] = path.name
        frames.append(frame)
        for rack in frame["racks"]:
            rack_classes[rack["rack_class"]] += 1
            slot_classes.update(rack["slots"].values())
            inspection[rack["result"]] += 1
        if not cv2.imwrite(str(args.output / f"{path.stem}_result.png"), preview):
            raise RuntimeError(f"Cannot save preview for {path}")
        (args.output / f"{path.stem}_result.json").write_text(
            json.dumps(frame, indent=2), encoding="utf-8"
        )

    summary = {
        "images": len(frames), "total_racks": sum(rack_classes.values()),
        "total_slots": sum(slot_classes.values()), "rack_classes": dict(rack_classes),
        "slot_classes": dict(slot_classes), "inspection_results": dict(inspection),
    }
    (args.output / "summary.json").write_text(
        json.dumps({**summary, "results": frames}, indent=2), encoding="utf-8"
    )
    print(json.dumps(summary, indent=2))
    print(f"Output: {args.output}")


if __name__ == "__main__":
    main()
