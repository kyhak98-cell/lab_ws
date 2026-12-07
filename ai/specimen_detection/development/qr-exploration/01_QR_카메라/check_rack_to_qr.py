"""Project a detected wide-camera rack pose into the paired close frame."""
import argparse
import json
import math
from pathlib import Path
import sys

import cv2
import numpy as np
from ultralytics import YOLO

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(Path.home() / "specimen_ai_ws/ai/specimen_detection/scripts"))
import estimate_rack_yaw as yaw


def load_frame(batch, view, angle):
    path, = (batch / view).glob(f"*/*_yaw{angle}.json")
    meta = json.loads(path.read_text())
    image = cv2.imread(str(path.parent / meta["image"]))
    if image is None:
        raise ValueError(f"Missing RGB frame for {path}")
    dimensions = np.array(meta["resolution"])
    scale = dimensions / (np.array(meta["aperture"]) / 10)
    return image, np.array(meta["camera_world_transform"]), dimensions / 2, scale


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("batch", type=Path, nargs="?")
    parser.add_argument("--angle", type=int, choices=(0, 45, 90), default=45)
    parser.add_argument("--weights", type=Path)
    parser.add_argument("--imgsz", type=int, choices=(640, 960, 1280), default=1280)
    parser.add_argument("--output-tag", default="rack_to_qr")
    args = parser.parse_args()
    batch = args.batch or sorted((HERE / "captures").glob("*/pilot_truth.json"))[-1].parent
    weights = args.weights
    if weights is None:
        weights, = HERE.parents[1].glob("객체탐지/21*/experiments/*/weights/rack_all_angles.pt")
    wide, wide_camera, wide_center, wide_scale = load_frame(batch, "wide", args.angle)
    close, close_camera, close_center, close_scale = load_frame(batch, "close", args.angle)
    yaw.M_PER_PIXEL_U, yaw.M_PER_PIXEL_V = 1 / wide_scale
    yaw.EXPECTED_LONG_PX = yaw.RACK_LENGTH * wide_scale[0]
    yaw.EXPECTED_SHORT_PX = yaw.RACK_WIDTH * wide_scale[1]
    boxes = YOLO(str(weights)).predict(wide, device="cpu", imgsz=args.imgsz, conf=.5,
                                       rect=False, verbose=False)[0].boxes
    if len(boxes) != 1:
        raise RuntimeError(f"Expected one wide-view rack, got {len(boxes)}")
    estimate = yaw.estimate_rack_yaw(wide, [int(v) for v in boxes.xyxy[0].tolist()])
    if estimate is None:
        raise RuntimeError("Could not estimate wide-view rack yaw")
    u, v = (estimate["center"] - wide_center) / wide_scale
    world = np.array([u, -v, 0, 1]) @ wide_camera
    angle = math.radians(estimate["yaw_deg"])
    rotation = np.array([[math.cos(angle), math.sin(angle)], [-math.sin(angle), math.cos(angle)]])
    inverse = np.linalg.inv(close_camera)
    gray = cv2.cvtColor(close, cv2.COLOR_BGR2GRAY)
    detector = cv2.QRCodeDetector()
    decoded = {}
    methods = {}
    overlay = close.copy()
    for row in range(1, 4):
        for col in range(1, 5):
            x = .0225 + (col - 1) * .025 - .060
            y = .015 + (row - 1) * .025 - .040
            slot = f"{row}-{col}"
            for half, size in ((.006, 232), (.007, 232), (.009, 232),
                               (.0055, 174), (.006, 348), (.007, 348)):
                local = np.array([[x-half,y+half], [x+half,y+half], [x+half,y-half], [x-half,y-half]])
                xy = local @ rotation + world[:2]
                camera = np.c_[xy, np.full(4, .83315), np.ones(4)] @ inverse
                pixels = (camera[:, :2] * close_scale * [1,-1] + close_center).astype(np.float32)
                end = size - 1
                destination = np.float32([[0, 0], [end, 0], [end, end], [0, end]])
                patch = cv2.warpPerspective(gray, cv2.getPerspectiveTransform(pixels, destination), (size, size))
                binary = cv2.threshold(patch, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)[1]
                for name, image in (("gray", patch), ("otsu", binary)):
                    code = detector.detectAndDecode(image)[0]
                    if code:
                        decoded[slot] = code
                        methods[slot] = {"half_crop_m": half, "patch_size": size, "preprocess": name}
                        center = tuple(np.rint(pixels.mean(axis=0)).astype(int))
                        cv2.circle(overlay, center, 18, (0, 220, 0), 3)
                        # The raster font supports ASCII. Full UTF-8 is saved in the report.
                        fields = code.split("/")
                        display = "/".join(fields[-2:]) if len(fields) == 5 else code
                        cv2.putText(overlay, f"{slot} {display}", (center[0]+25, center[1]),
                                    cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 170, 0), 2)
                        break
                if slot in decoded:
                    break

    report = {"rack_weight": str(weights.resolve()), "imgsz": args.imgsz, "rect": False,
              "world_xy": world[:2].tolist(),
              "yaw_deg": float(estimate["yaw_deg"]), "decoded_slots": decoded,
              "decode_methods": methods, "pose_source": "wide YOLO and OpenCV",
              "slot_orientation": "pilot alignment; 180-degree ambiguity unresolved"}
    stem = f"{args.output_tag}_yaw{args.angle}"
    (batch / f"{stem}.json").write_text(json.dumps(report, ensure_ascii=False, indent=2))
    if not cv2.imwrite(str(batch / f"{stem}.png"), overlay):
        raise OSError("Could not save result overlay")
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
