"""Check QR IDs in whole frames and in ground-truth slot crops."""
import json
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent


def main():
    capture = sorted((HERE / "captures").glob("*/pilot_truth.json"))[-1].parent
    truth = json.loads((capture / "pilot_truth.json").read_text())
    results = {}
    preview = capture / "rectified_slot_previews"
    preview.mkdir(exist_ok=True)
    for view in ("wide", "close"):
        path, = (capture / view).glob("*/*.json")
        meta = json.loads(path.read_text())
        image = cv2.imread(str(path.parent / meta["image"]))
        detector = cv2.QRCodeDetector()
        _, codes, _, _ = detector.detectAndDecodeMulti(image)
        width, height = meta["resolution"]
        scale = np.array([width, height]) / (np.array(meta["aperture"]) / 10)
        transform = np.array(meta["rack_world_transform"]) @ np.linalg.inv(meta["camera_world_transform"])
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        label_half = truth["label_width_mm"] / 2000
        destination = np.float32([[0, 0], [231, 0], [231, 231], [0, 231]])
        slots = {}
        for name, expected in truth["slot_ids"].items():
            _, row, col = name.split("_")
            center_x = .0225 + (int(col) - 1) * .025
            center_y = .015 + (int(row) - 1) * .025
            u, v, _, _ = np.array([center_x, center_y, .083, 1]) @ transform
            x, y = np.rint(np.array([u,-v])*scale + [width/2,height/2]).astype(int)
            radius = round(.010*scale[0])
            crop = image[max(0,y-radius):y+radius+1,max(0,x-radius):x+radius+1]
            decoded, _, _ = detector.detectAndDecode(crop)
            offsets = [(-label_half, label_half), (label_half, label_half),
                       (label_half, -label_half), (-label_half, -label_half)]
            corners = np.array([[center_x + dx, center_y + dy, .08315, 1]
                                for dx, dy in offsets]) @ transform
            source = (corners[:, :2] * scale * [1, -1] + [width / 2, height / 2]).astype(np.float32)
            rectified = cv2.warpPerspective(gray, cv2.getPerspectiveTransform(source, destination),
                                            (232, 232))
            corrected, _, _ = detector.detectAndDecode(rectified)
            if not cv2.imwrite(str(preview / f"{view}_{name}.png"), rectified):
                raise OSError(f"Could not save rectified preview for {view}/{name}")
            slots[name] = {"expected": expected, "decoded": decoded or None,
                           "rectified_decoded": corrected or None,
                           "occluded": name == truth["occluded_slot"]}
        results[view] = {"nominal_label_width_px": round(.010*scale[0], 1),
                         "whole_frame_ids": [code for code in codes if code], "gt_slot_crops": slots}
    (capture / "qr_results.json").write_text(json.dumps(results, indent=2))
    print(json.dumps(results, indent=2))


if __name__ == "__main__":
    main()
