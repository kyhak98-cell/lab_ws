"""Project rack bounds to AABB and OBB labels on three captured RGB frames."""
import argparse
from pathlib import Path
import json

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
RACK_FOOTPRINT = [(0, 0), (.12, 0), (.12, .08), (0, .08)]


def labels(meta):
    width, height = meta["resolution"]
    camera = np.array(meta["camera_world_transform"])
    if not np.allclose(camera[:3, 2], [0, 0, 1], atol=1e-6):
        raise ValueError("Expected a nadir orthographic camera")
    transform = np.array(meta["rack_world_transform"]) @ np.linalg.inv(camera)
    span_u, span_v = np.array(meta["aperture"]) / 10
    if not np.isclose(width / span_u, height / span_v, rtol=.001):
        raise ValueError("Expected square projected pixels")
    corners = np.array([[x, y, 0, 1] for x, y in RACK_FOOTPRINT]) @ transform
    points = corners[:, :2] * [width / span_u, -height / span_v] + [width / 2, height / 2]
    normal = points / [width, height]
    if not ((normal > 0) & (normal < 1)).all():
        raise ValueError("Rack footprint is outside the pilot image")
    lo, hi = normal.min(axis=0), normal.max(axis=0)
    return points, [*((lo + hi) / 2), *(hi - lo)], normal.ravel()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("capture", type=Path, nargs="?")
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    capture = args.capture
    if capture is None:
        completed = sorted(p for p in (HERE / "captures").glob("*/")
                           if len(list(p.glob("*.json"))) == 3)
        if not completed:
            parser.error("No completed 3-frame capture. Run the Isaac Sim pilot first.")
        capture = completed[-1]
    items = [(path, json.loads(path.read_text())) for path in sorted(capture.glob("*.json"))]
    if sorted(meta["yaw_deg"] for _, meta in items) != [0, 45, 90]:
        parser.error("Expected exactly one frame at 0, 45 and 90 degrees")
    output = args.output or HERE / "labels_pilot" / capture.name
    for name in ("aabb", "obb", "previews"):
        (output / name).mkdir(parents=True, exist_ok=True)
    for path, meta in items:
        image = cv2.imread(str(capture / meta["image"]))
        if image is None or image.shape[:2][::-1] != tuple(meta["resolution"]):
            raise ValueError(f"Missing or wrong-sized RGB for {path.name}")
        points, aabb, obb = labels(meta)
        for name, values in (("aabb", aabb), ("obb", obb)):
            (output / name / f"{path.stem}.txt").write_text(
                "0 " + " ".join(f"{value:.8f}" for value in values) + "\n")
        pts = np.rint(points).astype(np.int32)
        axis, rotated = image.copy(), image.copy()
        cv2.rectangle(axis, tuple(pts.min(axis=0)), tuple(pts.max(axis=0)), (0, 220, 0), 2)
        cv2.polylines(rotated, [pts], True, (0, 190, 255), 2)
        for panel, name in ((axis, "AABB ground truth"), (rotated, "OBB ground truth")):
            cv2.putText(panel, f"{name} | yaw {meta['yaw_deg']} deg", (25, 35),
                        cv2.FONT_HERSHEY_SIMPLEX, .8, (255, 255, 255), 2, cv2.LINE_AA)
        if not cv2.imwrite(str(output / "previews" / f"{path.stem}.png"), np.hstack((axis, rotated))):
            raise OSError(f"Could not save preview for {path.name}")
    print(f"LABEL_PILOT_DONE: {output}", flush=True)


if __name__ == "__main__":
    main()
