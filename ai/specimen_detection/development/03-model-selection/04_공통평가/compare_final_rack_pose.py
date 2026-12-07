"""Score each rack detector on fixed test poses using shared world coordinates."""
import argparse
import json
from pathlib import Path
import sys
from time import perf_counter

import cv2
import numpy as np
import torch
from ultralytics import YOLO

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(Path.home() / "specimen_ai_ws/ai/specimen_detection/scripts"))
import estimate_rack_yaw as yaw

CANDIDATES = {
    "2차_기준선": "aabb",
    "05-1_yolo26s_letterbox640": "aabb",
    "06-1_yolo26m_letterbox640": "aabb",
}


def score(result, meta, kind):
    boxes = result.obb if kind == "obb" else result.boxes
    count = len(boxes)
    row = {"image": meta["image"], "truth_yaw_deg": meta["yaw_deg"], "detections": count}
    if count != 1:
        return row
    width, height = meta["resolution"]
    scale = np.array([width, height]) / (np.array(meta["aperture"]) / 10)
    yaw.M_PER_PIXEL_U, yaw.M_PER_PIXEL_V = 1 / scale
    yaw.EXPECTED_LONG_PX = yaw.RACK_LENGTH * scale[0]
    yaw.EXPECTED_SHORT_PX = yaw.RACK_WIDTH * scale[1]
    if kind == "obb":
        corners = boxes.xyxyxyxy[0].cpu().numpy()
        edges = np.roll(corners, -1, axis=0) - corners
        direction = edges[np.argmax(np.linalg.norm(edges / scale, axis=1))]
        center = corners.mean(axis=0)
        angle = yaw.image_vector_to_world_yaw(*direction)
    else:
        bbox = boxes.xyxy[0].cpu().numpy()
        estimate = yaw.estimate_rack_yaw(result.orig_img, list(map(int, bbox)))
        if estimate is None:
            return row
        center, angle = estimate["center"], estimate["yaw_deg"]
    u, v = (center - np.array([width, height]) / 2) / scale
    world = np.array([u, -v, 0., 1.]) @ np.array(meta["camera_world_transform"])
    row.update(xy_error_mm=float(np.linalg.norm(world[:2] - meta["rack_center_xy_m"]) * 1000),
               yaw_error_deg=float(abs((angle - meta["yaw_deg"] + 90) % 180 - 90)))
    return row


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("capture", type=Path, nargs="?")
    parser.add_argument("--device", default="cpu")
    parser.add_argument("--output", type=Path, help="Save this comparison separately")
    args = parser.parse_args()
    capture = args.capture
    if capture is None:
        root = HERE.parent / "02_데이터_전처리/final_check_captures"
        completed = sorted(root.glob("*/capture_manifest.json"))
        if not completed:
            parser.error(f"No completed capture found in {root}")
        capture = completed[-1].parent
    manifest_path = capture / "capture_manifest.json"
    if not manifest_path.is_file():
        parser.error(f"Capture manifest not found: {manifest_path}")
    manifest = json.loads(manifest_path.read_text())
    frames = {}
    for name in manifest["test"]:
        path = capture / name
        meta = json.loads(path.read_text())
        frames[str((path.parent / meta["image"]).resolve())] = meta
    if len(frames) != 48:
        parser.error("Expected 48 unique test images")
    gpu = args.device != "cpu"
    if gpu and not torch.cuda.is_available():
        parser.error("CUDA is unavailable")
    output = args.output or HERE / ("최종재현_48장_640_GPU" if gpu else "최종재현_48장_640")
    output.mkdir(parents=True, exist_ok=True)
    summary = {}
    for candidate, kind in CANDIDATES.items():
        if candidate == "2차_기준선":
            weight, = HERE.parents[1].glob("객체탐지/21*/experiments/*/weights/rack_all_angles.pt")
        else:
            weight = HERE.parent / "03_학습_로그/runs" / candidate / "weights/best.pt"
        model = YOLO(str(weight))
        options = dict(imgsz=640, conf=.5, rect=False, device=args.device,
                       quantize=32, verbose=False)
        for image in list(frames)[:5]:
            model.predict(image, **options)
        if gpu:
            torch.cuda.synchronize()
            torch.cuda.reset_peak_memory_stats()
        scores = []
        for image, meta in frames.items():
            pixels = cv2.imread(image)
            if pixels is None:
                raise OSError(f"Could not load {image}")
            start = perf_counter()
            result, = model.predict(pixels, **options)
            row = score(result, meta, kind)
            if gpu:
                torch.cuda.synchronize()
                row["latency_ms"] = (perf_counter() - start) * 1000
            scores.append(row)
        valid = [row for row in scores if "yaw_error_deg" in row]
        report = {"frames": len(scores), "exactly_one_rack": sum(r["detections"] == 1 for r in scores),
                  "valid_pose": len(valid)}
        if gpu:
            times = [r["latency_ms"] for r in scores]
            report.update(gpu=torch.cuda.get_device_name(0), p50_ms=float(np.median(times)),
                          p95_ms=float(np.percentile(times, 95)),
                          torch_peak_allocated_mib=torch.cuda.max_memory_allocated()/2**20)
        for field in ("xy_error_mm", "yaw_error_deg"):
            values = [r[field] for r in valid]
            if values:
                report[field] = {"mean": float(np.mean(values)), "p95": float(np.percentile(values, 95)),
                                 "max": max(values)}
        summary[candidate] = report
        (output / f"{candidate}.json").write_text(json.dumps(scores, indent=2))
        (output / "summary.json").write_text(json.dumps(summary, indent=2))
        print(candidate, report, flush=True)
        del model, result
    print(f"FINAL_RACK_COMPARE_DONE: {output}", flush=True)


if __name__ == "__main__":
    main()
