"""Compare deployment input sizes on validation frames without changing weights."""
import argparse
import json
from datetime import datetime
from pathlib import Path
from time import perf_counter

import cv2
import numpy as np
import torch
from ultralytics import YOLO

from compare_rack_pose import HERE, score

CAPTURE = HERE.parent / "02_데이터_라벨/black_belt_captures/20261202_200449_992813"
MODELS = ("03-1_yolo11s_aabb", "03-3_yolo26s_aabb")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--resume", type=Path, help="Continue a saved result directory")
    args = parser.parse_args()
    if not torch.cuda.is_available():
        raise RuntimeError("CUDA is unavailable. Run from the Isaac Sim PC's GPU terminal.")
    entries = json.loads((CAPTURE / "capture_manifest.json").read_text())["val"]
    frames = []
    for entry in entries:
        path = CAPTURE / entry
        meta = json.loads(path.read_text())
        image = cv2.imread(str(path.parent / meta["image"]))
        if image is None:
            raise ValueError(f"Missing validation image: {entry}")
        frames.append((image, meta))
    if len(frames) != 144:
        raise ValueError(f"Expected 144 validation frames, got {len(frames)}")

    out = args.resume or HERE / "입력크기_검증" / datetime.now().strftime("%Y%m%d_%H%M%S")
    expected = {
        "gpu": torch.cuda.get_device_name(0), "torch": torch.__version__,
        "capture": str(CAPTURE), "split": "val", "precision": "FP32",
        "conf": .5, "rect": False, "warmup_frames": 5, "results": [],
    }
    summary_path = out / "summary.json"
    if args.resume:
        summary = json.loads(summary_path.read_text())
        if any(summary.get(key) != value for key, value in expected.items() if key != "results"):
            parser.error("Saved run configuration does not match the current environment")
    else:
        out.mkdir(parents=True)
        summary = expected
    completed = {(row["model"], row["imgsz"]) for row in summary["results"]
                 if row["frames"] == len(frames)
                 and (out / f"{row['model']}_{row['imgsz']}.json").is_file()}
    summary["results"] = [row for row in summary["results"]
                          if (row["model"], row["imgsz"]) in completed]
    for name in MODELS:
        sizes = [size for size in (640, 960, 1280) if (name, size) not in completed]
        if not sizes:
            continue
        weights = HERE / "runs" / name / "weights/best.pt"
        model = YOLO(str(weights))
        for size in sizes:
            options = dict(imgsz=size, conf=.5, rect=False, device=0, quantize=32, verbose=False)
            for image, _ in frames[:5]:
                model.predict(image, **options)
            torch.cuda.synchronize()
            torch.cuda.reset_peak_memory_stats()
            rows = []
            for image, meta in frames:
                torch.cuda.synchronize()
                start = perf_counter()
                prediction, = model.predict(image, **options)
                row = score(prediction, meta, "aabb")
                torch.cuda.synchronize()
                row["processing_ms"] = (perf_counter() - start) * 1000
                rows.append(row)

            valid = [row for row in rows if "yaw_error_deg" in row]
            costs = [row["processing_ms"] for row in rows]
            report = {
                "model": name, "weights": str(weights), "imgsz": size, "frames": len(rows),
                "exactly_one_rack": sum(row["detections"] == 1 for row in rows),
                "valid_pose": len(valid),
                "p50_ms": float(np.median(costs)), "p95_ms": float(np.percentile(costs, 95)),
                "torch_peak_allocated_mib": torch.cuda.max_memory_allocated() / 2**20,
            }
            for key in ("xy_error_mm", "yaw_error_deg"):
                values = [row[key] for row in valid]
                report[key] = ({"mean": float(np.mean(values)), "p95": float(np.percentile(values, 95))}
                               if values else None)
            (out / f"{name}_{size}.json").write_text(json.dumps(rows, indent=2))
            summary["results"].append(report)
            tmp = out / "summary.tmp"
            tmp.write_text(json.dumps(summary, indent=2))
            tmp.replace(summary_path)
            print(json.dumps(report), flush=True)
        del model
        del prediction
        torch.cuda.empty_cache()
    print(f"INPUT_SIZE_VALIDATION_DONE: {out}", flush=True)


if __name__ == "__main__":
    main()
