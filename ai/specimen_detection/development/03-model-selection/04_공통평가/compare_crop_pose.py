"""Compare both 640 models on validation using the same original camera coordinates."""
from pathlib import Path
from datetime import datetime
from time import perf_counter
import argparse
import json

import cv2
import numpy as np
import torch
from ultralytics import YOLO

from compare_rack_pose import score

HERE = Path(__file__).resolve().parent
CAPTURE = HERE.parent / "02_데이터_전처리/dataset_captures/20261203_102357_726261"
RUNS = {"letterbox": "05-1_yolo26s_letterbox640", "roi": "05-2_yolo26s_roi640"}
OUT = HERE / "ROI_레터박스_640"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--gpu", action="store_true")
    args = parser.parse_args()
    if args.gpu and not torch.cuda.is_available():
        parser.error("CUDA is unavailable in this environment")
    options = dict(imgsz=640, conf=.5, rect=False, quantize=32,
                   device=0 if args.gpu else "cpu", verbose=False)
    output = OUT / datetime.now().strftime("GPU_%Y%m%d_%H%M%S") if args.gpu else OUT
    paths = json.loads((CAPTURE / "capture_manifest.json").read_text())["val"]
    if len(paths) != 144:
        raise ValueError("Expected 144 validation frames")
    output.mkdir(parents=True, exist_ok=True)
    summary = {}
    for kind, run in RUNS.items():
        net = YOLO(str(HERE.parent / "03_학습_로그/runs" / run / "weights/best.pt"))
        rows = []
        if args.gpu:
            label = CAPTURE / paths[0]
            first = cv2.imread(str(label.parent / json.loads(label.read_text())["image"]))
            warmup = first if kind == "letterbox" else first[40:680, 320:960]
            for _ in range(5):
                net.predict(warmup, **options)
            torch.cuda.synchronize()
            torch.cuda.reset_peak_memory_stats()
        for rel in paths:
            label = CAPTURE / rel
            meta = json.loads(label.read_text())
            image = cv2.imread(str(label.parent / meta["image"]))
            if image is None:
                raise ValueError(f"Could not read {label}")
            if args.gpu:
                torch.cuda.synchronize()
            start = perf_counter()
            source = image if kind == "letterbox" else image[40:680, 320:960]
            result, = net.predict(source, **options)
            result.orig_img = image
            if kind == "roi":
                restored = result.boxes.data.clone()
                restored[:, :4] += restored.new_tensor([320, 40, 320, 40])
                result.boxes = type(result.boxes)(restored, image.shape[:2])
            row = score(result, meta, "aabb")
            if args.gpu:
                torch.cuda.synchronize()
                row["latency_ms"] = (perf_counter() - start) * 1000
            rows.append(row)
        valid = [r for r in rows if "yaw_error_deg" in r]
        summary[kind] = dict(frames=len(rows), rack_1=sum(r["detections"]==1 for r in rows), pose=len(valid))
        for field in ("xy_error_mm", "yaw_error_deg"):
            vals = [r[field] for r in valid]
            summary[kind][field] = dict(mean=float(np.mean(vals)), p95=float(np.percentile(vals,95))) if vals else None
        if args.gpu:
            times = [r["latency_ms"] for r in rows]
            summary[kind].update(gpu=torch.cuda.get_device_name(0),
                                 p50_ms=float(np.median(times)),
                                 p95_ms=float(np.percentile(times, 95)),
                                 torch_peak_allocated_mib=torch.cuda.max_memory_allocated()/2**20)
        (output / f"{kind}.json").write_text(json.dumps(rows, indent=2))
        del net, result
    (output / "summary.json").write_text(json.dumps(summary, indent=2))
    print(json.dumps(summary, indent=2))
    print(f"CROP_COMPARISON_DONE: {output}")


if __name__ == "__main__":
    main()
