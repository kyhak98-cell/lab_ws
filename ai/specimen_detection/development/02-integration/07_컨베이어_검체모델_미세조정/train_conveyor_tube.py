"""Prepare a merged dataset and fine-tune a separate conveyor tube model."""
import argparse
import json
import os
from pathlib import Path
import shutil

HERE = Path(__file__).resolve().parent
PROJECT = Path.home() / "specimen_ai_ws/ai/specimen_detection"
OLD = PROJECT / "dataset/20261127_165153_247081/tube_detection"
NEW = HERE.parent / "06_컨베이어_YOLO_라벨_가공/dataset/20261130_150718_027812"


def prepare(root):
    counts = {}
    for name, directory in (("old", OLD), ("conveyor", NEW)):
        for split in ("train", "val"):
            images = sorted(p for p in (directory / "images" / split).iterdir()
                            if p.suffix.lower() in {".png", ".jpg", ".jpeg"})
            if not images:
                raise RuntimeError(f"No images: {directory}/{split}")
            for image in images:
                label = directory / "labels" / split / image.with_suffix(".txt").name
                if not label.is_file():
                    raise FileNotFoundError(label)
                for kind, source in (("images", image), ("labels", label)):
                    dest = root / kind / split / f"{name}_{source.name}"
                    dest.parent.mkdir(parents=True, exist_ok=True)
                    if not dest.exists():
                        try:
                            os.link(source, dest)
                        except OSError:
                            shutil.copy2(source, dest)
            counts[f"{name}_{split}"] = len(images)

    yaml = root / "data.yaml"
    yaml.write_text(
        f"path: {json.dumps(str(root), ensure_ascii=False)}\n"
        "train: images/train\nval: images/val\nnames:\n  0: red\n  1: blue\n",
        encoding="utf-8",
    )
    print(json.dumps(counts), flush=True)
    return yaml


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--prepare-only", action="store_true")
    parser.add_argument("--device", default="0")
    parser.add_argument("--epochs", type=int, default=12)
    args = parser.parse_args()
    data = prepare(HERE / "merged_dataset")
    if args.prepare_only:
        return

    import torch
    from ultralytics import YOLO

    if args.device != "cpu" and not torch.cuda.is_available():
        raise RuntimeError("CUDA unavailable. Run from the Isaac Sim PC's regular GPU terminal.")
    model = YOLO(str(PROJECT / "weights/tube_best.pt"))
    model.train(data=str(data), imgsz=320, epochs=args.epochs, batch=16,
                device=args.device, workers=2, project=str(HERE / "runs"),
                name="conveyor_tube", seed=42, plots=True)
    best = Path(model.trainer.best)
    if not best.is_file():
        raise FileNotFoundError(best)
    capture_root = HERE.parent / "03_컨베이어_위치별_검증/captures"
    captures = sorted(p for p in capture_root.iterdir() if p.is_dir())
    if len(captures) != 1:
        raise RuntimeError(f"Expected one frozen 18-frame comparison set: {capture_root}")
    import subprocess
    import sys
    subprocess.run([
        sys.executable, str(HERE.parent / "02_컨베이어_기존모델_비교/compare_pilot.py"),
        str(captures[0]), "--output", str(best.parents[1] / "frozen_18"),
        "--tube-weight", str(best),
    ], check=True)
    print(f"TRAIN_AND_COMPARE_DONE: {best}", flush=True)


if __name__ == "__main__":
    main()
