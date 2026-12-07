"""Fine-tune the conveyor candidate on the prior and new-map training data."""
import argparse
import json
import os
from pathlib import Path
import shutil

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
PREVIOUS = ROOT / "07_컨베이어_검체모델_미세조정"
MAP = ROOT / "12_새맵_랙검체_학습/datasets/tube"
START = PREVIOUS / "runs/conveyor_tube/weights/best.pt"


def prepare():
    output = HERE / "dataset"
    for prefix, source, split in (("previous", PREVIOUS / "merged_dataset", "train"),
                                  ("map", MAP, "train"), ("map", MAP, "val")):
        images = sorted((source / "images" / split).glob("*.png"))
        if not images:
            raise RuntimeError(f"No source images: {source} {split}")
        for image in images:
            for category, file in (("images", image), ("labels", source / "labels" / split / image.with_suffix(".txt").name)):
                target = output / category / split / f"{prefix}_{file.name}"
                target.parent.mkdir(parents=True, exist_ok=True)
                if not file.is_file():
                    raise FileNotFoundError(file)
                if not target.exists():
                    try:
                        os.link(file, target)
                    except OSError:
                        shutil.copy2(file, target)
        print(f"{prefix} {split}: {len(images)}", flush=True)

    yaml = output / "data.yaml"
    yaml.write_text(f"path: {json.dumps(str(output), ensure_ascii=False)}\n"
                    "train: images/train\nval: images/val\nnames:\n  0: red\n  1: blue\n",
                    encoding="utf-8")
    return yaml


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--prepare-only", action="store_true")
    parser.add_argument("--device", default="0")
    parser.add_argument("--epochs", type=int, default=12)
    args = parser.parse_args()
    yaml = prepare()
    if args.prepare_only:
        return
    import torch
    from ultralytics import YOLO
    if args.device != "cpu" and not torch.cuda.is_available():
        raise RuntimeError("Use the Isaac Sim PC's regular GPU terminal.")
    model = YOLO(str(START))
    model.train(data=str(yaml), imgsz=320, epochs=args.epochs, batch=16,
                device=args.device, workers=2, seed=42, project=str(HERE / "runs"),
                name="tube_combined", lr0=.001, optimizer="AdamW")
    print(f"TUBE_COMBINED_DONE: {model.trainer.best}", flush=True)


if __name__ == "__main__":
    main()
