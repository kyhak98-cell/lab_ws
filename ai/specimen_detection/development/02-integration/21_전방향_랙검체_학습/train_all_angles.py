"""Build a completed capture batch and fine-tune the deployed rack/tube models."""
import argparse
from datetime import datetime
from pathlib import Path
import runpy
import shutil

HERE = Path(__file__).resolve().parent
BASE = Path.home() / "specimen_ai_ws/ai/specimen_detection/weights"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("capture", type=Path, nargs="?")
    parser.add_argument("--device", default="0")
    parser.add_argument("--epochs", type=int, default=20)
    args = parser.parse_args()

    capture = args.capture
    if capture is None:
        candidates = sorted((HERE / "captures").glob("*/COMPLETE"))
        if not candidates:
            parser.error("No completed capture. Run capture_all_angles first.")
        capture = candidates[-1].parent
    if not (capture / "COMPLETE").is_file():
        parser.error(f"Incomplete capture: {capture}")
    for split, expected in (("train", 864), ("val", 360)):
        actual = len(list((capture / split).rglob("*.json")))
        if actual != expected:
            parser.error(f"{split}: expected {expected} capture labels, found {actual}")

    import torch
    from ultralytics import YOLO

    if args.device != "cpu" and not torch.cuda.is_available():
        parser.error("CUDA is unavailable in this Python environment.")
    for kind in ("rack", "tube"):
        if not (BASE / f"{kind}_best.pt").is_file():
            parser.error(f"Missing deployed {kind} checkpoint in {BASE}")

    result = HERE / "experiments" / datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    build = runpy.run_path(str(HERE.parent / "12_새맵_랙검체_학습/build_map_dataset.py"))
    build["build_dataset"](result, {split: [capture / split] for split in ("train", "val")})
    weights = result / "weights"
    weights.mkdir()
    for kind, size, batch in (("rack", 1280, 4), ("tube", 320, 16)):
        model = YOLO(str(BASE / f"{kind}_best.pt"))
        model.train(data=str(result / "datasets" / kind / "data.yaml"),
                    imgsz=size, batch=batch, epochs=args.epochs, device=args.device,
                    workers=2, seed=42, project=str(result / "runs"), name=kind)
        checkpoint = weights / f"{kind}_all_angles.pt"
        shutil.copy2(model.trainer.best, checkpoint)
        print(f"MODEL_SAVED: {checkpoint}", flush=True)
    print(f"ALL_ANGLES_TRAIN_DONE: {result}", flush=True)


if __name__ == "__main__":
    main()
