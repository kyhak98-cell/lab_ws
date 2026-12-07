"""Train separate rack and tube checkpoints using the new-map dataset."""
import argparse
from pathlib import Path
import shutil

HERE = Path(__file__).resolve().parent
WEIGHTS = Path.home() / "specimen_ai_ws/ai/specimen_detection/weights"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--device", default="0")
    parser.add_argument("--epochs", type=int, default=12)
    args = parser.parse_args()
    import torch
    from ultralytics import YOLO

    if args.device != "cpu" and not torch.cuda.is_available():
        raise RuntimeError("Run in the Isaac Sim GPU PC's regular terminal.")
    outputs = HERE / "weights"
    outputs.mkdir(exist_ok=True)
    for kind, size, batch in (("rack", 1280, 4), ("tube", 320, 16)):
        model = YOLO(str(WEIGHTS / f"{kind}_best.pt"))
        model.train(data=str(HERE / "datasets" / kind / "data.yaml"),
                    imgsz=size, batch=batch, epochs=args.epochs,
                    device=args.device, workers=2, seed=42,
                    project=str(HERE / "runs"), name=f"{kind}_operating_angles")
        source = Path(model.trainer.best)
        dest = outputs / f"{kind}_new_map.pt"
        shutil.copy2(source, dest)
        print(f"MODEL_SAVED: {dest}", flush=True)
    print("MAP_MODELS_DONE", flush=True)


if __name__ == "__main__":
    main()
