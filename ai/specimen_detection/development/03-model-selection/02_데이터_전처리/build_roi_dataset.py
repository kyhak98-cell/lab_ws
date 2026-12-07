"""Generate the fixed 640 square AABB crop dataset from original color frames."""
import argparse
import json
from pathlib import Path
from tempfile import TemporaryDirectory

import cv2
import numpy as np

ROI = np.array([320, 40])
SIDE = 640
ORIGINAL = np.array([1280, 720])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("dataset", type=Path)
    args = parser.parse_args()
    source = args.dataset.resolve()
    destination = source / "aabb_roi640"
    if destination.exists():
        parser.error(f"Already built: {destination}")
    with TemporaryDirectory(prefix=".roi-", dir=source) as temp:
        out = Path(temp) / "aabb_roi640"
        for split, count in (("train", 432), ("val", 144), ("test", 144)):
            images = sorted((source / "aabb/images" / split).glob("*.png"))
            if len(images) != count:
                raise ValueError(f"{split}: expected {count}, got {len(images)}")
            for kind in ("images", "labels"):
                (out / kind / split).mkdir(parents=True)
            for path in images:
                image = cv2.imread(str(path))
                if image is None or image.shape[:2] != (720, 1280):
                    raise ValueError(f"Invalid RGB: {path}")
                label = source / "aabb/labels" / split / f"{path.stem}.txt"
                cls, *box = label.read_text().split()
                center, extent = np.array(box, dtype=float).reshape(2, 2) * ORIGINAL
                center -= ROI
                if ((center - extent/2) < 0).any() or ((center + extent/2) > SIDE).any():
                    raise ValueError(f"Rack outside ROI: {path}")
                x, y = ROI
                if not cv2.imwrite(str(out / "images" / split / path.name), image[y:y+SIDE, x:x+SIDE]):
                    raise OSError(f"Failed to save {path.name}")
                coords = np.r_[center, extent] / SIDE
                (out / "labels" / split / label.name).write_text(
                    cls + " " + " ".join(f"{v:.8f}" for v in coords) + "\n")
        (out / "data.yaml").write_text(
            f"path: {json.dumps(str(destination), ensure_ascii=False)}\n"
            "train: images/train\nval: images/val\ntest: images/test\nnames:\n  0: rack\n")
        out.rename(destination)
    print(f"ROI_DATASET_DONE: {destination}")


if __name__ == "__main__":
    main()
