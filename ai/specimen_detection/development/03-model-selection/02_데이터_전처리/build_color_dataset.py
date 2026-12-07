"""Build paired YOLO rack datasets from the completed Replicator capture."""
import argparse
import hashlib
import json
from pathlib import Path
import shutil
from tempfile import TemporaryDirectory

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
COUNTS = {"train": 432, "val": 144, "test": 144}
FOOTPRINT = np.array([(0, 0, 0, 1), (.12, 0, 0, 1), (.12, .08, 0, 1), (0, .08, 0, 1)])


def rack_labels(meta):
    size = np.array(meta["resolution"])
    camera = np.array(meta["camera_world_transform"])
    if not np.allclose(camera[:3, 2], (0, 0, 1), atol=1e-6):
        raise ValueError("Expected an overhead orthographic camera")
    transform = np.array(meta["rack_world_transform"]) @ np.linalg.inv(camera)
    points = (FOOTPRINT @ transform)[:, :2] * [1, -1] / (np.array(meta["aperture"]) / 10) + .5
    if not ((points > 0) & (points < 1)).all():
        raise ValueError(f"Rack extends outside {size}: {meta['image']}")
    lo, hi = points.min(axis=0), points.max(axis=0)
    return {"aabb": np.r_[(lo + hi) / 2, hi - lo], "obb": points.ravel()}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("capture", type=Path)
    args = parser.parse_args()
    capture = args.capture.resolve()
    manifest = json.loads((capture / "capture_manifest.json").read_text())
    destination = HERE / "datasets" / capture.name
    destination.parent.mkdir(exist_ok=True)
    if destination.exists():
        parser.error(f"Output already exists: {destination}")

    hashes = {}
    with TemporaryDirectory(prefix=".build-", dir=destination.parent) as temp:
        stage = Path(temp) / capture.name
        for split, expected in COUNTS.items():
            for kind in ("aabb", "obb"):
                (stage / kind / "images" / split).mkdir(parents=True)
                (stage / kind / "labels" / split).mkdir(parents=True)
            names = set()
            for relative in manifest[split]:
                source = capture / relative
                meta = json.loads(source.read_text())
                rgb = source.parent / meta["image"]
                image = cv2.imread(str(rgb))
                if image is None or image.shape[:2] != (720, 1280) or rgb.name in names:
                    raise ValueError(f"Invalid or repeated image: {rgb}")
                names.add(rgb.name)
                digest = hashlib.sha256(rgb.read_bytes()).hexdigest()
                if hashes.setdefault(digest, split) != split:
                    raise ValueError(f"Identical RGB leaked across splits: {rgb}")
                for kind, coords in rack_labels(meta).items():
                    shutil.copyfile(rgb, stage / kind / "images" / split / rgb.name)
                    (stage / kind / "labels" / split / f"{rgb.stem}.txt").write_text(
                        "0 " + " ".join(f"{v:.8f}" for v in coords) + "\n")
            if len(names) != expected:
                raise ValueError(f"{split}: expected {expected}, got {len(names)}")
        for kind in ("aabb", "obb"):
            (stage / kind / "data.yaml").write_text(
                f"path: {json.dumps(str(destination / kind), ensure_ascii=False)}\n"
                "train: images/train\nval: images/val\ntest: images/test\nnames:\n  0: rack\n")
        for filename in ("capture_manifest.json", "capture_config.json"):
            shutil.copyfile(capture / filename, stage / filename)
        stage.rename(destination)
    print(f"COLOR_DATASET_LABELS_DONE: {destination}")


if __name__ == "__main__":
    main()
