
"""
Replicator 데이터 -> YOLO 데이터셋 변환

기능:
    1. 최신 학습 데이터 검색
    2. PASS 데이터 확인
    3. Train / Val / Test 분리
    4. 랙 탐지 데이터셋 생성
    5. 랙 영역 Crop
    6. Red / Blue 검체 탐지 데이터셋 생성
    7. YOLO TXT 라벨 생성
    8. data.yaml 및 결과 보고서 생성
"""

import json
import random
import shutil
import math

from pathlib import Path
from collections import Counter
from PIL import Image


# ============================================================
# 1. 기본 설정
# ============================================================

PROJECT_DIR = (
    Path.home()
    / "specimen_ai_ws/ai/specimen_detection"
)

RAW_DIR = (
    PROJECT_DIR
    / "dataset_raw/hospital_dataset"
)

SEED = 42

TRAIN_RATIO = 0.7
VAL_RATIO = 0.2

# 랙 Crop 시 주변 여유 픽셀
CROP_PADDING = 8

# 모델별 클래스 ID
RACK_CLASSES = {
    "rack": 0,
}

TUBE_CLASSES = {
    "red": 0,
    "blue": 1,
}


# ============================================================
# 2. 최신 데이터 검색
# ============================================================

def find_latest_dataset():

    datasets = sorted([
        p for p in RAW_DIR.iterdir()
        if p.is_dir()
        and (p / "summary.json").exists()
    ])

    if not datasets:
        raise RuntimeError("No dataset found")

    return datasets[-1]


# ============================================================
# 3. YOLO 좌표 변환
# ============================================================

def to_yolo(class_id, bbox, width, height):

    x1, y1, x2, y2 = bbox

    if not (
        0 <= x1 < x2 <= width
        and 0 <= y1 < y2 <= height
    ):
        raise ValueError(f"Invalid bbox: {bbox}")

    xc = ((x1 + x2) / 2) / width
    yc = ((y1 + y2) / 2) / height

    bw = (x2 - x1) / width
    bh = (y2 - y1) / height

    return (
        f"{class_id} "
        f"{xc:.8f} {yc:.8f} "
        f"{bw:.8f} {bh:.8f}"
    )


# ============================================================
# 4. 데이터셋 폴더 생성
# ============================================================

def create_structure(root):

    for split in ["train", "val", "test"]:

        (root / "images" / split).mkdir(
            parents=True,
            exist_ok=True
        )

        (root / "labels" / split).mkdir(
            parents=True,
            exist_ok=True
        )


# ============================================================
# 5. data.yaml 생성
# ============================================================

def create_yaml(root, classes):

    lines = [
        f"path: {root.resolve()}",
        "train: images/train",
        "val: images/val",
        "test: images/test",
        "",
        f"nc: {len(classes)}",
        "names:",
    ]

    for name, class_id in classes.items():

        lines.append(
            f"  {class_id}: {name}"
        )

    (root / "data.yaml").write_text(
        "\n".join(lines) + "\n",
        encoding="utf-8"
    )


# ============================================================
# 6. 원본 이미지 단위 데이터 분리
# ============================================================

def split_frames(frames):

    frames = frames.copy()

    random.Random(SEED).shuffle(frames)

    total = len(frames)

    train_end = int(total * TRAIN_RATIO)

    val_end = (
        train_end
        + int(total * VAL_RATIO)
    )

    return {
        "train": frames[:train_end],
        "val": frames[train_end:val_end],
        "test": frames[val_end:],
    }


# ============================================================
# 7. 라벨 파일 저장
# ============================================================

def save_labels(path, labels):

    content = "\n".join(labels)

    if content:
        content += "\n"

    # 객체가 없는 이미지도 빈 TXT 파일 생성
    path.write_text(
        content,
        encoding="utf-8"
    )


# ============================================================
# 8. 영역 겹침 여부 확인
# ============================================================

def intersects(a, b):

    return (
        max(a[0], b[0]) < min(a[2], b[2])
        and max(a[1], b[1]) < min(a[3], b[3])
    )


# ============================================================
# 9. 전체 데이터셋 변환
# ============================================================

def main():

    source = find_latest_dataset()

    summary = json.loads(
        (source / "summary.json").read_text(
            encoding="utf-8"
        )
    )

    if (
        summary["completed_frames"]
        != summary["requested_frames"]
        or summary["fail"] != 0
        or summary["run_error"] is not None
    ):
        raise RuntimeError(
            "Source dataset validation failed"
        )

    frames = sorted([
        p for p in source.glob("frame_*")
        if p.is_dir()
    ])

    if len(frames) != summary["pass"]:
        raise RuntimeError("Frame count mismatch")

    # 원본 데이터 생성 날짜별로 결과 분리
    output = (
        PROJECT_DIR
        / "dataset"
        / source.name
    )

    # 기존 결과에 덮어쓰지 않도록 보호
    if output.exists():
        raise RuntimeError(
            f"Output already exists: {output}"
        )

    rack_root = output / "rack_detection"
    tube_root = output / "tube_detection"

    create_structure(rack_root)
    create_structure(tube_root)

    splits = split_frames(frames)

    report = {}
    skipped_crops = []
    split_manifest = {}

    print("[SOURCE]", source)
    print("[OUTPUT]", output)

    for split, split_frames_list in splits.items():

        rack_stats = Counter()
        tube_stats = Counter()

        split_manifest[split] = [
            frame.name
            for frame in split_frames_list
        ]

        for frame in split_frames_list:

            metadata = json.loads(
                (frame / "ground_truth.json")
                .read_text(encoding="utf-8")
            )

            if metadata["validation"] != "PASS":
                raise RuntimeError(
                    f"Invalid frame: {frame}"
                )

            image = Image.open(
                frame / "rgb.png"
            ).convert("RGB")

            width, height = image.size

            annotations = metadata["annotations"]

            rack_annotations = [
                a for a in annotations
                if a["class"] == "rack"
            ]

            tube_annotations = [
                a for a in annotations
                if a["class"] in TUBE_CLASSES
            ]

            if len(rack_annotations) != metadata["rack_count"]:
                raise RuntimeError("Rack count mismatch")

            # ================================================
            # 10. 랙 탐지 데이터셋 생성
            # ================================================

            name = frame.name

            shutil.copy2(
                frame / "rgb.png",
                rack_root / "images" / split
                / f"{name}.png"
            )

            rack_labels = [
                to_yolo(
                    0,
                    a["bbox"],
                    width,
                    height
                )
                for a in rack_annotations
            ]

            save_labels(
                rack_root / "labels" / split
                / f"{name}.txt",
                rack_labels
            )

            rack_stats["images"] += 1

            rack_stats["rack"] += len(rack_labels)

            if not rack_labels:
                rack_stats["background_images"] += 1

            # ================================================
            # 11. 랙별 Crop 및 검체 데이터셋 생성
            # ================================================

            for index, rack in enumerate(
                rack_annotations
            ):

                x1, y1, x2, y2 = rack["bbox"]

                # Crop 여유 영역 설정
                cx1 = max(0, x1 - CROP_PADDING)
                cy1 = max(0, y1 - CROP_PADDING)

                cx2 = min(width, x2 + CROP_PADDING)
                cy2 = min(height, y2 + CROP_PADDING)

                crop_bbox = (
                    cx1, cy1, cx2, cy2
                )

                crop_width = cx2 - cx1
                crop_height = cy2 - cy1

                # Prim 경로를 기준으로
                # 현재 랙 소속 검체만 분리
                rack_path = rack["prim_path"]

                asset_path = rack_path.rsplit(
                    "/", 1
                )[0]

                prefix = asset_path + "/Tube_"

                own_tubes = [
                    a for a in tube_annotations
                    if a["prim_path"].startswith(prefix)
                ]

                foreign_tubes = [
                    a for a in tube_annotations
                    if not a["prim_path"].startswith(prefix)
                ]

                # 다른 랙의 검체가 Crop 내부에 포함되면
                # 잘못된 학습 라벨 방지를 위해 제외
                if any(
                    intersects(crop_bbox, a["bbox"])
                    for a in foreign_tubes
                ):

                    skipped_crops.append({
                        "frame": frame.name,
                        "rack": rack_path,
                        "reason": "Foreign tube in crop",
                    })

                    continue

                tube_labels = []
                local_counts = Counter()

                for tube in own_tubes:

                    tx1, ty1, tx2, ty2 = (
                        tube["bbox"]
                    )

                    # 전체 이미지 좌표를
                    # Crop 내부 좌표로 변경
                    local_bbox = [
                        tx1 - cx1,
                        ty1 - cy1,
                        tx2 - cx1,
                        ty2 - cy1,
                    ]

                    class_name = tube["class"]

                    tube_labels.append(
                        to_yolo(
                            TUBE_CLASSES[class_name],
                            local_bbox,
                            crop_width,
                            crop_height
                        )
                    )

                    local_counts[class_name] += 1

                # 실제 Crop 이미지 생성
                crop = image.crop(crop_bbox)

                crop_name = (
                    f"{frame.name}_rack_{index:02d}"
                )

                crop.save(
                    tube_root / "images" / split
                    / f"{crop_name}.png"
                )

                save_labels(
                    tube_root / "labels" / split
                    / f"{crop_name}.txt",
                    tube_labels
                )

                tube_stats["images"] += 1

                tube_stats.update(local_counts)

                if not tube_labels:
                    tube_stats["background_images"] += 1

        report[split] = {
            "rack_detection": dict(rack_stats),
            "tube_detection": dict(tube_stats),
        }

        print(f"\n[{split.upper()}]")
        print("Rack:", dict(rack_stats))
        print("Tube:", dict(tube_stats))

    # ========================================================
    # 12. 학습 설정 및 결과 저장
    # ========================================================

    create_yaml(
        rack_root,
        RACK_CLASSES
    )

    create_yaml(
        tube_root,
        TUBE_CLASSES
    )

    result = {
        "source": str(source),
        "output": str(output),
        "seed": SEED,
        "crop_padding": CROP_PADDING,

        "splits": report,
        "split_manifest": split_manifest,

        "skipped_crop_count": len(skipped_crops),
        "skipped_crops": skipped_crops,
    }

    (output / "conversion_summary.json").write_text(
        json.dumps(
            result,
            ensure_ascii=False,
            indent=4
        ),
        encoding="utf-8"
    )

    print("\n" + "=" * 50)
    print("[SUCCESS] YOLO dataset conversion")
    print("Skipped crops:", len(skipped_crops))
    print("Rack dataset:", rack_root)
    print("Tube dataset:", tube_root)
    print("Output:", output)
    print("=" * 50)


if __name__ == "__main__":
    main()
