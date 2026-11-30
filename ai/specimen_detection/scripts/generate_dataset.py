
"""
병원 검체 자동 학습 데이터 생성

기능:
    1. 검체 랙 0~3개 랜덤 생성
    2. 랙 위치 및 회전 랜덤화
    3. 검체 개수 및 Red/Blue 랜덤화
    4. Rack/Red/Blue 자동 라벨링
    5. RGB 이미지 및 Bounding Box 저장
    6. 검수 정답 및 월드 좌표 저장
    7. 자동 라벨링 검증
    8. 임시 객체 및 렌더링 자원 정리

실행 환경: Isaac Sim 5.1.0 Script Editor
"""

import asyncio
import json
import math
import random
import uuid
import traceback

from pathlib import Path
from datetime import datetime
from collections import Counter

import numpy as np
from PIL import Image, ImageDraw

import omni.usd
import omni.timeline
import omni.replicator.core as rep

from pxr import Usd, UsdGeom, Gf, Sdf, Vt
from isaacsim.core.utils.semantics import add_labels


# ============================================================
# 1. 기본 설정
# ============================================================

PROJECT_DIR = (
    Path.home()
    / "specimen_ai_ws/ai/specimen_detection"
)

# 기존에 검증한 12개 검체 랙 모델 재사용
RACK_USD = (
    PROJECT_DIR
    / "dataset_raw/rack_one_12_seed42.usda"
)

OUTPUT_DIR = (
    PROJECT_DIR
    / "dataset_raw/hospital_dataset"
    / datetime.now().strftime("%Y%m%d_%H%M%S_%f")
)

CAMERA_PATH = "/Presentation/CollectionCCTV"

NUM_FRAMES = 300
RESOLUTION = (1280, 720)
SEED = 45

# [변경] Green 제거
COLORS = {
    "Red": (0.9, 0.05, 0.05),
    "Blue": (0.05, 0.15, 0.9),
}

CLASS_IDS = {
    "Rack": 0,
    "Red": 1,
    "Blue": 2,
}

# 검체 랙 중심 배치 범위
X_RANGE = (1.33, 1.65)
Y_RANGE = (2.74, 3.96)

TABLE_Z = 0.752

# 랙 간 최소 중심 거리
MIN_RACK_DISTANCE = 0.18

# 현재 검수 카메라 설정
CAMERA_X = 1.55
CAMERA_Y = 3.35

CAPTURE_WIDTH = 1.5
CAPTURE_HEIGHT = 0.84375

# 실행마다 고유한 임시 객체 경로 생성
ROOT_PATH = "/AI_Dataset_" + uuid.uuid4().hex[:8]

rng = random.Random(SEED)

MODES = [
    "empty",
    "red",
    "blue",
    "one_mixed",
    "mixed",
]

PREVIEW_COLORS = {
    "rack": (0, 255, 80),
    "red": (255, 0, 0),
    "blue": (0, 80, 255),
}


# ============================================================
# 2. USD 객체 경계 계산
# ============================================================

def get_bounds(prim):

    cache = UsdGeom.BBoxCache(
        Usd.TimeCode.Default(),
        [
            UsdGeom.Tokens.default_,
            UsdGeom.Tokens.render,
        ]
    )

    bounds = cache.ComputeWorldBound(
        prim
    ).ComputeAlignedRange()

    if bounds.IsEmpty():
        raise RuntimeError("Empty bounding box")

    return bounds


# ============================================================
# 3. 랙 랜덤 배치 좌표 생성
# ============================================================

def sample_positions(count):

    positions = []

    for _ in range(1000):

        if len(positions) == count:
            return positions

        x = rng.uniform(*X_RANGE)
        y = rng.uniform(*Y_RANGE)

        # 기존 랙과 겹치지 않도록 거리 확인
        valid = all(
            math.hypot(x - px, y - py)
            >= MIN_RACK_DISTANCE
            for px, py in positions
        )

        if valid:
            positions.append((x, y))

    raise RuntimeError(
        "Failed to find non-overlapping positions"
    )


# ============================================================
# 4. 검체 색상 및 개수 랜덤화
# ============================================================

def generate_tube_colors(mode):

    if mode == "empty":
        return []

    if mode == "red":
        return ["Red"] * rng.randint(1, 12)

    if mode == "blue":
        return ["Blue"] * rng.randint(1, 12)

    if mode == "one_mixed":

        count = rng.randint(2, 12)

        majority = rng.choice(["Red", "Blue"])

        minority = (
            "Blue" if majority == "Red" else "Red"
        )

        colors = (
            [majority] * (count - 1)
            + [minority]
        )

    elif mode == "mixed":

        count = rng.randint(2, 12)

        # 최소 두 종류가 존재하도록 설정
        colors = ["Red", "Blue"]

        colors += [
            rng.choice(["Red", "Blue"])
            for _ in range(count - 2)
        ]

    else:
        raise ValueError(mode)

    rng.shuffle(colors)

    return colors


# ============================================================
# 5. 검체 랙 생성 및 Semantic Label 설정
# ============================================================

def spawn_rack(stage, path, x, y, yaw, mode):

    parent = UsdGeom.Xform.Define(stage, path)

    asset_path = path + "/Asset"

    asset = stage.DefinePrim(asset_path, "Xform")

    success = asset.GetReferences().AddReference(
        str(RACK_USD),
        Sdf.Path("/LoadedTubeRack")
    )

    if not success:
        raise RuntimeError("Rack reference failed")

    rack_path = asset_path + "/Rack"
    rack = stage.GetPrimAtPath(rack_path)

    if not rack.IsValid():
        raise RuntimeError("Rack prim missing")

    # 원래 랙의 바닥 중심점 계산
    bounds = get_bounds(rack)
    center = bounds.GetMidpoint()
    size = bounds.GetSize()

    pivot = Gf.Vec3d(
        center[0],
        center[1],
        bounds.GetMin()[2]
    )

    # Z축 회전 적용
    matrix = Gf.Matrix4d(1.0)

    matrix.SetRotate(
        Gf.Rotation(
            Gf.Vec3d(0, 0, 1),
            yaw
        )
    )

    # 회전하더라도 랙 바닥 중심이 목표 위치에 오도록 보정
    rotated_pivot = matrix.TransformDir(pivot)

    target = Gf.Vec3d(x, y, TABLE_Z)

    matrix.SetTranslateOnly(
        target - rotated_pivot
    )

    parent.MakeMatrixXform().Set(matrix)

    # 랙 자체 라벨
    add_labels(
        rack,
        labels=["Rack"],
        instance_name="class"
    )

    expected = {
        rack_path: "rack"
    }

    # 전체 12개 검체 Prim 확보
    tubes = sorted(
        [
            p for p in asset.GetChildren()
            if p.GetName().startswith("Tube_")
        ],
        key=lambda p: p.GetName()
    )

    if len(tubes) != 12:
        raise RuntimeError("Expected 12 tube slots")

    # 모든 검체 숨기기
    for tube in tubes:
        UsdGeom.Imageable(tube).MakeInvisible()

    # 검체 색상 및 개수 결정
    colors = generate_tube_colors(mode)

    selected = rng.sample(
        tubes,
        len(colors)
    )

    slots = {
        tube.GetName(): None
        for tube in tubes
    }

    for tube, color in zip(selected, colors):

        UsdGeom.Imageable(tube).MakeVisible()

        cap_path = str(tube.GetPath()) + "/Cap"
        cap = stage.GetPrimAtPath(cap_path)

        if not cap.IsValid():
            raise RuntimeError(cap_path)

        # 실제 렌더링 색상 변경
        UsdGeom.Gprim(
            cap
        ).CreateDisplayColorAttr().Set(
            Vt.Vec3fArray([
                Gf.Vec3f(*COLORS[color])
            ])
        )

        # 색상과 Semantic Label을 동일하게 설정
        add_labels(
            cap,
            labels=[color],
            instance_name="class"
        )

        expected[cap_path] = color.lower()

        slots[tube.GetName()] = color

    unique_colors = sorted(set(colors))

    # 검수 정답 생성
    if len(colors) == 0:
        result = "EMPTY"

    elif len(unique_colors) == 1:
        result = "OK"

    else:
        result = "NO"

    # 실제 배치된 랙의 바닥 중심 재계산
    placed_bounds = get_bounds(rack)
    placed_center = placed_bounds.GetMidpoint()

    metadata = {
        "rack_path": rack_path,

        "mode": mode,

        "position": {
            "x": float(placed_center[0]),
            "y": float(placed_center[1]),
            "z": float(placed_bounds.GetMin()[2]),
        },

        "yaw_deg": yaw,

        "rack_size": [
            float(v) for v in size
        ],

        "tube_count": len(colors),
        "red_count": colors.count("Red"),
        "blue_count": colors.count("Blue"),

        "result": result,
        "slots": slots,
    }

    return metadata, expected


# ============================================================
# 6. 이미지 및 Bounding Box 검증
# ============================================================

def save_and_validate(
    frame_dir,
    rgb,
    bbox_data,
    racks,
    expected
):

    frame_dir.mkdir(
        parents=True,
        exist_ok=True
    )

    image = Image.fromarray(
        np.asarray(rgb)
    ).convert("RGB")

    image.save(frame_dir / "rgb.png")

    width, height = image.size

    preview = image.copy()
    draw = ImageDraw.Draw(preview)

    boxes = bbox_data["data"]
    info = bbox_data.get("info", {})

    labels = info.get("idToLabels", {})

    prim_paths = list(
        info.get("primPaths", [])
    )

    annotations = []
    errors = []
    actual = {}

    if (width, height) != RESOLUTION:
        errors.append("Resolution mismatch")

    if len(boxes) != len(prim_paths):
        errors.append("BBox and prim path count mismatch")

    # 객체별 Bounding Box 및 클래스 확인
    for box, prim_path in zip(boxes, prim_paths):

        prim_path = str(prim_path)

        semantic_id = int(box["semanticId"])

        label = labels.get(
            str(semantic_id),
            labels.get(semantic_id, {})
        )

        class_name = str(
            label.get("class", "unknown")
        ).lower()

        x1 = int(box["x_min"])
        y1 = int(box["y_min"])
        x2 = int(box["x_max"])
        y2 = int(box["y_max"])

        if not (
            0 <= x1 < x2 <= width
            and 0 <= y1 < y2 <= height
        ):
            errors.append(
                f"Invalid bbox: {prim_path}"
            )
            continue

        if prim_path in actual:
            errors.append(
                f"Duplicate bbox: {prim_path}"
            )

        actual[prim_path] = class_name

        if expected.get(prim_path) != class_name:
            errors.append(
                f"Unexpected class/path: "
                f"{prim_path} -> {class_name}"
            )

        color = PREVIEW_COLORS.get(
            class_name,
            (255, 255, 0)
        )

        draw.rectangle(
            (x1, y1, x2, y2),
            outline=color,
            width=2
        )

        draw.text(
            (x1, max(0, y1 - 13)),
            class_name,
            fill=color
        )

        annotations.append({
            "class": class_name,
            "prim_path": prim_path,
            "bbox": [x1, y1, x2, y2],
        })

    # 객체별 클래스와 개수가 정확한지 확인
    if actual != expected:
        errors.append("Expected labels do not match")

    annotation_map = {
        a["prim_path"]: a
        for a in annotations
    }

    # ========================================================
    # 7. 랙별 XY 좌표 및 검체 소속 검증
    # ========================================================

    for rack in racks:

        rack_path = rack["rack_path"]

        annotation = annotation_map.get(rack_path)

        if annotation is None:
            errors.append(
                f"Rack bbox missing: {rack_path}"
            )
            continue

        x1, y1, x2, y2 = annotation["bbox"]

        u = (x1 + x2) / 2.0
        v = (y1 + y2) / 2.0

        world_x = CAMERA_X - (
            v - height / 2.0
        ) * CAPTURE_HEIGHT / height

        world_y = CAMERA_Y - (
            u - width / 2.0
        ) * CAPTURE_WIDTH / width

        error_mm = 1000 * math.hypot(
            world_x - rack["position"]["x"],
            world_y - rack["position"]["y"]
        )

        rack["pixel_center"] = [u, v]
        rack["estimated_xy"] = [world_x, world_y]
        rack["xy_error_mm"] = error_mm

        if error_mm > 3.0:
            errors.append(
                f"XY error: {rack_path}: "
                f"{error_mm:.3f} mm"
            )

        # 해당 랙 소속 검체만 검사
        asset_path = rack_path.rsplit("/", 1)[0]

        tube_annotations = [
            a for a in annotations
            if a["prim_path"].startswith(
                asset_path + "/Tube_"
            )
        ]

        inside_count = 0

        for tube in tube_annotations:

            tx1, ty1, tx2, ty2 = tube["bbox"]

            tu = (tx1 + tx2) / 2
            tv = (ty1 + ty2) / 2

            if x1 <= tu <= x2 and y1 <= tv <= y2:
                inside_count += 1

        if inside_count != rack["tube_count"]:
            errors.append(
                f"Tube assignment mismatch: {rack_path}"
            )

        rack["tubes_inside"] = inside_count

    # ========================================================
    # 8. 결과 저장
    # ========================================================

    passed = len(errors) == 0

    metadata = {
        "camera_path": CAMERA_PATH,
        "resolution": [width, height],

        "rack_count": len(racks),
        "racks": racks,

        "expected_counts": dict(
            Counter(expected.values())
        ),

        "detected_counts": dict(
            Counter(actual.values())
        ),

        "annotations": annotations,

        "validation": "PASS" if passed else "FAIL",
        "errors": errors,
    }

    preview.save(frame_dir / "bbox_preview.png")

    np.save(
        frame_dir / "bounding_boxes.npy",
        boxes
    )

    (frame_dir / "ground_truth.json").write_text(
        json.dumps(
            metadata,
            ensure_ascii=False,
            indent=4
        ),
        encoding="utf-8"
    )

    return passed, metadata


# ============================================================
# 9. 전체 데이터 생성 루프
# ============================================================

async def generate_dataset():

    stage = omni.usd.get_context().get_stage()

    if stage is None:
        raise RuntimeError("No USD stage")

    if Path(stage.GetRootLayer().identifier).name != \
            "hospital_lobby_shared_reach.usda":

        raise RuntimeError("Open the final hospital USD")

    timeline = omni.timeline.get_timeline_interface()

    if not timeline.is_stopped():
        raise RuntimeError("Stop the simulation first")

    camera = UsdGeom.Camera.Get(
        stage,
        CAMERA_PATH
    )

    if not camera:
        raise RuntimeError("Camera not found")

    if not RACK_USD.is_file():
        raise FileNotFoundError(RACK_USD)

    # 현재 카메라 설정이 변경되었는지 확인
    if (
        camera.GetProjectionAttr().Get()
        != UsdGeom.Tokens.orthographic

        or abs(
            camera.GetHorizontalApertureAttr().Get()
            - 15.0
        ) > 0.0001

        or abs(
            camera.GetVerticalApertureAttr().Get()
            - 8.4375
        ) > 0.0001
    ):
        raise RuntimeError("Camera settings changed")

    matrix = UsdGeom.XformCache().GetLocalToWorldTransform(
        camera.GetPrim()
    )

    if (
        (matrix.ExtractTranslation()
         - Gf.Vec3d(1.55, 3.35, 5.75)).GetLength() > 0.0001

        or (matrix.TransformDir(Gf.Vec3d(1, 0, 0))
            - Gf.Vec3d(0, -1, 0)).GetLength() > 0.0001

        or (matrix.TransformDir(Gf.Vec3d(0, 1, 0))
            - Gf.Vec3d(1, 0, 0)).GetLength() > 0.0001

        or abs(camera.GetHorizontalApertureOffsetAttr().Get()) > 0.0001
        or abs(camera.GetVerticalApertureOffsetAttr().Get()) > 0.0001

        or UsdGeom.GetStageMetersPerUnit(stage) != 1.0
    ):
        raise RuntimeError("Camera transform or units changed")

    OUTPUT_DIR.mkdir(
        parents=True,
        exist_ok=True
    )

    session = stage.GetSessionLayer()

    rp = None
    rgb_annot = None
    bbox_annot = None

    pass_count = 0
    fail_count = 0

    class_counts = Counter()
    result_counts = Counter()
    frame_results = []

    run_error = None

    # 랙 개수별 데이터가 골고루 생성되도록 설정
    frame_counts = (
        [0] * 3
        + [1] * 9
        + [2] * 9
        + [3] * 9
    )

    rng.shuffle(frame_counts)

    mode_queue = []

    print("[OUTPUT]", OUTPUT_DIR)

    try:

        rep.orchestrator.set_capture_on_play(False)

        # 렌더링 자원은 한 번만 생성해서 재사용
        rp = rep.create.render_product(
            CAMERA_PATH,
            RESOLUTION,
            force_new=True,
            name="AI_DatasetCapture"
        )

        rgb_annot = (
            rep.AnnotatorRegistry.get_annotator("rgb")
        )

        bbox_annot = (
            rep.AnnotatorRegistry.get_annotator(
                "bounding_box_2d_tight"
            )
        )

        rgb_annot.attach(rp)
        bbox_annot.attach(rp)

        for frame_id in range(NUM_FRAMES):

            count = frame_counts[
                frame_id % len(frame_counts)
            ]

            positions = sample_positions(count)

            frame_path = (
                ROOT_PATH + f"/Frame_{frame_id:06d}"
            )

            racks = []
            expected = {}

            # 병원 원본 대신 Session Layer에서 작업
            with Usd.EditContext(stage, session):

                UsdGeom.Xform.Define(
                    stage,
                    frame_path
                )

                for index, (x, y) in enumerate(positions):

                    # 빈 랙, 단일 색상, 혼합 상황 균형 구성
                    if not mode_queue:
                        mode_queue = MODES.copy()
                        rng.shuffle(mode_queue)

                    mode = mode_queue.pop()

                    yaw = rng.uniform(0, 360)

                    path = (
                        frame_path
                        + f"/Rack_{index:02d}"
                    )

                    metadata, labels = spawn_rack(
                        stage,
                        path,
                        x,
                        y,
                        yaw,
                        mode
                    )

                    racks.append(metadata)
                    expected.update(labels)

            # RGB와 BBox 동시 촬영
            await rep.orchestrator.step_async(
                rt_subframes=8,
                delta_time=0.0
            )

            rgb = rgb_annot.get_data()
            bbox_data = bbox_annot.get_data()

            frame_dir = (
                OUTPUT_DIR
                / f"frame_{frame_id:06d}"
            )

            passed, metadata = save_and_validate(
                frame_dir,
                rgb,
                bbox_data,
                racks,
                expected
            )

            status = "PASS" if passed else "FAIL"

            if passed:
                pass_count += 1

                class_counts.update(
                    metadata["detected_counts"]
                )

                for rack in racks:
                    result_counts[rack["result"]] += 1

            else:
                fail_count += 1

            frame_results.append({
                "frame": frame_id,
                "status": status,
                "errors": metadata["errors"],
            })

            print(
                f"[{frame_id + 1}/{NUM_FRAMES}] "
                f"Racks={count}, "
                f"Tubes={sum(r['tube_count'] for r in racks)}, "
                f"{status}"
            )

            # 다음 프레임을 위해 현재 랙 제거
            with Usd.EditContext(stage, session):

                stage.RemovePrim(frame_path)

    except Exception:

        run_error = traceback.format_exc()
        print(run_error)

    finally:

        # ====================================================
        # 10. 렌더링 자원 및 임시 객체 제거
        # ====================================================

        try:

            if bbox_annot is not None and rp is not None:
                bbox_annot.detach(rp)

        finally:

            try:

                if rgb_annot is not None and rp is not None:
                    rgb_annot.detach(rp)

            finally:

                try:

                    if rp is not None:
                        rp.destroy()

                finally:

                    with Usd.EditContext(stage, session):

                        if stage.GetPrimAtPath(ROOT_PATH).IsValid():
                            stage.RemovePrim(ROOT_PATH)

                    # 생성 결과 요약 저장
                    summary = {
                        "requested_frames": NUM_FRAMES,
                        "completed_frames": pass_count + fail_count,

                        "pass": pass_count,
                        "fail": fail_count,

                        "class_counts": dict(class_counts),
                        "inspection_results": dict(result_counts),

                        "frames": frame_results,
                        "run_error": run_error,
                    }

                    (OUTPUT_DIR / "summary.json").write_text(
                        json.dumps(
                            summary,
                            ensure_ascii=False,
                            indent=4
                        ),
                        encoding="utf-8"
                    )

                    print("=" * 50)
                    print("PASS:", pass_count)
                    print("FAIL:", fail_count)
                    print("CLASSES:", dict(class_counts))
                    print("RESULTS:", dict(result_counts))
                    print("OUTPUT:", OUTPUT_DIR)
                    print("=" * 50)


# ============================================================
# 11. 실행 및 오류 로그 저장
# ============================================================

async def main():

    try:
        await generate_dataset()

    except Exception:

        error = traceback.format_exc()

        (Path.home() / "dataset_error.log").write_text(
            error,
            encoding="utf-8"
        )

        print(error)


asyncio.ensure_future(main())
