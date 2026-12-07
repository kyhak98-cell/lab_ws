
"""
검체 랙 회전 방향 추정 및 검증

기능:
    1. 기존 YOLO 랙 탐지 결과 불러오기
    2. 원본 이미지에서 랙 영역 Crop
    3. 밝기 기반 랙 외곽선 추출
    4. minAreaRect 회전 직사각형 계산
    5. 이미지 방향을 World Yaw로 변환
    6. Ground Truth와 각도 비교
    7. 결과 이미지 및 JSON 저장

기존 PT 모델 재학습 불필요
Isaac Sim 실행 불필요
"""

import json
import math
import time

from pathlib import Path
from datetime import datetime

import cv2
import numpy as np


# ============================================================
# 1. 기본 설정
# ============================================================

PROJECT = Path(__file__).resolve().parents[1]

DATASET_ID = "20261127_165153_247081"

DATASET = PROJECT / "dataset" / DATASET_ID

RAW_DIR = (
    PROJECT
    / "dataset_raw/hospital_dataset"
    / DATASET_ID
)

TEST_DIR = (
    DATASET
    / "rack_detection/images/test"
)

DEMO_DIR = PROJECT / "runs/inspection_demo"

OUTPUT_DIR = (
    PROJECT / "runs/yaw_demo"
    / datetime.now().strftime("%Y%m%d_%H%M%S_%f")
)

# 기존 카메라 해상도 및 촬영 범위
IMAGE_WIDTH = 1280
IMAGE_HEIGHT = 720

CAPTURE_WIDTH = 1.5
CAPTURE_HEIGHT = 0.84375

M_PER_PIXEL_U = CAPTURE_WIDTH / IMAGE_WIDTH
M_PER_PIXEL_V = CAPTURE_HEIGHT / IMAGE_HEIGHT

# 랙 실제 크기
RACK_LENGTH = 0.12
RACK_WIDTH = 0.08

EXPECTED_LONG_PX = RACK_LENGTH / M_PER_PIXEL_U
EXPECTED_SHORT_PX = RACK_WIDTH / M_PER_PIXEL_U

# 랙 외곽선이 잘리지 않도록 여유 영역 확보
CROP_PADDING = 8

# 여러 밝기 조건에서 외곽선 검출
THRESHOLDS = [140, 160, 180, 200, 220]

MIN_RECTANGULARITY = 0.80

# 예상 랙 크기 대비 허용 편차
SIZE_TOLERANCE = 0.25

# YOLO 중심과 외곽선 중심 간 최대 거리
MAX_CENTER_ERROR_PX = 8.0

# 밝기 조건별 각도 추정 결과의 허용 차이
MAX_ANGLE_DISAGREEMENT = 3.0

# 평가 목표
TARGET_ERROR_DEG = 3.0


# ============================================================
# 2. 각도 계산 함수
# ============================================================

def normalize_yaw(angle):

    # 직사각형 장축 방향이므로 180도 주기로 정규화
    return float(angle % 180.0)


def angular_error(a, b):

    # 179도와 1도의 차이는 178도가 아닌 2도
    return abs(
        (a - b + 90.0) % 180.0 - 90.0
    )


def image_vector_to_world_yaw(du, dv):

    # CollectionCCTV 좌표계 변환
    #
    # 이미지 오른쪽(+u) -> World -Y
    # 이미지 아래쪽(+v) -> World -X

    dx = -dv * M_PER_PIXEL_V
    dy = -du * M_PER_PIXEL_U

    angle = math.degrees(
        math.atan2(dy, dx)
    )

    return normalize_yaw(angle)


# ============================================================
# 3. 회전 직사각형의 장축 추출
# ============================================================

def get_long_axis(points):

    points = np.asarray(
        points,
        dtype=np.float32
    )

    # 인접한 꼭짓점 사이의 벡터
    edges = (
        np.roll(points, -1, axis=0)
        - points
    )

    lengths = np.linalg.norm(
        edges,
        axis=1
    )

    index = int(np.argmax(lengths))

    # 가장 긴 변을 랙의 장축으로 사용
    direction = edges[index]

    long_side = float(np.max(lengths))
    short_side = float(np.min(lengths))

    return direction, long_side, short_side


# ============================================================
# 4. 랙 회전각 추정
# ============================================================

def estimate_rack_yaw(image, bbox):

    height, width = image.shape[:2]

    # 현재 CollectionCCTV 전용
    if (width, height) != (IMAGE_WIDTH, IMAGE_HEIGHT):
        return None

    x1, y1, x2, y2 = map(int, bbox)

    yolo_center = np.array([
        (x1 + x2) / 2.0,
        (y1 + y2) / 2.0
    ])

    # YOLO Bounding Box 주변 Crop
    cx1 = max(0, x1 - CROP_PADDING)
    cy1 = max(0, y1 - CROP_PADDING)

    cx2 = min(width, x2 + CROP_PADDING)
    cy2 = min(height, y2 + CROP_PADDING)

    crop = image[cy1:cy2, cx1:cx2]

    if crop.size == 0:
        return None

    gray = cv2.cvtColor(
        crop,
        cv2.COLOR_BGR2GRAY
    )

    # 작은 노이즈 제거
    gray = cv2.GaussianBlur(
        gray,
        (3, 3),
        0
    )

    kernel = np.ones(
        (3, 3),
        np.uint8
    )

    candidates = []

    # ========================================================
    # 5. 여러 밝기 기준으로 랙 외곽선 검출
    # ========================================================

    for threshold in THRESHOLDS:

        # 밝은 랙은 흰색, 어두운 배경은 검은색
        _, mask = cv2.threshold(
            gray,
            threshold,
            255,
            cv2.THRESH_BINARY
        )

        # 외곽선의 작은 끊김 보완
        mask = cv2.morphologyEx(
            mask,
            cv2.MORPH_CLOSE,
            kernel
        )

        contours, _ = cv2.findContours(
            mask,
            cv2.RETR_EXTERNAL,
            cv2.CHAIN_APPROX_SIMPLE
        )

        threshold_candidates = []

        for contour in contours:

            area = cv2.contourArea(contour)

            if area < 1000:
                continue

            # 회전 직사각형 계산
            rect = cv2.minAreaRect(contour)

            points = cv2.boxPoints(rect)

            direction, long_side, short_side = (
                get_long_axis(points)
            )

            if short_side <= 0:
                continue

            # 실제 랙과 비슷한 크기인지 확인
            long_error = abs(
                long_side - EXPECTED_LONG_PX
            ) / EXPECTED_LONG_PX

            short_error = abs(
                short_side - EXPECTED_SHORT_PX
            ) / EXPECTED_SHORT_PX

            if (
                long_error > SIZE_TOLERANCE
                or short_error > SIZE_TOLERANCE
            ):
                continue

            # 랙의 직사각형 형태 확인
            rectangularity = (
                area / (long_side * short_side)
            )

            if rectangularity < MIN_RECTANGULARITY:
                continue

            # Crop 경계에서 잘린 객체 제외
            h, w = crop.shape[:2]

            if (
                points[:, 0].min() <= 0
                or points[:, 1].min() <= 0
                or points[:, 0].max() >= w - 1
                or points[:, 1].max() >= h - 1
            ):
                continue

            # Crop 좌표를 원본 이미지 좌표로 변환
            global_points = points + np.array(
                [cx1, cy1],
                dtype=np.float32
            )

            center = global_points.mean(axis=0)

            center_error = float(
                np.linalg.norm(
                    center - yolo_center
                )
            )

            if center_error > MAX_CENTER_ERROR_PX:
                continue

            yaw = image_vector_to_world_yaw(
                float(direction[0]),
                float(direction[1])
            )

            # 형상과 크기가 실제 랙에 가까울수록 높은 점수
            score = (
                rectangularity
                - long_error
                - short_error
                - center_error * 0.02
            )

            threshold_candidates.append({
                "yaw_deg": yaw,
                "points": global_points,
                "center": center,
                "direction": direction,
                "long_side_px": long_side,
                "short_side_px": short_side,
                "rectangularity": float(rectangularity),
                "threshold": threshold,
                "score": float(score),
            })

        # 밝기 기준당 가장 적합한 외곽선 하나만 사용
        if threshold_candidates:

            best = max(
                threshold_candidates,
                key=lambda c: c["score"]
            )

            candidates.append(best)

    # 최소 두 밝기 조건에서 랙 형태를 확인
    if len(candidates) < 2:
        return None

    # ========================================================
    # 6. 각도 추정 결과 일관성 확인
    # ========================================================

    best = max(
        candidates,
        key=lambda c: c["score"]
    )

    # 서로 다른 밝기 조건에서 각도가 일치해야 함
    disagreement = max(
        angular_error(
            c["yaw_deg"],
            best["yaw_deg"]
        )
        for c in candidates
    )

    if disagreement > MAX_ANGLE_DISAGREEMENT:
        return None

    best["angle_disagreement"] = disagreement
    best["candidate_count"] = len(candidates)

    return best


# ============================================================
# 7. 회전각 결과 시각화
# ============================================================

def draw_yaw(preview, rack, estimate, gt_yaw=None):

    x1, y1, x2, y2 = rack["bbox"]

    yellow = (0, 220, 255)
    green = (0, 255, 80)
    white = (255, 255, 255)

    cv2.rectangle(
        preview,
        (x1, y1),
        (x2, y2),
        yellow,
        1
    )

    if estimate is None:

        cv2.putText(
            preview,
            "YAW UNKNOWN",
            (x1, max(15, y1 - 10)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.45,
            yellow,
            1,
            cv2.LINE_AA
        )

        return

    points = np.round(
        estimate["points"]
    ).astype(np.int32)

    # 실제 회전 방향과 일치하는 회전 박스
    cv2.polylines(
        preview,
        [points],
        True,
        green,
        2
    )

    center = estimate["center"]

    direction = estimate["direction"].copy()

    direction /= np.linalg.norm(direction)

    half_length = (
        estimate["long_side_px"] / 2
    )

    p1 = center - direction * half_length
    p2 = center + direction * half_length

    # 앞뒤를 구분하지 않는 장축 방향선
    cv2.line(
        preview,
        tuple(np.round(p1).astype(int)),
        tuple(np.round(p2).astype(int)),
        green,
        2
    )

    cv2.circle(
        preview,
        tuple(np.round(center).astype(int)),
        3,
        green,
        -1
    )

    yaw = estimate["yaw_deg"]

    cv2.putText(
        preview,
        f"R{rack['rack_id']} Yaw: {yaw:.2f} deg",
        (x1, max(15, y1 - 22)),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.45,
        green,
        1,
        cv2.LINE_AA
    )

    # Ground Truth는 평가 화면에만 사용
    if gt_yaw is not None:

        error = angular_error(yaw, gt_yaw)

        cv2.putText(
            preview,
            f"GT:{gt_yaw:.2f} Err:{error:.2f}",
            (x1, min(preview.shape[0] - 5, y2 + 17)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.4,
            white,
            1,
            cv2.LINE_AA
        )


# ============================================================
# 8. 기존 통합 데모 결과 불러오기
# ============================================================

def load_demo_results():

    manifest = json.loads(
        (DATASET / "conversion_summary.json")
        .read_text()
    )

    expected_images = {
        f"{name}.png"
        for name in manifest["split_manifest"]["test"]
    }

    for path in sorted(
        DEMO_DIR.glob("*/summary.json"),
        reverse=True
    ):

        data = json.loads(path.read_text())

        actual_images = {
            frame["image"]
            for frame in data["results"]
        }

        if actual_images == expected_images:
            return data

    raise RuntimeError(
        "Matching test demo results not found"
    )


# ============================================================
# 9. 전체 Test 데이터 각도 평가
# ============================================================

def main():

    demo = load_demo_results()

    OUTPUT_DIR.mkdir(
        parents=True,
        exist_ok=True
    )

    total_gt = 0
    total_pred = 0
    matched = 0
    missed = 0
    estimated = 0

    errors = []
    processing_times = []
    all_results = []

    for frame in demo["results"]:

        name = frame["image"]

        image = cv2.imread(
            str(TEST_DIR / name)
        )

        if image is None:
            raise RuntimeError(
                f"Image not found: {name}"
            )

        preview = image.copy()

        gt_path = (
            RAW_DIR
            / Path(name).stem
            / "ground_truth.json"
        )

        gt = json.loads(
            gt_path.read_text()
        )

        gt_racks = gt["racks"].copy()

        total_gt += len(gt_racks)
        total_pred += len(frame["racks"])

        frame_results = []

        for rack in frame["racks"]:

            # 실제 각도 추정에는 이미지와 YOLO 박스만 사용
            start = time.perf_counter()

            estimate = estimate_rack_yaw(
                image,
                rack["bbox"]
            )

            elapsed = (
                time.perf_counter() - start
            ) * 1000

            processing_times.append(elapsed)

            # ================================================
            # Ground Truth 매칭 (평가 전용)
            # ================================================

            def distance(g):

                return 1000 * math.hypot(
                    rack["world_position"]["x"]
                    - g["position"]["x"],

                    rack["world_position"]["y"]
                    - g["position"]["y"]
                )

            matched_gt = None
            gt_yaw = None

            if gt_racks:

                nearest = min(
                    gt_racks,
                    key=distance
                )

                if distance(nearest) <= 30:

                    matched_gt = nearest

                    gt_racks.remove(nearest)

                    gt_yaw = normalize_yaw(
                        nearest["yaw_deg"]
                    )

                    matched += 1

            yaw = None
            error = None

            if estimate is not None:

                estimated += 1

                yaw = estimate["yaw_deg"]

                if gt_yaw is not None:

                    error = angular_error(
                        yaw,
                        gt_yaw
                    )

                    errors.append(error)

            # 결과 상태
            if estimate is None:
                status = "UNKNOWN"

            elif matched_gt is None:
                status = "UNMATCHED"

            elif error <= TARGET_ERROR_DEG:
                status = "PASS"

            else:
                status = "FAIL"

            draw_yaw(
                preview,
                rack,
                estimate,
                gt_yaw
            )

            result = {
                "rack_id": rack["rack_id"],
                "world_position": rack["world_position"],

                "yaw_deg": yaw,
                "gt_yaw_deg": gt_yaw,
                "error_deg": error,

                "yaw_valid": estimate is not None,
                "status": status,
                "processing_ms": round(elapsed, 3),

                "rectangularity": (
                    estimate["rectangularity"]
                    if estimate is not None
                    else None
                ),
            }

            frame_results.append(result)

            error_text = (
                f"{error:.3f} deg"
                if error is not None
                else "N/A"
            )

            print(
                f"[{name}] "
                f"R{rack['rack_id']} "
                f"{status} | "
                f"Error={error_text}"
            )

        missed += len(gt_racks)

        output = (
            OUTPUT_DIR
            / f"{Path(name).stem}_yaw.png"
        )

        if not cv2.imwrite(str(output), preview):
            raise RuntimeError(
                f"Save failed: {output}"
            )

        all_results.append({
            "image": name,
            "racks": frame_results,
        })

    # ========================================================
    # 10. 최종 평가 결과
    # ========================================================

    within_1 = sum(e <= 1 for e in errors)
    within_3 = sum(e <= 3 for e in errors)
    within_5 = sum(e <= 5 for e in errors)

    summary = {
        "images": len(demo["results"]),
        "ground_truth_racks": total_gt,
        "detected_racks": total_pred,
        "matched_racks": matched,
        "missed_racks": missed,

        "estimated_yaw": estimated,
        "evaluated_yaw": len(errors),
        "unknown_yaw": total_pred - estimated,

        "mean_yaw_error_deg": (
            round(float(np.mean(errors)), 4)
            if errors else None
        ),

        "max_yaw_error_deg": (
            round(float(np.max(errors)), 4)
            if errors else None
        ),

        "within_1_deg": within_1,
        "within_3_deg": within_3,
        "within_5_deg": within_5,

        # UNKNOWN 및 누락도 성공으로 계산하지 않음
        "success_rate_3_deg": (
            round(within_3 / total_gt * 100, 2)
            if total_gt else None
        ),

        "average_processing_ms": (
            round(float(np.mean(processing_times)), 3)
            if processing_times else None
        ),

        "results": all_results,
    }

    (OUTPUT_DIR / "summary.json").write_text(
        json.dumps(summary, indent=4),
        encoding="utf-8"
    )

    print("\n" + "=" * 50)
    print("===== RACK YAW TEST =====")

    for key, value in summary.items():

        if key != "results":
            print(f"{key}: {value}")

    print("OUTPUT:", OUTPUT_DIR)
    print("=" * 50)


if __name__ == "__main__":
    main()
