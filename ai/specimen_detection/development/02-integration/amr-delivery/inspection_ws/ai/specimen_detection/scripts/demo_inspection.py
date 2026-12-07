
"""
검체 자동 검수 AI 통합 데모

rack_all_angles.pt : 검체 랙 탐지
tube_all_angles.pt : Red / Blue 검체 탐지

기능:
    - 다중 검체 랙 탐지
    - 랙별 Crop 및 검체 탐지
    - 검체 색상별 개수 확인
    - 혼합 여부 판별
    - 픽셀 좌표를 월드 좌표로 변환
    - 결과 이미지 및 JSON 저장
"""

import argparse
import json
import math
import time

from pathlib import Path
from datetime import datetime

import cv2
from ultralytics import YOLO


# ============================================================
# 1. 기본 설정
# ============================================================

PROJECT = Path(__file__).resolve().parents[1]

RACK_WEIGHT = PROJECT / "weights/rack_all_angles.pt"
TUBE_WEIGHT = PROJECT / "weights/tube_all_angles.pt"

TEST_DIR = (
    PROJECT
    / "dataset/20261127_165153_247081"
    / "rack_detection/images/test"
)

OUTPUT_DIR = (
    PROJECT / "runs/inspection_demo"
    / datetime.now().strftime("%Y%m%d_%H%M%S_%f")
)

RACK_CONF = 0.5
TUBE_CONF = 0.5
TUBE_LOW_CONF = 0.25

CROP_PADDING = 8

# OpenCV 색상은 BGR 순서
RED = (0, 0, 255)
BLUE = (255, 0, 0)
YELLOW = (0, 220, 255)

# 검증 완료된 CollectionCCTV 설정
CAMERA_X = 1.55
CAMERA_Y = 3.35

CAPTURE_WIDTH = 1.5
CAPTURE_HEIGHT = 0.84375

TABLE_Z = 0.752


# ============================================================
# 2. 픽셀 좌표 -> 월드 좌표 변환
# ============================================================

def pixel_to_world(u, v, width, height):

    # 기존 검수 카메라 해상도 확인
    if (width, height) != (1280, 720):
        return None

    world_x = CAMERA_X - (
        v - height / 2
    ) * CAPTURE_HEIGHT / height

    world_y = CAMERA_Y - (
        u - width / 2
    ) * CAPTURE_WIDTH / width

    return {
        "x": round(world_x, 6),
        "y": round(world_y, 6),
        "z": TABLE_Z,
    }


# ============================================================
# 3. 검수 결과 판별
# ============================================================

def inspect_result(red_count, blue_count, uncertain):

    # 랙 간 소속이 모호하거나 신뢰도가 낮은 경우
    if uncertain:
        return "UNKNOWN"

    # 두 가지 색상이 확인된 경우
    if red_count > 0 and blue_count > 0:
        return "NO"

    # 검체를 탐지하지 못한 경우
    # 실제 빈 랙인지는 별도 점유 확인 필요
    if red_count + blue_count == 0:
        return "UNKNOWN"

    # 단일 색상으로 탐지된 경우
    # 누락된 검체가 있을 수 있으므로 후보로 표시
    return "OK_CANDIDATE"


# ============================================================
# 4. 이미지 한 장에 대한 통합 추론
# ============================================================

def inspect_image(image_path, rack_model, tube_model):

    image = cv2.imread(str(image_path))

    if image is None:
        raise RuntimeError(f"Cannot read: {image_path}")

    height, width = image.shape[:2]

    preview = image.copy()

    start = time.perf_counter()

    # --------------------------------------------------------
    # 4-1. 전체 화면에서 검체 랙 탐지
    # --------------------------------------------------------

    rack_result = rack_model.predict(
        source=image,
        imgsz=1280,
        conf=RACK_CONF,
        device=0,
        verbose=False
    )[0]

    rack_boxes = []

    for box in rack_result.boxes:

        x1, y1, x2, y2 = box.xyxy[0].tolist()

        rack_boxes.append((
            max(0, math.floor(x1)),
            max(0, math.floor(y1)),
            min(width, math.ceil(x2)),
            min(height, math.ceil(y2)),
            float(box.conf.item()),
        ))

    # 화면상 왼쪽부터 랙 번호 부여
    rack_boxes.sort(key=lambda b: b[0])

    results = []

    # --------------------------------------------------------
    # 4-2. 탐지된 랙별 반복 처리
    # --------------------------------------------------------

    for rack_id, rack_box in enumerate(rack_boxes, start=1):

        x1, y1, x2, y2, rack_conf = rack_box

        # 학습 데이터와 동일하게 Crop 여유 영역 적용
        cx1 = max(0, x1 - CROP_PADDING)
        cy1 = max(0, y1 - CROP_PADDING)

        cx2 = min(width, x2 + CROP_PADDING)
        cy2 = min(height, y2 + CROP_PADDING)

        crop = image[cy1:cy2, cx1:cx2]

        if crop.size == 0:
            continue

        # ----------------------------------------------------
        # 4-3. 검체 탐지
        # ----------------------------------------------------

        tube_result = tube_model.predict(
            source=crop,
            imgsz=320,
            conf=TUBE_LOW_CONF,
            device=0,
            verbose=False
        )[0]

        red_count = 0
        blue_count = 0
        uncertain = False
        tubes = []

        for box in tube_result.boxes:

            class_id = int(box.cls.item())
            confidence = float(box.conf.item())

            class_name = str(
                tube_model.names[class_id]
            ).lower()

            tx1, ty1, tx2, ty2 = box.xyxy[0].tolist()

            # Crop 좌표를 원본 이미지 좌표로 변환
            tx1 = round(tx1 + cx1)
            ty1 = round(ty1 + cy1)

            tx2 = round(tx2 + cx1)
            ty2 = round(ty2 + cy1)

            tu = (tx1 + tx2) / 2
            tv = (ty1 + ty2) / 2

            # 현재 랙 영역 밖의 검체는 제외
            if not (x1 <= tu <= x2 and y1 <= tv <= y2):
                continue

            # 두 개 이상의 랙 영역에 속하면 소속 불확실
            owners = sum(
                bx1 <= tu <= bx2 and by1 <= tv <= by2
                for bx1, by1, bx2, by2, _ in rack_boxes
            )

            if owners > 1:
                uncertain = True
                continue

            if confidence < TUBE_CONF:
                uncertain = True
                continue

            if class_name == "red":

                red_count += 1
                color = RED

            elif class_name == "blue":

                blue_count += 1
                color = BLUE

            else:
                uncertain = True
                continue

            # 개별 검체 Bounding Box 표시
            cv2.rectangle(
                preview,
                (tx1, ty1),
                (tx2, ty2),
                color,
                1
            )

            tubes.append({
                "class": class_name,
                "confidence": round(confidence, 4),
                "bbox": [tx1, ty1, tx2, ty2],
            })

        # 랙 최대 수용량 초과 시 불확실 처리
        if red_count + blue_count > 12:
            uncertain = True

        # ----------------------------------------------------
        # 4-4. 검수 결과 계산
        # ----------------------------------------------------

        result = inspect_result(
            red_count,
            blue_count,
            uncertain
        )

        u = (x1 + x2) / 2
        v = (y1 + y2) / 2

        world_position = pixel_to_world(
            u, v, width, height
        )

        rack_color = RED if result == "NO" else YELLOW

        # 랙 Bounding Box 표시
        cv2.rectangle(
            preview,
            (x1, y1),
            (x2, y2),
            rack_color,
            2
        )

        label = f"R{rack_id}: {result}"
        count_label = f"Red:{red_count} Blue:{blue_count}"

        cv2.putText(
            preview, label,
            (x1, max(15, y1 - 22)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.45, rack_color, 1,
            cv2.LINE_AA
        )

        cv2.putText(
            preview, count_label,
            (x1, max(30, y1 - 7)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.45, rack_color, 1,
            cv2.LINE_AA
        )

        # 월드 좌표 표시
        if world_position is not None:

            position_label = (
                f"X:{world_position['x']:.3f} "
                f"Y:{world_position['y']:.3f}"
            )

            cv2.putText(
                preview,
                position_label,
                (x1, min(height - 5, y2 + 17)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.4, rack_color, 1,
                cv2.LINE_AA
            )

        results.append({
            "rack_id": rack_id,
            "rack_confidence": round(rack_conf, 4),
            "bbox": [x1, y1, x2, y2],
            "red_count": red_count,
            "blue_count": blue_count,
            "total_count": red_count + blue_count,
            "pixel_center": [u, v],
            "world_position": world_position,
            "yaw_deg": None,
            "result": result,
            "tubes": tubes,
        })

    # 모델 추론 및 결과 처리 시간
    elapsed = (
        time.perf_counter() - start
    ) * 1000

    # --------------------------------------------------------
    # 4-5. 최종 결과 화면 표시
    # --------------------------------------------------------

    mixed_count = sum(
        r["result"] == "NO"
        for r in results
    )

    single_count = sum(
        r["result"] == "OK_CANDIDATE"
        for r in results
    )

    unknown_count = sum(
        r["result"] == "UNKNOWN"
        for r in results
    )

    cv2.rectangle(
        preview,
        (0, 0),
        (width, 38),
        (25, 25, 25),
        -1
    )

    summary_text = (
        f"Racks: {len(results)} | "
        f"Mixed: {mixed_count} | "
        f"Single: {single_count} | "
        f"Unknown: {unknown_count} | "
        f"Time: {elapsed:.1f} ms"
    )

    cv2.putText(
        preview,
        summary_text,
        (10, 25),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.6,
        (255, 255, 255),
        1,
        cv2.LINE_AA
    )

    metadata = {
        "image": image_path.name,
        "rack_count": len(results),
        "mixed_count": mixed_count,
        "single_color_candidates": single_count,
        "unknown_count": unknown_count,
        "processing_ms": round(elapsed, 2),
        "racks": results,
    }

    return preview, metadata


# ============================================================
# 5. 실행
# ============================================================

def main():

    parser = argparse.ArgumentParser()

    parser.add_argument(
        "--source",
        type=Path,
        default=TEST_DIR
    )

    args = parser.parse_args()

    # 이미지 한 장 또는 폴더 전체 입력 지원
    if args.source.is_file():
        images = [args.source]

    else:
        images = sorted(args.source.glob("*.png"))

    if not images:
        raise RuntimeError("No input images")

    # 모델 로딩
    print("[LOAD] Rack model")
    rack_model = YOLO(str(RACK_WEIGHT))

    print("[LOAD] Tube model")
    tube_model = YOLO(str(TUBE_WEIGHT))

    OUTPUT_DIR.mkdir(
        parents=True,
        exist_ok=True
    )

    all_results = []

    for index, image_path in enumerate(images, start=1):

        preview, result = inspect_image(
            image_path,
            rack_model,
            tube_model
        )

        # 결과 이미지 저장
        image_output = (
            OUTPUT_DIR
            / f"{image_path.stem}_result.png"
        )

        if not cv2.imwrite(str(image_output), preview):
            raise RuntimeError(f"Save failed: {image_output}")

        # 이미지별 검수 JSON 저장
        json_output = (
            OUTPUT_DIR
            / f"{image_path.stem}_result.json"
        )

        json_output.write_text(
            json.dumps(result, indent=4),
            encoding="utf-8"
        )

        all_results.append(result)

        print(
            f"[{index}/{len(images)}] "
            f"{image_path.name} | "
            f"Racks={result['rack_count']} | "
            f"Mixed={result['mixed_count']} | "
            f"Time={result['processing_ms']}ms"
        )

    # 첫 번째 이미지의 초기 GPU 준비 시간은 평균에서 제외
    steady_results = all_results[1:] or all_results

    average_time = sum(
        r["processing_ms"]
        for r in steady_results
    ) / len(steady_results)

    summary = {
        "images": len(all_results),
        "total_racks": sum(
            r["rack_count"] for r in all_results
        ),
        "total_mixed": sum(
            r["mixed_count"] for r in all_results
        ),
        "total_single_candidates": sum(
            r["single_color_candidates"]
            for r in all_results
        ),
        "total_unknown": sum(
            r["unknown_count"] for r in all_results
        ),
        "average_processing_ms": round(average_time, 2),
        "results": all_results,
    }

    (OUTPUT_DIR / "summary.json").write_text(
        json.dumps(summary, indent=4),
        encoding="utf-8"
    )

    print("=" * 50)
    print("[SUCCESS] Inspection demo finished")
    print("Images:", len(all_results))
    print("Racks:", summary["total_racks"])
    print("Mixed:", summary["total_mixed"])
    print("Average time:", average_time, "ms")
    print("Output:", OUTPUT_DIR)


if __name__ == "__main__":
    main()
