"""
검체 혼합 여부 판별 모듈

기능:
    1. AI 객체 탐지 결과 입력
    2. Confidence 기준 검사
    3. 검체 종류별 개수 집계
    4. OK / NO / EMPTY / UNKNOWN 판정

Isaac Sim 및 ROS2 없이 독립적으로 실행 가능
"""

import math
from collections import Counter


# ============================================================
# 1. 기본 설정
# ============================================================

CLASS_NAMES = {
    0: "Red",
    1: "Blue",
    2: "Green",
}

MAX_TUBES = 12

# 초기 Confidence 기준값
CONF_THRESHOLD = 0.5


# ============================================================
# 2. 검체 혼합 여부 판별
# ============================================================

def check_mixed(
    detections,
    conf_threshold=CONF_THRESHOLD,
    rack_detected=True,
    expected_count=None,
):

    """
    Parameters
    ----------
    detections : list
        YOLO 객체 탐지 결과

        예시:
        [
            {"class_id": 0, "confidence": 0.95},
            {"class_id": 1, "confidence": 0.92},
        ]

    conf_threshold : float
        최소 Confidence 기준

    rack_detected : bool
        검체 랙이 정상적으로 탐지되었는지 여부

    expected_count : int or None
        독립적으로 확인된 실제 검체 개수.
        확인되지 않았다면 None.

    Returns
    -------
    dict
        검체 종류별 개수 및 최종 검수 결과
    """

    counts = Counter({
        "Red": 0,
        "Blue": 0,
        "Green": 0,
    })

    uncertain_count = 0

    # ========================================================
    # 3. 탐지 결과 검사
    # ========================================================

    for detection in detections:

        class_id = detection["class_id"]
        confidence = detection["confidence"]

        # 정의되지 않은 클래스
        if class_id not in CLASS_NAMES:
            uncertain_count += 1
            continue

        # Confidence 유효성 및 신뢰도 확인
        if (
            not math.isfinite(confidence)
            or not 0 <= confidence <= 1
            or confidence < conf_threshold
        ):
            uncertain_count += 1
            continue

        color = CLASS_NAMES[class_id]
        counts[color] += 1

    # ========================================================
    # 4. 검체 개수 및 종류 집계
    # ========================================================

    total_count = sum(counts.values())

    unique_colors = [
        color
        for color, count in counts.items()
        if count > 0
    ]

    type_count = len(unique_colors)

    # ========================================================
    # 5. 최종 검수 판정
    # ========================================================

    if not rack_detected:

        result = "UNKNOWN"
        reason = "검체 랙 탐지 실패"

    elif total_count > MAX_TUBES:

        result = "UNKNOWN"
        reason = "최대 검체 개수 초과"

    elif expected_count is not None and not (
        0 <= expected_count <= MAX_TUBES
    ):

        result = "UNKNOWN"
        reason = "유효하지 않은 검체 개수 정보"

    elif (
        expected_count is not None
        and total_count > expected_count
    ):

        result = "UNKNOWN"
        reason = "확인된 검체 개수보다 탐지 결과가 많음"

    elif type_count >= 2:

        # 서로 다른 종류가 확인되면 혼합 검체
        result = "NO"
        reason = "서로 다른 종류의 검체 혼합"

    elif uncertain_count > 0:

        result = "UNKNOWN"
        reason = "신뢰도가 낮거나 알 수 없는 검체 존재"

    elif expected_count is None:

        result = "UNKNOWN"
        reason = "전체 검체 개수 확인 필요"

    elif total_count != expected_count:

        result = "UNKNOWN"
        reason = "실제 검체 개수와 탐지 개수 불일치"

    elif total_count == 0:

        result = "EMPTY"
        reason = "비어 있는 검체 랙"

    else:

        result = "OK"
        reason = "단일 종류 검체 확인"

    # ========================================================
    # 6. 결과 반환
    # ========================================================

    return {
        "result": result,
        "reason": reason,

        "rack_detected": rack_detected,

        "total_count": total_count,
        "expected_count": expected_count,

        "red_count": counts["Red"],
        "blue_count": counts["Blue"],
        "green_count": counts["Green"],

        "type_count": type_count,
        "unique_colors": unique_colors,

        "uncertain_count": uncertain_count,
    }


# ============================================================
# 7. 독립 실행 테스트
# ============================================================

if __name__ == "__main__":

    import json

    # 빨강 11개 + 파랑 1개
    sample_detections = [
        {
            "class_id": 0,
            "confidence": 0.95,
        }
        for _ in range(11)
    ]

    sample_detections.append({
        "class_id": 1,
        "confidence": 0.92,
    })

    result = check_mixed(
        sample_detections,
        rack_detected=True,
        expected_count=12,
    )

    print(json.dumps(
        result,
        ensure_ascii=False,
        indent=4,
    ))
