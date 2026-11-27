
"""
검체 혼합 여부 판별 기능 자동 테스트

실행:
    python -m pytest tests/test_check_mixed.py -v
"""

from scripts.check_mixed import check_mixed


# 테스트용 탐지 데이터 생성
def make_detections(class_id, count, confidence=0.95):

    return [
        {
            "class_id": class_id,
            "confidence": confidence,
        }
        for _ in range(count)
    ]


# TEST 1: 빨강 검체 12개
def test_single_full():

    detections = make_detections(0, 12)

    result = check_mixed(
        detections,
        expected_count=12,
    )

    assert result["result"] == "OK"
    assert result["total_count"] == 12


# TEST 2: 파랑 검체 5개
def test_single_partial():

    detections = make_detections(1, 5)

    result = check_mixed(
        detections,
        expected_count=5,
    )

    assert result["result"] == "OK"


# TEST 3: 초록 검체 1개
def test_single_one():

    detections = make_detections(2, 1)

    result = check_mixed(
        detections,
        expected_count=1,
    )

    assert result["result"] == "OK"


# TEST 4: 다른 종류가 단 1개 혼합
def test_one_mixed():

    detections = (
        make_detections(0, 11)
        + make_detections(1, 1)
    )

    result = check_mixed(
        detections,
        expected_count=12,
    )

    assert result["result"] == "NO"


# TEST 5: 세 종류 혼합
def test_three_types():

    detections = (
        make_detections(0, 4)
        + make_detections(1, 4)
        + make_detections(2, 4)
    )

    result = check_mixed(
        detections,
        expected_count=12,
    )

    assert result["result"] == "NO"
    assert result["type_count"] == 3


# TEST 6: 실제 빈 랙 확인
def test_empty():

    result = check_mixed(
        [],
        expected_count=0,
    )

    assert result["result"] == "EMPTY"


# TEST 7: 낮은 Confidence
def test_low_confidence():

    detections = (
        make_detections(0, 11)
        + make_detections(1, 1, 0.2)
    )

    result = check_mixed(
        detections,
        expected_count=12,
    )

    assert result["result"] == "UNKNOWN"


# TEST 8: 검체 개수 초과
def test_over_capacity():

    detections = make_detections(0, 13)

    result = check_mixed(detections)

    assert result["result"] == "UNKNOWN"


# TEST 9: 랙 탐지 실패
def test_rack_not_detected():

    result = check_mixed(
        [],
        rack_detected=False,
    )

    assert result["result"] == "UNKNOWN"


# TEST 10: 빈 랙인지 확인할 수 없음
def test_no_detection():

    result = check_mixed([])

    assert result["result"] == "UNKNOWN"


# TEST 11: 검체 일부 누락
def test_missing_tube():

    detections = make_detections(0, 11)

    result = check_mixed(
        detections,
        expected_count=12,
    )

    assert result["result"] == "UNKNOWN"


# TEST 12: 전체 검체 개수 확인 불가
def test_unverified_count():

    detections = make_detections(0, 5)

    result = check_mixed(detections)

    assert result["result"] == "UNKNOWN"
