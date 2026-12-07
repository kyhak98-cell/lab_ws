"""Synthetic one-minute dashboard scenario, independent of ROS and SQLite."""
from datetime import datetime, timedelta, timezone
from math import atan2, degrees, dist
from qr_demo_data import RESULTS

STAGES = (
    ("sorting", "분류 중", "채혈·분류실", "공급 랙 재촬영 및 배송 랙 분류 시작"),
    ("loaded", "AMR 적재 완료", "채혈·분류실", "AMR 정차 확인 후 적재 및 집게팔 퇴피"),
    ("transporting", "검사실 A로 운반 중", "AMR 통로", "AMR 출발"),
    ("inspecting", "검사 중", "검사실 A · 작업 책상", "AMR 도착·정차 및 작업 책상 하역. 튜브 3개 검사·복귀"),
    ("awaiting_placement", "최종 배치 대기", "검사실 A · 작업 책상", "모든 튜브 검사 완료 및 원래 슬롯 복귀"),
    ("completed", "배치 완료", "검사실 A · 완료 랙 책상", "완료 랙을 다른 책상에 배치"),
)

CYCLE = 48
MILESTONES = (0, 6, 12, 28, 36, 42)
ROUTE = ((87, 70), (180, 70), (195, 45), (240, 40))


def route_for_cycle(cycle):
    return ROUTE if RESULTS[cycle % len(RESULTS)][0] == "A" else tuple((x,140-y) for x,y in ROUTE)


def amr_at(stage, elapsed, route=ROUTE, exam_type="A"):
    position = route[0] if stage < 2 else route[-1]
    heading = 0 if stage <= 2 else 170
    path = []
    if stage == 2:
        lengths = [dist(start, end) for start, end in zip(route, route[1:])]
        travel = (elapsed - MILESTONES[2]) / (MILESTONES[3] - MILESTONES[2]) * sum(lengths)
        for index, length in enumerate(lengths):
            if travel < length:
                start, end = route[index:index + 2]
                position = tuple(a + (b - a) * travel / length for a, b in zip(start, end))
                heading = degrees(atan2(end[1] - start[1], end[0] - start[0]))
                path = [position, *route[index + 1:]]
                break
            travel -= length
    return {
        "status": "시연 · AMR 이동 중" if stage == 2 else "시연 · AMR 정차",
        "robot": {"point": position, "heading": heading},
        "path": path,
        "destination": f"검사실 {exam_type}" if path else None,
    }


def demo_snapshot(stages, elapsed, cycle_offset=0):
    cycle, point = divmod(max(0, elapsed), CYCLE)
    cycle = int(cycle) + cycle_offset
    exam_type = RESULTS[cycle % len(RESULTS)][0]
    stages = tuple(tuple(s.replace('검사실 A', f'검사실 {exam_type}') for s in stage) for stage in stages)
    stage = max(index for index, start in enumerate(MILESTONES) if start <= point)
    kind, label, location, _ = stages[stage]
    start_time = datetime.now(timezone.utc) - timedelta(seconds=point)
    history = [
        {"kind": stages[index][0], "source": "demo", "message": stages[index][3],
         "received_at": (start_time + timedelta(seconds=MILESTONES[index])).isoformat(timespec="seconds")}
        for index in range(stage, max(-1, stage - 5), -1)
    ]
    state = {
        "id": int(cycle) + 1, "rack_id": "DEMO-024", "stage": stage, "status": kind,
        "label": label, "location": location,
    }
    return state, history, amr_at(stage, point, route_for_cycle(cycle), exam_type)
