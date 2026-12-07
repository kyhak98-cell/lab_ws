
"""
검체 랙 랜덤화 기능

기능:
    1. 검체 뚜껑 색상 3종 변경
    2. 검체 개수 및 빈 슬롯 랜덤화
    3. 단일 종류 / 혼합 종류 생성
    4. OK / NO / EMPTY 정답 자동 생성
    5. 학습용 USD 및 JSON 저장

Isaac Sim 없이 usd-core로 실행 가능
"""

import argparse
import json
import random
import re
from pathlib import Path

from pxr import Usd, UsdGeom, UsdPhysics, Gf, Vt


# ============================================================
# 1. 경로 설정
# ============================================================

REPO_ROOT = Path(__file__).resolve().parents[3]
PROJECT_ROOT = Path(__file__).resolve().parents[1]

USD_PATH = (
    REPO_ROOT
    / "isaacpjt"
    / "specimen_lab"
    / "loaded-blood-tube-rack.usda"
)

OUTPUT_DIR = PROJECT_ROOT / "dataset_raw"


# ============================================================
# 2. 검체 색상 및 클래스 설정
# ============================================================

COLORS = {
    "Red": (0.9, 0.05, 0.05),
    "Blue": (0.05, 0.15, 0.9),
    "Green": (0.05, 0.8, 0.1),
}

CLASS_IDS = {
    "Red": 0,
    "Blue": 1,
    "Green": 2,
}

COLOR_NAMES = list(COLORS)


# ============================================================
# 3. 검체 Prim 검색
# ============================================================

def find_tubes(stage, root_path):

    root = stage.GetPrimAtPath(root_path)

    if not root.IsValid():
        raise RuntimeError(f"랙을 찾을 수 없음: {root_path}")

    tubes = []

    # Tube_1_1 ~ Tube_3_4 검색
    for prim in root.GetChildren():

        if re.fullmatch(r"Tube_\d+_\d+", prim.GetName()):

            cap_path = prim.GetPath().AppendChild("Cap")
            cap = stage.GetPrimAtPath(cap_path)

            if not cap.IsValid():
                raise RuntimeError(f"뚜껑 없음: {cap_path}")

            tubes.append(prim)

    tubes.sort(key=lambda prim: prim.GetName())

    if len(tubes) != 12:
        raise RuntimeError(
            f"예상 검체 수: 12개 / 실제: {len(tubes)}개"
        )

    return tubes


# ============================================================
# 4. 학습 데이터용 물리 연산 비활성화
# ============================================================

def disable_physics(stage, root_path):

    root = stage.GetPrimAtPath(root_path)

    for prim in Usd.PrimRange(root):

        # 중력 및 강체 운동 방지
        if prim.HasAPI(UsdPhysics.RigidBodyAPI):

            rigid_body = UsdPhysics.RigidBodyAPI(prim)
            rigid_body.CreateRigidBodyEnabledAttr(False)

        # 학습용 환경에서는 충돌 연산도 비활성화
        if prim.HasAPI(UsdPhysics.CollisionAPI):

            collision = UsdPhysics.CollisionAPI(prim)
            collision.CreateCollisionEnabledAttr(False)


# ============================================================
# 5. 검체 표시 / 숨김
# ============================================================

def set_tube_visibility(tube, visible):

    imageable = UsdGeom.Imageable(tube)

    if visible:
        imageable.MakeVisible()
    else:
        imageable.MakeInvisible()


# ============================================================
# 6. 검체 뚜껑 색상 변경
# ============================================================

def set_cap_color(stage, tube, color_name):

    cap_path = tube.GetPath().AppendChild("Cap")
    cap = stage.GetPrimAtPath(cap_path)

    rgb = COLORS[color_name]

    # 뚜껑의 displayColor 속성 변경
    gprim = UsdGeom.Gprim(cap)

    gprim.CreateDisplayColorAttr().Set(
        Vt.Vec3fArray([Gf.Vec3f(*rgb)])
    )


# ============================================================
# 7. 검체 종류 조합 생성
# ============================================================

def generate_colors(count, mode, rng):

    if mode == "empty":
        return []

    if mode == "single":

        # 모든 검체에 동일한 색상 지정
        color = rng.choice(COLOR_NAMES)
        return [color] * count

    if mode == "one":

        # 다른 종류의 검체를 정확히 1개만 혼합
        base = rng.choice(COLOR_NAMES)

        other = rng.choice([
            color for color in COLOR_NAMES
            if color != base
        ])

        colors = [base] * (count - 1) + [other]

        rng.shuffle(colors)
        return colors

    if mode == "mixed":

        # 최소 2가지 종류가 존재하도록 보장
        colors = rng.sample(COLOR_NAMES, 2)

        colors += [
            rng.choice(COLOR_NAMES)
            for _ in range(count - 2)
        ]

        rng.shuffle(colors)
        return colors

    raise ValueError(f"지원하지 않는 모드: {mode}")


# ============================================================
# 8. 검체 랜덤 배치
# ============================================================

def randomize_rack(stage, root_path, count, mode, rng):

    tubes = find_tubes(stage, root_path)

    if mode == "empty" and count != 0:
        raise ValueError("empty 모드는 count=0이어야 합니다.")

    if mode == "single" and not 1 <= count <= 12:
        raise ValueError("single 모드는 1~12개가 필요합니다.")

    if mode in ("mixed", "one") and not 2 <= count <= 12:
        raise ValueError("혼합 모드는 최소 2개가 필요합니다.")

    # 모든 검체를 우선 숨김
    for tube in tubes:
        set_tube_visibility(tube, False)

    # 사용할 슬롯을 무작위로 선택
    selected = rng.sample(tubes, count)

    colors = generate_colors(count, mode, rng)

    occupied_slots = {}

    for tube, color in zip(selected, colors):

        set_tube_visibility(tube, True)
        set_cap_color(stage, tube, color)

        occupied_slots[tube.GetName()] = {
            "color": color,
            "class_id": CLASS_IDS[color],
            "cap_path": str(
                tube.GetPath().AppendChild("Cap")
            ),
        }

    # 전체 슬롯 정보 기록
    slots = {
        tube.GetName(): occupied_slots.get(tube.GetName())
        for tube in tubes
    }

    unique_colors = sorted(set(colors))

    # 혼합 여부 정답 생성
    if count == 0:
        result = "EMPTY"
    elif len(unique_colors) == 1:
        result = "OK"
    else:
        result = "NO"

    return {
        "mode": mode,
        "tube_count": count,
        "empty_count": len(tubes) - count,
        "unique_colors": unique_colors,
        "result": result,
        "slots": slots,
    }


# ============================================================
# 9. 메인 실행
# ============================================================

def main():

    parser = argparse.ArgumentParser()

    parser.add_argument(
        "--mode",
        choices=["single", "mixed", "one", "empty"],
        default="mixed",
    )

    parser.add_argument(
        "--count",
        type=int,
        default=None,
    )

    parser.add_argument(
        "--seed",
        type=int,
        default=42,
    )

    args = parser.parse_args()

    rng = random.Random(args.seed)

    count = args.count

    # 검체 개수를 입력하지 않으면 랜덤 결정
    if count is None:

        if args.mode == "empty":
            count = 0

        elif args.mode == "single":
            count = rng.randint(1, 12)

        else:
            count = rng.randint(2, 12)

    if not USD_PATH.is_file():
        raise FileNotFoundError(USD_PATH)

    stage = Usd.Stage.Open(str(USD_PATH))

    if not stage:
        raise RuntimeError("USD 로딩 실패")

    # 원본 USDA 보호: 수정 사항은 Session Layer에 기록
    stage.SetEditTarget(
        Usd.EditTarget(stage.GetSessionLayer())
    )

    root_path = "/LoadedTubeRack"

    disable_physics(stage, root_path)

    result = randomize_rack(
        stage,
        root_path,
        count,
        args.mode,
        rng,
    )

    result["seed"] = args.seed

    # 결과 출력
    print("=" * 60)
    print("[검체 랜덤화 결과]")
    print("=" * 60)

    print("Mode:", args.mode)
    print("Seed:", args.seed)
    print("검체 개수:", result["tube_count"])
    print("빈 슬롯:", result["empty_count"])
    print("검체 종류:", result["unique_colors"])
    print("최종 판정:", result["result"])

    print("\n[검체 랙 배치]")

    for row in range(1, 4):

        row_values = []

        for col in range(1, 5):

            slot = result["slots"][f"Tube_{row}_{col}"]

            name = slot["color"] if slot else "EMPTY"
            row_values.append(f"{name:^8}")

        print(" | ".join(row_values))

    # 원본과 별도로 학습용 파일 저장
    OUTPUT_DIR.mkdir(parents=True, exist_ok=True)

    filename = (
        f"rack_{args.mode}_{count}_seed{args.seed}"
    )

    usd_output = OUTPUT_DIR / f"{filename}.usda"
    json_output = OUTPUT_DIR / f"{filename}.json"

    # Session Layer 변경 사항을 포함한 USD 저장
    if not stage.Flatten().Export(str(usd_output)):
        raise RuntimeError("USD 저장 실패")

    with json_output.open("w", encoding="utf-8") as f:

        json.dump(
            result,
            f,
            ensure_ascii=False,
            indent=4,
        )

    print("\n[저장 완료]")
    print("USD:", usd_output)
    print("JSON:", json_output)


if __name__ == "__main__":
    main()
