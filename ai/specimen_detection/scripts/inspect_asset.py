
"""
검체 랙 USD 모델 구조 분석

실행:
    python scripts/inspect_asset.py

Isaac Sim 실행 없이 usd-core를 이용해 분석한다.
"""

from pathlib import Path
from pxr import Usd, UsdGeom, UsdShade


# ============================================================
# 1. 저장소 및 USD 파일 경로 설정
# ============================================================

# PC가 바뀌더라도 동작하도록 상대 경로 사용
REPO_ROOT = Path(__file__).resolve().parents[3]

USD_PATH = (
    REPO_ROOT
    / "isaacpjt"
    / "specimen_lab"
    / "loaded-blood-tube-rack.usda"
)


# ============================================================
# 2. USD 파일 열기
# ============================================================

if not USD_PATH.is_file():
    raise FileNotFoundError(USD_PATH)

stage = Usd.Stage.Open(str(USD_PATH))

if stage is None:
    raise RuntimeError("USD 파일을 열 수 없습니다.")


# ============================================================
# 3. 기본 정보 출력
# ============================================================

print("=" * 70)
print("[USD 기본 정보]")
print("=" * 70)

print("파일 경로:", USD_PATH)
print("기준 단위:", UsdGeom.GetStageMetersPerUnit(stage))
print("Up Axis:", UsdGeom.GetStageUpAxis(stage))

default_prim = stage.GetDefaultPrim()

print(
    "Default Prim:",
    default_prim.GetPath() if default_prim else "없음"
)


# ============================================================
# 4. 전체 Prim 구조 분석
# ============================================================

print("\n" + "=" * 70)
print("[Prim 구조 분석]")
print("=" * 70)

tube_paths = []
cap_paths = []
body_paths = []


for prim in stage.Traverse():

    name = prim.GetName()
    path = str(prim.GetPath())
    prim_type = prim.GetTypeName()

    print(f"\n[PRIM] {path}")
    print(f"  Type: {prim_type}")

    # 위치 정보 확인
    translate = prim.GetAttribute("xformOp:translate")

    if translate and translate.HasAuthoredValueOpinion():
        print("  Translate:", translate.Get())

    # 색상 정보 확인
    color = prim.GetAttribute("primvars:displayColor")

    if color and color.HasAuthoredValueOpinion():
        print("  Display Color:", color.Get())

    # Material 연결 정보 확인
    if prim.IsA(UsdGeom.Gprim):
        material, _ = (
            UsdShade.MaterialBindingAPI(prim)
            .ComputeBoundMaterial()
        )

        if material:
            print("  Material:", material.GetPath())

    # 적용된 물리 및 기타 API 확인
    schemas = prim.GetAppliedSchemas()

    if schemas:
        print("  Applied Schemas:", schemas)

    # 이름을 기준으로 튜브 및 뚜껑 후보 수집
    lower_name = name.lower()

    if lower_name.startswith("tube_"):
        tube_paths.append(path)

    if "cap" in lower_name or "lid" in lower_name:
        cap_paths.append(path)

    if "body" in lower_name:
        body_paths.append(path)


# ============================================================
# 5. 분석 결과 요약
# ============================================================

print("\n" + "=" * 70)
print("[분석 결과 요약]")
print("=" * 70)

print(f"\n튜브 Prim 후보: {len(tube_paths)}개")

for path in tube_paths:
    print(" ", path)

print(f"\n뚜껑 Prim 후보: {len(cap_paths)}개")

for path in cap_paths:
    print(" ", path)

print(f"\n몸체 Prim 후보: {len(body_paths)}개")

for path in body_paths:
    print(" ", path)

print("\n[분석 완료]")
