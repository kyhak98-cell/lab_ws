"""Capture a fresh rack-pose evaluation batch with edge placements."""
import json
from datetime import datetime
from pathlib import Path
import runpy

HERE = Path(__file__).resolve().parent
HELPER = (HERE.parents[1] / "객체탐지"
          / "01_컨베이어_기준데이터_수집/capture_conveyor_pilot.py")
POSITIONS = {
    "edge_near": (1.44, 2.50, .750),
    "edge_far": (1.76, 3.50, .750),
    "other_near": (1.69, 2.67, .750),
    "other_far": (1.51, 3.33, .750),
}
ANGLES = (18, 47, 80, 101, 213, 260)
CASES = {
    "empty_rack": {},
    "mixed": {"Tube_1_2": "blue", "Tube_2_1": "red",
              "Tube_2_3": "blue", "Tube_3_4": "red"},
}


async def capture_final_rack_check():
    import omni.usd

    stage = omni.usd.get_context().get_stage()
    if stage is None or "lab_ws_social_random_researchers_v5_black_belt" not in stage.GetRootLayer().identifier:
        raise RuntimeError("Open the black-belt scene first.")
    capture = runpy.run_path(str(HELPER))["capture"]
    out = HERE / "final_check_captures" / datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    await capture(positions=POSITIONS, cases=CASES, angles=ANGLES, output_root=out)
    frames = sorted(str(path.relative_to(out)) for path in out.glob("*/*.json"))
    if len(frames) != len(POSITIONS) * len(ANGLES) * len(CASES):
        raise RuntimeError("Incomplete final rack check")
    (out / "capture_manifest.json").write_text(json.dumps({"test": frames}, indent=2))
    print(f"FINAL_RACK_CAPTURE_DONE: {out}", flush=True)
