"""Isolate changes to rack and tube weights on the fixed conveyor set."""
import json
from pathlib import Path
import shutil
import subprocess
import sys

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent


def run():
    capture, = sorted((ROOT / "03_컨베이어_위치별_검증/captures").glob("*/"))
    comparator = ROOT / "02_컨베이어_기존모델_비교/compare_pilot.py"
    old_tube = ROOT / "07_컨베이어_검체모델_미세조정/runs/conveyor_tube/weights/best.pt"
    new = ROOT / "12_새맵_랙검체_학습/weights"
    report = {}
    combinations = {
        "old_rack_old_tube": ROOT / "07_컨베이어_검체모델_미세조정/runs/conveyor_tube/frozen_18",
        "new_rack_new_tube": ROOT / "12_새맵_랙검체_학습/validation/ConveyorPickup",
    }
    for key, flags in {
        "new_rack_old_tube": ["--rack-weight", str(new / "rack_new_map.pt"), "--tube-weight", str(old_tube)],
        "old_rack_new_tube": ["--tube-weight", str(new / "tube_new_map.pt")],
    }.items():
        destination = HERE / "runs" / key
        subprocess.run([sys.executable, str(comparator), str(capture),
                        "--output", str(destination), *flags], check=True)
        combinations[key] = destination
    for key, folder in sorted(combinations.items()):
        stats = {"matched_results": 0, "unknown": 0, "failures": []}
        for f in json.loads((folder / "comparison.json").read_text()):
            c = f["expected_counts"]
            ex = "NO" if c.get("red") and c.get("blue") else "OK" if c.get("red") or c.get("blue") else "EMPTY"
            racks = f["racks"]
            stats["unknown"] += sum(r["unknown_count"] for r in racks)
            if len(racks) == 1 and racks[0]["result"] == ex and all(
                racks[0][name+"_count"] == c.get(name, 0) for name in ("red", "blue", "empty")
            ):
                stats["matched_results"] += 1
            else:
                stats["failures"].append({"image": f["image"], "racks": [
                    {"result": r["result"], "unknown_count": r["unknown_count"],
                     "unknown_slots": [s for s in r["slot_details"] if s["state"] == "UNKNOWN"]}
                    for r in racks]})
        report[key] = stats
        out = HERE / "evidence" / key
        out.mkdir(parents=True, exist_ok=True)
        for frame in ("y300_empty_yaw90", "y335_empty_yaw90"):
            filename = f"{frame}_overlay.png"
            shutil.copy2(folder / filename, out / filename)
        print(key, stats["matched_results"], stats["unknown"])
    (HERE / "comparison_summary.json").write_text(json.dumps(report, indent=2))
    

if __name__ == "__main__":
    run()
