"""Run both tube weights on each table's most recent completed capture."""
import argparse
import json
from pathlib import Path
import subprocess
import sys

HERE = Path(__file__).resolve().parent
COMPARE = HERE.parent / "02_컨베이어_기존모델_비교/compare_pilot.py"
BEST = HERE.parent / "07_컨베이어_검체모델_미세조정/runs/conveyor_tube/weights/best.pt"


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--workdir", type=Path, default=HERE)
    args = parser.parse_args()
    for camera in ("CollectionTable", "LabATable"):
        batches = sorted((args.workdir / "captures" / camera).glob("*/"))
        if not batches or len(list(batches[-1].glob("*.json"))) != 16:
            raise RuntimeError(f"Expected 16 completed captures for {camera}")
        capture = batches[-1]
        for name, model_args in (("original", []), ("conveyor", ["--tube-weight", str(BEST)])):
            output = args.workdir / "results" / camera / capture.name / name
            subprocess.run([sys.executable, str(COMPARE), str(capture), "--output", str(output),
                            *model_args], check=True)
            report = json.loads((output / "comparison.json").read_text())
            correct = 0
            unknown = 0
            for frame in report:
                racks = frame["racks"]
                counts = frame["expected_counts"]
                expected = ("NO" if counts.get("red") and counts.get("blue")
                            else "OK" if counts.get("red") or counts.get("blue") else "EMPTY")
                unknown += sum(rack["unknown_count"] for rack in racks)
                if len(racks) == 1 and racks[0]["result"] == expected and all(
                    racks[0][f"{key}_count"] == counts.get(key, 0) for key in ("red", "blue", "empty")
                ):
                    correct += 1
            print(f"{camera} {name}: {correct}/16, UNKNOWN slots={unknown}", flush=True)


if __name__ == "__main__":
    main()
