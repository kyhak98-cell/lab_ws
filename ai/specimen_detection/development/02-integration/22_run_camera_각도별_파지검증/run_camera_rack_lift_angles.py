"""Run the successful camera lift controller with a configurable test rack yaw."""
import argparse
import math
from pathlib import Path
import runpy
import sys

BASE = (
    Path.home() / "Documents/Codex/lab_ws/lab_ws_nav2_footprint_fix"
    / "lab_ws/src/lab_pkg/sim/run_camera_rack_lift.py"
)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--yaw", type=float, default=45)
    parser.add_argument("--headless", action="store_true")
    args = parser.parse_args()
    if not math.isfinite(args.yaw):
        parser.error("--yaw must be finite")

    sys.path.insert(0, str(BASE.parent))
    run = runpy.run_path(str(BASE))["run"]
    run.__globals__["YAW"] = args.yaw % 360
    args.mock_pose = False
    from isaacsim import SimulationApp

    app = SimulationApp({"headless": args.headless})
    try:
        return run(app, args)
    finally:
        app.close()


if __name__ == "__main__":
    sys.exit(main())
