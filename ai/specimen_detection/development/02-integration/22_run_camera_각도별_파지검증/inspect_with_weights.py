"""Run the deployed inspection node with an explicit candidate checkpoint pair."""
import argparse
from pathlib import Path
import runpy
import sys

WORKSPACE = Path.home() / "specimen_ai_ws"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--weights", type=Path, required=True)
    args, ros_args = parser.parse_known_args()
    paths = {kind: args.weights / f"{kind.lower()}_all_angles.pt" for kind in ("RACK", "TUBE")}
    for path in paths.values():
        if not path.is_file():
            parser.error(f"Missing checkpoint: {path}")

    sys.path.insert(0, str(WORKSPACE))
    sys.argv = [sys.argv[0], *ros_args]
    namespace = runpy.run_path(str(WORKSPACE / "inspect_live.py"))
    namespace["LiveInspection"].__init__.__globals__.update(
        {f"{kind}_WEIGHT": path.resolve() for kind, path in paths.items()}
    )
    namespace["main"]()


if __name__ == "__main__":
    main()
