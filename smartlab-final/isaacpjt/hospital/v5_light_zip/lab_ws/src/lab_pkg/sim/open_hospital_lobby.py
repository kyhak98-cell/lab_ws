"""Open the integrated hospital with the collection CCTV enabled."""

from pathlib import Path
import runpy


def main():
    here = Path(__file__).resolve().parent
    candidates = (
        here / "load_lobby_carter.py",
        Path.home() / "lab_ws/src/lab_pkg/sim/load_lobby_carter.py",
    )
    loader = next((path for path in candidates if path.is_file()), None)
    if loader is None:
        raise FileNotFoundError(f"Install load_lobby_carter.py in {candidates[1].parent} or beside this script")
    runpy.run_path(
        str(loader),
        run_name="__main__",
        init_globals={"HOSPITAL_OPENER": True, "HOSPITAL_ENTRY_DIR": here},
    )


if __name__ == "__main__":
    main()
