"""Open the integrated hospital with the collection CCTV enabled."""

from pathlib import Path
import runpy


def main():
    here = Path(__file__).resolve().parent
    loader = here / "load_lobby_carter.py"
    if not loader.is_file():
        raise FileNotFoundError(loader)
    import sys
    sys.path.insert(0, str(here))
    runpy.run_path(
        str(loader),
        run_name="__main__",
        init_globals={"HOSPITAL_OPENER": True},
    )


if __name__ == "__main__":
    main()
