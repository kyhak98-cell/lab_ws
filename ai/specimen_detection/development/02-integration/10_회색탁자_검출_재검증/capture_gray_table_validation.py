"""Repeat the two-table test on the gray-table map."""
from pathlib import Path
import runpy

HERE = Path(__file__).resolve().parent


async def capture():
    module = runpy.run_path(str(HERE.parent / "08_새모델_탁자별_검증/capture_table_validation.py"))
    await module["capture_tables"](HERE / "captures")
