"""Capture the first training corpus for the black-belt color-rack comparison."""
from datetime import datetime
import json
from pathlib import Path
import random
import runpy

HERE = Path(__file__).resolve().parent
HELPER = (HERE.parents[1] / "객체탐지"
          / "01_컨베이어_기준데이터_수집/capture_conveyor_pilot.py")
POSITIONS = {
    "train": ((-.12, -.2), (-.12, .2), (0, -.12), (0, .12), (.12, -.2), (.12, .2)),
    "val": ((-.07, -.06), (.07, .06)),
    "test": ((-.09, .10), (.09, -.10)),
}
ANGLE_OFFSET = {"train": 0, "val": 10, "test": 20}
SEED = 42


def layouts(slots, rng):
    red = rng.sample(slots, 2)
    blue = rng.sample(slots, 2)
    mixed = rng.sample(slots, 4)
    return {
        "empty_rack": {},
        "partial_red": dict.fromkeys(red, "red"),
        "partial_blue": dict.fromkeys(blue, "blue"),
        "partial_mixed": {slot: color for slot, color in zip(mixed, ("red", "blue", "red", "blue"))},
        "full_red": dict.fromkeys(slots, "red"),
        "full_blue": dict.fromkeys(slots, "blue"),
    }


async def capture_color_dataset():
    import omni.usd

    stage = omni.usd.get_context().get_stage()
    if stage is None or "lab_ws_social_random_researchers_v5_black_belt" not in stage.GetRootLayer().identifier:
        raise RuntimeError("Open the black-belt scene first.")
    helper = runpy.run_path(str(HELPER))
    rng = random.Random(SEED)
    output = HERE / "dataset_captures" / datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    manifest = {}
    for split, offsets in POSITIONS.items():
        positions = {f"{split}{i}": (1.6 + x, 3.0 + y, .750)
                     for i, (x, y) in enumerate(offsets, 1)}
        angles = tuple(range(ANGLE_OFFSET[split], 360, 30))
        cases = layouts(helper["SLOTS"], rng)
        print(f"COLOR_DATASET_SPLIT {split}: {len(positions)*len(angles)*len(cases)} frames", flush=True)
        await helper["capture"](positions=positions, angles=angles, cases=cases,
                                output_root=output / split)
        frames = sorted(str(path.relative_to(output)) for path in (output / split).rglob("*.json"))
        if len(frames) != len(positions) * len(angles) * len(cases):
            raise RuntimeError(f"Incomplete capture for {split}")
        manifest[split] = frames
    (output / "capture_manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
    (output / "capture_config.json").write_text(json.dumps({
        "seed": SEED, "angle_offsets_deg": ANGLE_OFFSET, "angle_step_deg": 30,
        "xy_offsets_m": POSITIONS, "scene": stage.GetRootLayer().identifier,
    }, indent=2) + "\n")
    print(f"COLOR_DATASET_DONE: {output}", flush=True)
