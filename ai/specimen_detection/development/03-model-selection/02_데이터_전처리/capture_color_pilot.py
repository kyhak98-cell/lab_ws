"""Capture a small, color-based rack dataset on the black-belt scene."""
from pathlib import Path
import runpy

HERE = Path(__file__).resolve().parent
HELPER = (HERE.parents[1] / "객체탐지"
          / "01_컨베이어_기준데이터_수집/capture_conveyor_pilot.py")


async def capture_color_pilot():
    import omni.usd

    stage = omni.usd.get_context().get_stage()
    if stage is None or "lab_ws_social_random_researchers_v5_black_belt" not in stage.GetRootLayer().identifier:
        raise RuntimeError("Open the black-belt scene first.")
    helper = runpy.run_path(str(HELPER))
    cases = {
        "empty_rack": {},
        "partial_red": {"Tube_1_1": "red", "Tube_3_4": "red"},
        "partial_blue": {"Tube_1_1": "blue", "Tube_3_4": "blue"},
        "partial_mixed": {"Tube_1_1": "red", "Tube_3_4": "blue"},
    }
    await helper["capture"](cases=cases, angles=(0, 45, 90), output_root=HERE / "captures")
    print(f"COLOR_PILOT_DONE: {HERE / 'captures'}", flush=True)


async def capture_empty_belt():
    """Save a rack-free frame from the same stopped conveyor camera."""
    from datetime import datetime

    import numpy as np
    import omni.replicator.core as rep
    import omni.timeline
    import omni.usd
    from PIL import Image

    stage = omni.usd.get_context().get_stage()
    helper = runpy.run_path(str(HELPER))
    if stage is None or not omni.timeline.get_timeline_interface().is_stopped():
        raise RuntimeError("Open the black-belt scene and stop playback.")
    if "lab_ws_social_random_researchers_v5_black_belt" not in stage.GetRootLayer().identifier:
        raise RuntimeError("Open the black-belt scene first.")
    if stage.GetPrimAtPath(helper["ROOT"]).IsValid():
        raise RuntimeError("Wait for the rack pilot to finish.")
    output = HERE / "background_pilot" / datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    output.mkdir(parents=True)
    product = rep.create.render_product(helper["CAMERA"], helper["RESOLUTION"], force_new=True)
    annotator = rep.AnnotatorRegistry.get_annotator("rgb")
    try:
        annotator.attach(product)
        await rep.orchestrator.step_async(rt_subframes=8, delta_time=0.0)
        rgb = np.asarray(annotator.get_data())
        width, height = helper["RESOLUTION"]
        if rgb.ndim != 3 or rgb.shape[:2] != (height, width) or rgb.shape[2] < 3:
            raise RuntimeError(f"Unexpected RGB frame shape: {rgb.shape}")
        Image.fromarray(rgb[:, :, :3]).save(output / "empty_belt.png")
        print(f"EMPTY_BELT_PILOT_DONE: {output}", flush=True)
    finally:
        annotator.detach(product)
        product.destroy()
