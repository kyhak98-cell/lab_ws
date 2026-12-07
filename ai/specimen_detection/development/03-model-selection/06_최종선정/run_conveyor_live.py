"""Run the existing inspection node with a conveyor-specific test configuration."""
from pathlib import Path
import runpy
import sys

WS = Path.home() / "specimen_ai_ws"
ROOT = Path(__file__).resolve().parents[2]


def main(run=None):
    sys.path.insert(0, str(WS))
    node = runpy.run_path(str(WS / "inspect_live.py"))
    runtime = node["main"].__globals__
    inspect = node["inspect_image"]
    settings = inspect.__globals__
    settings["pixel_to_world"].__globals__.update(
        CAMERA_X=1.60, CAMERA_Y=3.00, CAPTURE_WIDTH=1.40,
        CAPTURE_HEIGHT=.7875, TABLE_Z=.750,
    )
    yaw = settings["estimate_rack_yaw"].__globals__
    scale = 1.40 / 1280
    yaw.update(M_PER_PIXEL_U=scale, M_PER_PIXEL_V=scale,
               EXPECTED_LONG_PX=yaw["RACK_LENGTH"] / scale,
               EXPECTED_SHORT_PX=yaw["RACK_WIDTH"] / scale)
    weights, = ROOT.glob("객체탐지/21*/experiments/*/weights")
    runtime.update(RACK_WEIGHT=weights / "rack_all_angles.pt",
                   TUBE_WEIGHT=weights / "tube_all_angles.pt")
    base = node["LiveInspection"]

    class ConveyorInspection(base):
        def __init__(self):
            super().__init__()
            predict = self.rack_model.predict

            def predict_640(*args, **kwargs):
                kwargs.update(imgsz=640, rect=False, quantize=32, conf=.5)
                return predict(*args, **kwargs)

            self.rack_model.predict = predict_640

    runtime["LiveInspection"] = ConveyorInspection
    if run is None:
        node["main"]()
    else:
        run(ConveyorInspection)


if __name__ == "__main__":
    main()
