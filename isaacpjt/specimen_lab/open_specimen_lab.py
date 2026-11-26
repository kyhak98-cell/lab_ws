"""Open the specimen lab next to this script in Isaac Sim 5.1."""
from pathlib import Path

from isaacsim import SimulationApp


stage_file = Path(__file__).resolve().with_name("specimen_lab.usdc")
if not stage_file.is_file():
    raise FileNotFoundError(stage_file)

app = SimulationApp({"headless": False})
try:
    import omni.usd
    from omni.kit.viewport.utility import get_active_viewport

    if not omni.usd.get_context().open_stage(str(stage_file)):
        raise RuntimeError(f"Could not open {stage_file}")

    camera_selected = False
    while app.is_running():
        app.update()
        if not camera_selected:
            viewport = get_active_viewport()
            if viewport is not None:
                viewport.camera_path = "/World/Cameras/Top"
                camera_selected = True
finally:
    app.close()
