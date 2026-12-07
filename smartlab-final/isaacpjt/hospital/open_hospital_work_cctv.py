"""Open the new hospital with four overhead ROS 2 inspection cameras."""
import argparse
from dataclasses import dataclass
from pathlib import Path
import runpy
import sys

DEFAULT_LAUNCHER = (
    Path(__file__).resolve().parent.parent
    / "work/lab_ws3_preview/lab_ws/src/lab_pkg/sim/open_hospital_only.py"
)
CAMERA_SCOPE = "/Presentation/WorkCCTV"
GRAPH_SCOPE = "/Hospital/WorkCCTVGraphs"
WIDTH = 1280
HEIGHT = 720
FRAME_SKIP = 11


@dataclass(frozen=True)
class WorkCamera:
    name: str
    topic: str
    center_xy: tuple[float, float]
    width_m: float
    height_m_above_floor: float = 3.6
    resolution: tuple[int, int] = (WIDTH, HEIGHT)


# Width follows image u (world -Y) and height follows image v (world -X).
CAMERAS = (
    WorkCamera("ConveyorPickup", "conveyor_pickup", (1.60, 3.00), 1.40),
    WorkCamera("CollectionTable", "collection_table", (2.58, 3.00), 1.65),
    WorkCamera("UpperAmrDock", "upper_amr_dock", (11.715, 4.50), 2.00),
    WorkCamera("LabATable", "lab_a_table", (13.02, 4.50), 1.65),
)


def install_work_cctv(stage):
    import omni.graph.core as og
    from isaacsim.core.nodes.scripts.utils import set_target_prims
    from pxr import Gf, Usd, UsdGeom

    if not stage.GetPrimAtPath("/Presentation").IsValid():
        raise RuntimeError("Expected the new hospital scene with /Presentation.")
    keys = og.Controller.Keys
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        UsdGeom.Scope.Define(stage, CAMERA_SCOPE)
        UsdGeom.Scope.Define(stage, GRAPH_SCOPE)
        for cfg in CAMERAS:
            camera_path = f"{CAMERA_SCOPE}/{cfg.name}"
            graph_path = f"{GRAPH_SCOPE}/{cfg.name}"
            topic = f"/hospital/cctv/{cfg.topic}/image_raw"
            if stage.GetPrimAtPath(graph_path).IsValid():
                raise RuntimeError(f"Camera graph already exists: {graph_path}")

            camera = UsdGeom.Camera.Define(stage, camera_path)
            camera.CreateProjectionAttr(UsdGeom.Tokens.orthographic)
            # The map is in meters. USD apertures use tenths of a stage unit.
            camera.CreateHorizontalApertureAttr(10 * cfg.width_m)
            width_px, height_px = cfg.resolution
            height_m = cfg.width_m * height_px / width_px
            camera.CreateVerticalApertureAttr(10 * height_m)
            camera.CreateClippingRangeAttr(Gf.Vec2f(0.05, 12.0))
            x, y = cfg.center_xy
            camera.AddTransformOp().Set(Gf.Matrix4d(
                0, -1, 0, 0,
                1, 0, 0, 0,
                0, 0, 1, 0,
                x, y, cfg.height_m_above_floor, 1,
            ))

            og.Controller.edit(
                {"graph_path": graph_path, "evaluator_name": "execution"},
                {
                    keys.CREATE_NODES: [
                        ("Tick", "omni.graph.action.OnPlaybackTick"),
                        ("Context", "isaacsim.ros2.bridge.ROS2Context"),
                        ("Render", "isaacsim.core.nodes.IsaacCreateRenderProduct"),
                        ("RGB", "isaacsim.ros2.bridge.ROS2CameraHelper"),
                    ],
                    keys.CONNECT: [
                        ("Tick.outputs:tick", "Render.inputs:execIn"),
                        ("Render.outputs:execOut", "RGB.inputs:execIn"),
                        ("Render.outputs:renderProductPath", "RGB.inputs:renderProductPath"),
                        ("Context.outputs:context", "RGB.inputs:context"),
                    ],
                    keys.SET_VALUES: [
                        ("Context.inputs:useDomainIDEnvVar", True),
                        ("Render.inputs:width", width_px),
                        ("Render.inputs:height", height_px),
                        ("RGB.inputs:type", "rgb"),
                        ("RGB.inputs:topicName", topic),
                        ("RGB.inputs:frameId", f"{cfg.topic}_optical_frame"),
                        ("RGB.inputs:frameSkipCount", FRAME_SKIP),
                    ],
                },
            )
            set_target_prims(
                primPath=f"{graph_path}/Render", inputName="inputs:cameraPrim",
                targetPrimPaths=[camera_path],
            )
            print(f"WORK_CCTV {cfg.name}: {topic} center=({x}, {y}) "
                  f"z={cfg.height_m_above_floor:.3f} m view={cfg.width_m:.2f}x{height_m:.2f} m", flush=True)


def main():
    parser = argparse.ArgumentParser(add_help=False)
    parser.add_argument("--map-launcher", type=Path, default=DEFAULT_LAUNCHER)
    args, map_args = parser.parse_known_args()
    launcher = args.map_launcher.expanduser().resolve()
    if not launcher.is_file():
        raise FileNotFoundError(f"Set --map-launcher to the new open_hospital_only.py: {launcher}")
    original_path, original_argv = sys.path[:], sys.argv[:]
    try:
        sys.path.insert(0, str(launcher.parent))
        sys.argv = [str(launcher), *map_args]
        original = runpy.run_path(str(launcher))
        launch = original["main"]
        launch.__globals__.update(
            setup_cctv_graph=install_work_cctv,
            CAMERA=f"{CAMERA_SCOPE}/{CAMERAS[0].name}",
            TOPIC="/hospital/cctv/<work_zone>/image_raw",
        )
        launch()
    finally:
        sys.path[:] = original_path
        sys.argv[:] = original_argv


if __name__ == "__main__":
    main()
