"""Open the hospital stage and publish the collection-room CCTV over ROS 2."""

import argparse
import os
from pathlib import Path

CAMERA = "/Presentation/CollectionCCTV"
TOP_CAMERA = "/Presentation/Top"
GRAPH = "/Hospital/CollectionCCTVGraph"
TOPIC = "/hospital/cctv/image_raw"


def setup_cctv_graph(stage):
    import omni.graph.core as og
    from isaacsim.core.nodes.scripts.utils import set_target_prims
    from pxr import Usd, UsdGeom

    if not stage.GetPrimAtPath(CAMERA).IsA(UsdGeom.Camera):
        raise RuntimeError(f"CCTV camera missing: {CAMERA}")

    k = og.Controller.Keys
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        og.Controller.edit(
            {"graph_path": GRAPH, "evaluator_name": "execution"},
            {
                k.CREATE_NODES: [
                    ("Tick", "omni.graph.action.OnPlaybackTick"),
                    ("Context", "isaacsim.ros2.bridge.ROS2Context"),
                    ("Render", "isaacsim.core.nodes.IsaacCreateRenderProduct"),
                    ("RGB", "isaacsim.ros2.bridge.ROS2CameraHelper"),
                ],
                k.CONNECT: [
                    ("Tick.outputs:tick", "Render.inputs:execIn"),
                    ("Render.outputs:execOut", "RGB.inputs:execIn"),
                    ("Render.outputs:renderProductPath", "RGB.inputs:renderProductPath"),
                    ("Context.outputs:context", "RGB.inputs:context"),
                ],
                k.SET_VALUES: [
                    ("Context.inputs:useDomainIDEnvVar", True),
                    ("Render.inputs:width", 1280),
                    ("Render.inputs:height", 720),
                    ("RGB.inputs:type", "rgb"),
                    ("RGB.inputs:topicName", TOPIC),
                    ("RGB.inputs:frameId", "collection_cctv_optical_frame"),
                    ("RGB.inputs:frameSkipCount", 5),
                ],
            },
        )
        set_target_prims(
            primPath=f"{GRAPH}/Render", inputName="inputs:cameraPrim", targetPrimPaths=[CAMERA]
        )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--overview", dest="overview", action="store_true", help="Start with the full map in the viewport (default)")
    parser.add_argument("--cctv-view", dest="overview", action="store_false", help="Start with the CCTV view")
    parser.set_defaults(overview=True)
    parser.add_argument("--play", action="store_true", help="Start the timeline and CCTV immediately")
    args = parser.parse_args()

    from isaacsim import SimulationApp

    app = SimulationApp({"headless": False})
    try:
        import omni.timeline
        import omni.usd
        from isaacsim.core.utils.extensions import enable_extension
        from isaacsim.core.utils.stage import is_stage_loading
        from omni.kit.viewport.utility import get_active_viewport

        enable_extension("isaacsim.core.nodes")
        enable_extension("isaacsim.ros2.bridge")
        app.update()

        context = omni.usd.get_context()
        path = Path(__file__).resolve().parents[1] / "assets" / "hospital_lobby_shared_reach.usda"
        if not context.open_stage(str(path)):
            raise RuntimeError(f"Could not open {path}")

        app.update()
        while app.is_running() and is_stage_loading():
            app.update()
        if not app.is_running():
            return

        from hospital_environment_runtime import Researchers, ConveyorBelt, configure_soft_shadows, PlaybackClock, select_view, setup_lab_a_rail
        stage = context.get_stage()
        configure_soft_shadows(stage)
        researchers = Researchers(stage)
        conveyor = ConveyorBelt(stage)
        setup_lab_a_rail(stage)
        from pxr import Gf, UsdPhysics
        if not any(p.IsA(UsdPhysics.Scene) for p in stage.Traverse()):
            scene = UsdPhysics.Scene.Define(stage, "/Hospital/PhysicsScene")
            scene.CreateGravityDirectionAttr().Set(Gf.Vec3f(0.0, 0.0, -1.0))
            scene.CreateGravityMagnitudeAttr().Set(9.81)
        setup_cctv_graph(stage)
        timeline = omni.timeline.get_timeline_interface()
        viewport = get_active_viewport()
        camera_selected = viewport is not None
        if camera_selected:
            select_view(stage, viewport, TOP_CAMERA if args.overview else CAMERA)
        clock = PlaybackClock()
        if args.play:
            timeline.play()
        state = "Starting Play" if args.play else "Press Play to publish RGB"
        print(f"CCTV: {TOPIC} | ROS_DOMAIN_ID={os.getenv('ROS_DOMAIN_ID') or '0'} | {state}", flush=True)
        while app.is_running():
            app.update()
            if timeline.is_playing():
                researchers.step(clock.elapsed)
                conveyor.step(clock.elapsed)
            elif timeline.is_stopped() and clock.elapsed > 0:
                clock.reset()
                researchers.reset()
                conveyor.step(0.)
            if not camera_selected:
                viewport = get_active_viewport()
                if viewport is not None:
                    select_view(stage, viewport, TOP_CAMERA if args.overview else CAMERA)
                    camera_selected = True
    finally:
        app.close()


if __name__ == "__main__":
    main()
