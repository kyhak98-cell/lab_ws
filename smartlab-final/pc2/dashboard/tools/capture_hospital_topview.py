"""Capture the supplied hospital USD as a static, map-aligned RGB background.
Run with Isaac Sim 5.1 python.sh, not the system python. No ROS or Nav2 changes.
"""
import argparse
import hashlib
from pathlib import Path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--stage', type=Path, default=Path(__file__).resolve().parent / 'capture_assets_v5/hospital_lobby_shared_reach.usda', help='Use the bundled marble-tile hospital USD by default')
    parser.add_argument('--output', type=Path, default=Path(__file__).resolve().parents[1] / 'static/maps/hospital_marble_tiles_topview.png')
    args = parser.parse_args()
    stage_path = args.stage.expanduser().resolve()
    output = args.output.expanduser().resolve()
    if not stage_path.is_file():
        parser.error(f'USD missing: {stage_path}')
    if hashlib.sha256(stage_path.read_bytes()).hexdigest() != "f07c316b17c6d34608577f2dce98c6b1a3dd312856c8579580c17b30f371299a":
        parser.error("Not the bundled marble-tile hospital USD. Use the bundled default stage.")
    from isaacsim import SimulationApp
    app = SimulationApp({'headless': True, 'renderer': 'RayTracedLighting'})
    rp = rgb = None
    try:
        import omni.usd
        import omni.replicator.core as rep
        from isaacsim.core.utils.stage import is_stage_loading
        from pxr import Gf, Usd, UsdGeom
        import numpy as np
        from PIL import Image

        context = omni.usd.get_context()
        if not context.open_stage(str(stage_path)):
            raise RuntimeError(f'Cannot open {stage_path}')
        app.update()
        import time
        deadline = time.monotonic() + 120
        while is_stage_loading():
            if time.monotonic() > deadline:
                raise RuntimeError("USD loading timed out")
            app.update()
        stage = context.get_stage()
        if stage.GetCompositionErrors():
            raise RuntimeError('USD composition errors: keep the referenced USD assets next to the hospital file.')
        if UsdGeom.GetStageMetersPerUnit(stage) != 1.0 or UsdGeom.GetStageUpAxis(stage) != UsdGeom.Tokens.z:
            raise RuntimeError('Expected meter units and Z-up.')
        floor = stage.GetPrimAtPath('/Hospital/Architecture/Floor')
        if not floor:
            raise RuntimeError('Expected hospital floor not found.')
        bounds = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.proxy]).ComputeWorldBound(floor).ComputeAlignedRange()
        if not (np.allclose(tuple(bounds.GetMin())[:2], (0, 0), atol=1e-4) and np.allclose(tuple(bounds.GetMax())[:2], (13.5, 6), atol=1e-4)):
            raise RuntimeError('Floor bounds differ from the supplied Nav2 map. Recalibrate before capturing.')
        # All edits are temporary session-layer overrides; never save the source USD.
        with Usd.EditContext(stage, stage.GetSessionLayer()):
            researchers = stage.GetPrimAtPath('/Hospital/Researchers')
            if researchers:
                UsdGeom.Imageable(researchers).MakeInvisible()
            camera = UsdGeom.Camera(stage.GetPrimAtPath('/Presentation/Top'))
            if not camera:
                raise RuntimeError('Original /Presentation/Top camera missing.')
            camera.GetProjectionAttr().Set(UsdGeom.Tokens.orthographic)
            camera.GetHorizontalApertureAttr().Set(145.0)  # 14.5 m, tenths of a stage unit
            camera.GetVerticalApertureAttr().Set(70.0)     # 7.0 m
            camera.GetHorizontalApertureOffsetAttr().Set(0.0)
            camera.GetVerticalApertureOffsetAttr().Set(0.0)
            camera.GetPrim().GetAttribute('xformOp:transform').Set(Gf.Matrix4d(1).SetTranslate(Gf.Vec3d(6.75, 3.0, 16.0)))
        rep.orchestrator.set_capture_on_play(False)
        rp = rep.create.render_product('/Presentation/Top', (1450, 700))
        rgb = rep.AnnotatorRegistry.get_annotator('rgb')
        rgb.attach([rp])
        image = None
        for _ in range(4):
            rep.orchestrator.step(rt_subframes=16, delta_time=0.0, pause_timeline=True)
            data = np.asarray(rgb.get_data())
            if data.ndim == 3 and data.shape[:2] == (700, 1450) and data.shape[2] in (3,4) and data.dtype == np.uint8 and data[:,:,:3].max() > data[:,:,:3].min():
                image = Image.fromarray(data[:,:,:3].copy(), 'RGB')
        if image is None:
            raise RuntimeError('No valid 1450x700 RGB frame was rendered.')
        output.parent.mkdir(parents=True, exist_ok=True)
        temp = output.with_suffix('.tmp.png')
        image.save(temp, format='PNG')
        temp.replace(output)
        print(f'Captured map-aligned top view: {output}', flush=True)
    finally:
        if rgb is not None and rp is not None:
            rgb.detach([rp])
        if rp is not None:
            rp.destroy()
        app.close()


if __name__ == '__main__':
    main()
