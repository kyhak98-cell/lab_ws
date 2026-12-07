"""Capture six labeled frames from the new conveyor camera while stopped."""
from datetime import datetime
import json
from pathlib import Path
from time import perf_counter

CAMERA = "/Presentation/WorkCCTV/ConveyorPickup"
ASSET = Path.home() / "specimen_ai_ws/ai/specimen_detection/dataset_raw/rack_one_12_seed42.usda"
ROOT = "/ConveyorInspectionPilot"
CENTER = (1.60, 3.00, 0.750)
RESOLUTION = (1280, 720)
COLORS = {"red": (0.9, 0.05, 0.05), "blue": (0.05, 0.15, 0.9)}
SLOTS = [f"Tube_{r}_{c}" for r in range(1, 4) for c in range(1, 5)]
CASES = {
    "empty": {},
    "partial_mixed": {"Tube_1_1": "red", "Tube_2_3": "blue"},
    "full_red": dict.fromkeys(SLOTS, "red"),
}


async def capture(*, positions=None, output_root=None, cases=None, angles=(90, 45),
                  camera_path=CAMERA, expected_aperture=(14.0, 7.875), decorate=None,
                  resolution=RESOLUTION):
    import numpy as np
    import omni.replicator.core as rep
    import omni.timeline
    import omni.usd
    from PIL import Image
    from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, Vt

    timeline = omni.timeline.get_timeline_interface()
    stage = omni.usd.get_context().get_stage()
    if stage is None or not timeline.is_stopped():
        raise RuntimeError("Open the four-CCTV hospital scene and press Stop.")
    camera = UsdGeom.Camera.Get(stage, camera_path)
    if not camera or camera.GetProjectionAttr().Get() != UsdGeom.Tokens.orthographic:
        raise RuntimeError(f"Expected orthographic camera {camera_path}.")
    aperture = (camera.GetHorizontalApertureAttr().Get(), camera.GetVerticalApertureAttr().Get())
    if any(abs(actual - expected) > 0.01 for actual, expected in zip(aperture, expected_aperture)):
        raise RuntimeError(
            f"Camera aperture changed: {aperture}. "
            "Reopen the four-camera launcher with --overview before capturing."
        )
    if not ASSET.is_file() or stage.GetPrimAtPath(ROOT).IsValid():
        raise RuntimeError(f"Check rack asset {ASSET} and absence of {ROOT}.")

    session = stage.GetSessionLayer()
    positions = {"": CENTER} if positions is None else positions
    cases = CASES if cases is None else cases
    output_root = Path(__file__).resolve().parent / "captures" if output_root is None else Path(output_root)
    out = output_root / datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    out.mkdir(parents=True)
    product = None
    annotator = None
    try:
        activation_start = perf_counter()
        rep.orchestrator.set_capture_on_play(False)
        product = rep.create.render_product(camera_path, resolution, force_new=True, name="ConveyorPilot")
        annotator = rep.AnnotatorRegistry.get_annotator("rgb")
        annotator.attach(product)
        first_frame = True
        for position_name, target_center in positions.items():
            for mode, occupied in cases.items():
                for yaw in angles:
                    with Usd.EditContext(stage, session):
                        parent = UsdGeom.Xform.Define(stage, ROOT)
                        asset = stage.DefinePrim(f"{ROOT}/Asset", "Xform")
                        if not asset.GetReferences().AddReference(str(ASSET), Sdf.Path("/LoadedTubeRack")):
                            raise RuntimeError("Failed to reference the rack asset.")
                        rack = asset.GetChild("Rack")
                        if not rack.IsValid() or not all(asset.GetChild(name).IsValid() for name in SLOTS):
                            raise RuntimeError("Rack geometry or slots are missing.")
                        for prim in Usd.PrimRange(asset):
                            if prim.HasAPI(UsdPhysics.RigidBodyAPI):
                                UsdPhysics.RigidBodyAPI(prim).CreateRigidBodyEnabledAttr(False)
                        for name in SLOTS:
                            tube = asset.GetChild(name)
                            imageable = UsdGeom.Imageable(tube)
                            if name in occupied:
                                imageable.MakeVisible()
                                cap = UsdGeom.Gprim(tube.GetChild("Cap"))
                                cap.CreateDisplayColorAttr().Set(
                                    Vt.Vec3fArray([Gf.Vec3f(*COLORS[occupied[name]])])
                                )
                            else:
                                imageable.MakeInvisible()
                        bounds = UsdGeom.BBoxCache(
                            Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render]
                        ).ComputeWorldBound(rack).ComputeAlignedRange()
                        if bounds.IsEmpty():
                            raise RuntimeError("Rack bounds are empty.")
                        center = bounds.GetMidpoint()
                        pivot = Gf.Vec3d(center[0], center[1], bounds.GetMin()[2])
                        matrix = Gf.Matrix4d(1)
                        matrix.SetRotate(Gf.Rotation(Gf.Vec3d(0, 0, 1), yaw))
                        matrix.SetTranslateOnly(Gf.Vec3d(*target_center) - matrix.TransformDir(pivot))
                        parent.MakeMatrixXform().Set(matrix)
                        if decorate is not None:
                            decorate(stage, asset)

                    render_start = perf_counter()
                    await rep.orchestrator.step_async(rt_subframes=8, delta_time=0.0)
                    rgb = np.asarray(annotator.get_data())
                    ready = perf_counter()
                    if rgb.ndim != 3 or rgb.shape[:2] != (resolution[1], resolution[0]) or rgb.shape[2] < 3:
                        raise RuntimeError(f"Unexpected RGB frame shape: {rgb.shape}")
                    stem = f"{position_name + '_' if position_name else ''}{mode}_yaw{yaw}"
                    Image.fromarray(rgb[:, :, :3]).save(out / f"{stem}.png")
                    camera_transform = UsdGeom.XformCache().GetLocalToWorldTransform(camera.GetPrim())
                    label = {
                        "image": f"{stem}.png", "camera": camera_path, "resolution": resolution,
                        "camera_world_transform": [list(row) for row in camera_transform],
                        "render_readback_ms": 1000 * (ready - render_start),
                        "activation_to_first_rgb_ms": (
                            1000 * (ready - activation_start) if first_frame else None
                        ),
                        "aperture": [camera.GetHorizontalApertureAttr().Get(), camera.GetVerticalApertureAttr().Get()],
                        "rack_world_transform": [list(row) for row in UsdGeom.XformCache().GetLocalToWorldTransform(rack)],
                        "rack_center_xy_m": target_center[:2], "rack_base_z_m": target_center[2],
                            "position_name": position_name or "center", "yaw_deg": yaw,
                        "slots_by_asset_name": {name: occupied.get(name, "empty") for name in SLOTS},
                    }
                    (out / f"{stem}.json").write_text(json.dumps(label, indent=2), encoding="utf-8")
                    first_frame = False
                    with Usd.EditContext(stage, session):
                        stage.RemovePrim(ROOT)
        print(f"CONVEYOR_PILOT_DONE: {out}", flush=True)
    finally:
        with Usd.EditContext(stage, session):
            if stage.GetPrimAtPath(ROOT).IsValid():
                stage.RemovePrim(ROOT)
        if annotator is not None and product is not None:
            annotator.detach(product)
        if product is not None:
            product.destroy()
