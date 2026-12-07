"""Capture matched wide and close frames of three QR labels on the conveyor."""
from datetime import datetime
from pathlib import Path
import json
import runpy

HERE = Path(__file__).resolve().parent
HELPER = HERE.parents[1] / "객체탐지/01_컨베이어_기준데이터_수집/capture_conveyor_pilot.py"
SLOTS = {"Tube_1_1": "SP-000001", "Tube_2_2": "SP-000002", "Tube_3_4": "SP-000003"}


def decorate(stage, asset, slots=None, texture_dir=None):
    from pxr import Gf, Sdf, UsdGeom, UsdShade

    def quad(parent, name, bounds, z):
        mesh = UsdGeom.Mesh.Define(stage, parent.GetPath().AppendChild(name))
        x1, y1, x2, y2 = bounds
        mesh.CreatePointsAttr([(x1, y1, z), (x2, y1, z), (x2, y2, z), (x1, y2, z)])
        mesh.CreateFaceVertexCountsAttr([4])
        mesh.CreateFaceVertexIndicesAttr([0, 1, 2, 3])
        mesh.CreateSubdivisionSchemeAttr("none")
        return mesh

    slots = SLOTS if slots is None else slots
    texture_dir = HERE / "QR_텍스처" if texture_dir is None else texture_dir
    for slot, specimen in slots.items():
        cap = asset.GetChild(slot).GetChild("Cap")
        half = .005
        z = cap.GetAttribute("height").Get() / 2 + .00015
        mesh = quad(cap, "PilotQR", (-half, -half, half, half), z)
        UsdGeom.PrimvarsAPI(mesh).CreatePrimvar(
            "st", Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.vertex
        ).Set([(0, 0), (1, 0), (1, 1), (0, 1)])
        material = UsdShade.Material.Define(stage, mesh.GetPath().AppendChild("Material"))
        reader = UsdShade.Shader.Define(stage, material.GetPath().AppendChild("UV"))
        reader.CreateIdAttr("UsdPrimvarReader_float2")
        reader.CreateInput("varname", Sdf.ValueTypeNames.Token).Set("st")
        uv = reader.CreateOutput("result", Sdf.ValueTypeNames.Float2)
        texture = UsdShade.Shader.Define(stage, material.GetPath().AppendChild("Texture"))
        texture.CreateIdAttr("UsdUVTexture")
        texture.CreateInput("file", Sdf.ValueTypeNames.Asset).Set(
            Sdf.AssetPath(str(texture_dir / f"{specimen}.png")))
        texture.CreateInput("st", Sdf.ValueTypeNames.Float2).ConnectToSource(uv)
        rgb = texture.CreateOutput("rgb", Sdf.ValueTypeNames.Float3)
        surface = UsdShade.Shader.Define(stage, material.GetPath().AppendChild("Surface"))
        surface.CreateIdAttr("UsdPreviewSurface")
        surface.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(0))
        surface.CreateInput("emissiveColor", Sdf.ValueTypeNames.Color3f).ConnectToSource(rgb)
        material.CreateSurfaceOutput().ConnectToSource(
            surface.CreateOutput("surface", Sdf.ValueTypeNames.Token))
        UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(material)


async def capture_qr_pilot(slots=None, texture_dir=None, capture_root=None, center=None,
                           close_resolution=(2560, 1440)):
    import omni.timeline
    import omni.usd
    from omni.kit.viewport.utility import get_active_viewport
    from pxr import Usd, UsdGeom

    context = omni.usd.get_context()
    stage = context.get_stage()
    if stage is None or not omni.timeline.get_timeline_interface().is_stopped():
        raise RuntimeError("Open the gray map and stop the timeline before capturing.")
    helper = runpy.run_path(str(HELPER))
    wide = UsdGeom.Camera.Get(stage, helper["CAMERA"])
    if not wide:
        raise RuntimeError(f"Conveyor camera is missing: {helper['CAMERA']}")
    slots = SLOTS if slots is None else slots
    texture_dir = HERE / "QR_텍스처" if texture_dir is None else texture_dir
    capture_root = HERE / "captures" if capture_root is None else capture_root
    for specimen in slots.values():
        if not (texture_dir / f"{specimen}.png").is_file():
            raise FileNotFoundError(specimen)

    run_id = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    out = capture_root / run_id
    near_path = f"/Presentation/PilotQRClose_{run_id}"
    session = stage.GetSessionLayer()
    viewport = get_active_viewport()
    previous_camera = viewport.camera_path if viewport else None
    aperture = (2.8, 2.8 * 720 / 1280)
    try:
        with Usd.EditContext(stage, session):
            near = UsdGeom.Camera.Define(stage, near_path)
            near.CreateProjectionAttr(UsdGeom.Tokens.orthographic)
            near.CreateHorizontalApertureAttr(aperture[0])
            near.CreateVerticalApertureAttr(aperture[1])
            near.CreateClippingRangeAttr(wide.GetClippingRangeAttr().Get())
            near.AddTransformOp().Set(UsdGeom.XformCache().GetLocalToWorldTransform(wide.GetPrim()))
        for name, path, span, resolution in (
            ("wide", str(wide.GetPath()), (14.0, 7.875), (1280, 720)),
            ("close", near_path, aperture, close_resolution),
        ):
            if viewport:
                viewport.camera_path = path
            print(f"QR_PILOT_VIEW {name}: nominal label width {resolution[0] * .010 / (span[0] / 10):.1f} px")
            await helper["capture"](
                camera_path=path, expected_aperture=span, angles=(0, 45, 90), output_root=out / name,
                positions=None if center is None else {"offset": center},
                cases={"qr_pilot": dict.fromkeys(slots, "red")},
                decorate=lambda stage, asset: decorate(stage, asset, slots, texture_dir),
                resolution=resolution)
        (out / "pilot_truth.json").write_text(json.dumps({
            "slot_ids": slots, "occluded_slot": None, "label_width_mm": 10,
        }, indent=2))
        print(f"QR_PILOT_DONE: {out}", flush=True)
    finally:
        if viewport and previous_camera:
            viewport.camera_path = previous_camera
        with Usd.EditContext(stage, session):
            stage.RemovePrim(near_path)
