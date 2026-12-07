"""Place a static four-tube mixed rack in the conveyor inspection window."""
from pathlib import Path

ASSET = Path.home() / "specimen_ai_ws/ai/specimen_detection/dataset_raw/rack_one_12_seed42.usda"


def place():
    import omni.timeline
    import omni.usd
    from pxr import Gf, Usd, UsdGeom, UsdPhysics

    stage = omni.usd.get_context().get_stage()
    if stage is None or not omni.timeline.get_timeline_interface().is_stopped():
        raise RuntimeError("Open the black-belt map and press Stop first.")
    if not ASSET.is_file():
        raise FileNotFoundError(ASSET)
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        path = "/ConveyorLiveTestFixture"
        if stage.GetPrimAtPath(path):
            stage.RemovePrim(path)
        root = UsdGeom.Xform.Define(stage, path)
        asset = stage.DefinePrim(f"{path}/Asset", "Xform")
        asset.GetReferences().AddReference(str(ASSET), "/LoadedTubeRack")
        for prim in Usd.PrimRange(asset):
            if prim.HasAPI(UsdPhysics.RigidBodyAPI):
                UsdPhysics.RigidBodyAPI(prim).CreateRigidBodyEnabledAttr(False)
        colors = {"Tube_1_1": (0.9,.05,.05), "Tube_1_4": (.05,.15,.9),
                  "Tube_3_1": (.05,.15,.9), "Tube_3_4": (.9,.05,.05)}
        for row in range(1, 4):
            for col in range(1, 5):
                name = f"Tube_{row}_{col}"
                tube = asset.GetChild(name)
                if name not in colors:
                    UsdGeom.Imageable(tube).MakeInvisible()
                else:
                    UsdGeom.Imageable(tube).MakeVisible()
                    cap = UsdGeom.Gprim(tube.GetChild("Cap"))
                    cap.CreateDisplayColorAttr([Gf.Vec3f(*colors[name])])
        transform = Gf.Matrix4d(1)
        transform.SetRotate(Gf.Rotation(Gf.Vec3d(0, 0, 1), 45))
        transform.SetTranslateOnly(Gf.Vec3d(1.60, 3.00, .750)
                                   - transform.TransformDir(Gf.Vec3d(.06, .04, 0)))
        root.MakeMatrixXform().Set(transform)
    print("LIVE_FIXTURE_READY: red=2 blue=2 empty=8 yaw=45", flush=True)
