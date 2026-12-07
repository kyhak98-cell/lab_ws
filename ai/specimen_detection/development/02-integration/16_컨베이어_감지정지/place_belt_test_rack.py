"""Place one physical empty rack upstream of the conveyor pickup window."""
from pathlib import Path


def place():
    import omni.timeline
    import omni.usd
    from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics

    stage = omni.usd.get_context().get_stage()
    if stage is None or not omni.timeline.get_timeline_interface().is_stopped():
        raise RuntimeError("Press Stop before placing the conveyor test rack.")
    path = "/ConveyorStopTestRack"
    if stage.GetPrimAtPath(path).IsValid():
        raise RuntimeError(f"Test rack already exists: {path}")
    source = (Path(__file__).resolve().parents[3]
              / "work/lab_ws3_gray_tables/lab_ws/src/lab_pkg/assets/loaded-blood-tube-rack.usda")
    if not source.is_file():
        raise FileNotFoundError(source)
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        parent = UsdGeom.Xform.Define(stage, path)
        rack = stage.DefinePrim(f"{path}/Rack", "Xform")
        if not rack.GetReferences().AddReference(str(source), Sdf.Path("/LoadedTubeRack/Rack")):
            raise RuntimeError("Could not reference rack")
        if not rack.HasAPI(UsdPhysics.RigidBodyAPI):
            raise RuntimeError("Rack rigid body is missing")
        body = UsdPhysics.RigidBodyAPI(rack)
        body.CreateRigidBodyEnabledAttr(True)
        body.CreateKinematicEnabledAttr(False)
        bounds = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_]
                                  ).ComputeWorldBound(rack).ComputeAlignedRange()
        center = bounds.GetMidpoint()
        base = Gf.Vec3d(center[0], center[1], bounds.GetMin()[2])
        parent.AddTranslateOp().Set(Gf.Vec3d(1.60, 3.52, .752) - base)
    print("BELT_TEST_RACK_READY", flush=True)
