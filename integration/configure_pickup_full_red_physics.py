"""Run in Isaac Sim Script Editor with the hospital scene stopped."""
from pathlib import Path

import omni.usd
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, Vt

COLOR = "red"
COLORS = {"red": (0.9, 0.05, 0.05), "blue": (0.05, 0.15, 0.9)}
SOURCE = Path(__file__).resolve().parents[1] / "isaacpjt/specimen_lab/loaded-blood-tube-rack.usda"
ROOT = "/Hospital/SpecimenRacks/TargetA"

stage = omni.usd.get_context().get_stage()
if stage is None or not SOURCE.is_file():
    raise RuntimeError(f"Open the hospital scene and check the rack asset: {SOURCE}")
root = stage.GetPrimAtPath(ROOT)
rack = stage.GetPrimAtPath(f"{ROOT}/Rack")
if not rack.IsValid():
    raise RuntimeError(f"Missing pickup rack: {ROOT}/Rack")
tube_names = [f"Tube_{row}_{col}" for row in range(1, 4) for col in range(1, 5)]
if any(root.GetChild(name).IsValid() for name in tube_names):
    raise RuntimeError("TargetA already contains physical tubes. Reopen the scene to reset.")

session = stage.GetSessionLayer()
with Usd.EditContext(stage, session):
    for child in root.GetChildren():
        if child.GetName().startswith("InspectionTestTube"):
            if session.GetPrimAtPath(child.GetPath()) is None:
                raise RuntimeError(f"Temporary tube is not in the session layer: {child.GetPath()}")
            stage.RemovePrim(child.GetPath())
    for name in tube_names:
        tube = stage.DefinePrim(f"{ROOT}/{name}", "Xform")
        if not tube.GetReferences().AddReference(str(SOURCE), Sdf.Path(f"/LoadedTubeRack/{name}")):
            raise RuntimeError(f"Could not reference {name}")
        cap = UsdGeom.Gprim(tube.GetChild("Cap"))
        if not cap:
            raise RuntimeError(f"Missing cap under {tube.GetPath()}")
        UsdPhysics.RigidBodyAPI(tube).CreateRigidBodyEnabledAttr(True)
        for part in Usd.PrimRange(tube):
            if part.HasAPI(UsdPhysics.CollisionAPI):
                UsdPhysics.CollisionAPI(part).CreateCollisionEnabledAttr(True)
        cap.CreateDisplayColorAttr().Set(Vt.Vec3fArray([Gf.Vec3f(*COLORS[COLOR])]))

bounds = UsdGeom.BBoxCache(
    Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render]
).ComputeWorldBound(rack).ComputeAlignedRange()
center = bounds.GetMidpoint()
print(f"Pickup rack {rack.GetPath()}, full red (12 physical tubes), XY=({center[0]:.6f}, {center[1]:.6f})")
