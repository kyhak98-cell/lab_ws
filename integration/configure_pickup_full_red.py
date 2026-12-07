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
if any(child.GetName().startswith("Tube_") for child in root.GetChildren()):
    raise RuntimeError("TargetA already contains tubes. Reopen the original scene for this test.")

with Usd.EditContext(stage, stage.GetSessionLayer()):
    for row in range(1, 4):
        for column in range(1, 5):
            test_name = "InspectionTestTube" if (row, column) == (1, 1) else (
                f"InspectionTestTube_{row}_{column}"
            )
            tube = stage.DefinePrim(f"{ROOT}/{test_name}", "Xform")
            if not tube.GetReferences().AddReference(str(SOURCE), Sdf.Path(f"/LoadedTubeRack/Tube_{row}_{column}")):
                raise RuntimeError("Could not reference the test tube")
            cap = UsdGeom.Gprim(tube.GetChild("Cap"))
            if not cap:
                raise RuntimeError(f"Missing cap under {tube.GetPath()}")
            UsdPhysics.RigidBodyAPI(tube).CreateRigidBodyEnabledAttr(False)
            for part in Usd.PrimRange(tube):
                if part.HasAPI(UsdPhysics.CollisionAPI):
                    UsdPhysics.CollisionAPI(part).CreateCollisionEnabledAttr(False)
            cap.CreateDisplayColorAttr().Set(Vt.Vec3fArray([Gf.Vec3f(*COLORS[COLOR])]))

bounds = UsdGeom.BBoxCache(
    Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render]
).ComputeWorldBound(rack).ComputeAlignedRange()
center = bounds.GetMidpoint()
print(f"Pickup rack {rack.GetPath()}, full red (12 tubes), XY=({center[0]:.6f}, {center[1]:.6f})")
