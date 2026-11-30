"""Run in Isaac Sim Script Editor after selecting the two old table rack roots."""

from pathlib import Path

import omni.usd
from pxr import Gf, Sdf, Usd, UsdGeom, Vt


SOURCE = Path.home() / (
    "specimen_ai_ws/ai/specimen_detection/dataset_raw/rack_one_12_seed42.usda"
)
ROOT = Sdf.Path("/InspectionFourRackTest")
SOURCE_ROOT = Sdf.Path("/LoadedTubeRack")
COLORS = {"red": (0.9, 0.05, 0.05), "blue": (0.05, 0.15, 0.9)}
CASES = [
    ("Red", 3.71, {"Tube_1_1": "red"}),
    ("Blue", 3.47, {"Tube_1_1": "blue"}),
    ("Mixed", 3.23, {"Tube_1_1": "red", "Tube_1_2": "blue"}),
    ("FullRed", 2.99, {
        f"Tube_{row}_{col}": "red" for row in range(1, 4) for col in range(1, 5)
    }),
]


def is_rack_container(prim):
    names = {child.GetName() for child in prim.GetChildren()}
    return "Rack" in names and sum(name.startswith("Tube_") for name in names) == 12


def rack_root(prim):
    selected = prim
    while prim.IsValid() and not prim.IsPseudoRoot():
        if is_rack_container(prim):
            return prim
        prim = prim.GetParent()
    if selected.IsValid() and not selected.IsPseudoRoot():
        matches = [child for child in Usd.PrimRange(selected) if is_rack_container(child)]
        if len(matches) == 1:
            return matches[0]
    raise ValueError("Select the two table racks or a mesh inside each rack in Stage.")


def configure_rack(stage, name, y, occupied):
    parent = UsdGeom.Xform.Define(stage, ROOT.AppendChild(name))
    asset = UsdGeom.Xform.Define(stage, parent.GetPath().AppendChild("Asset")).GetPrim()
    if not asset.GetReferences().AddReference(str(SOURCE), SOURCE_ROOT):
        raise RuntimeError(f"Could not reference {SOURCE}")
    rack = asset.GetChild("Rack")
    if not rack.IsValid():
        raise RuntimeError(f"Rack prim missing in {SOURCE}")

    bounds = UsdGeom.BBoxCache(
        Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render]
    ).ComputeWorldBound(rack).ComputeAlignedRange()
    if bounds.IsEmpty():
        raise RuntimeError(f"Rack bounds missing for {name}")
    center = bounds.GetMidpoint()
    base = Gf.Vec3d(center[0], center[1], bounds.GetMin()[2])
    parent.AddTranslateOp().Set(Gf.Vec3d(1.55, y, 0.752) - base)

    tubes = {
        child.GetName(): child
        for child in asset.GetChildren()
        if child.GetName().startswith("Tube_")
    }
    if len(tubes) != 12 or occupied.keys() - tubes.keys():
        raise RuntimeError(f"Unexpected tube layout for {name}")
    for tube_name, tube in tubes.items():
        imageable = UsdGeom.Imageable(tube)
        if tube_name not in occupied:
            imageable.MakeInvisible()
            continue
        imageable.MakeVisible()
        cap = UsdGeom.Gprim(tube.GetChild("Cap"))
        if not cap:
            raise RuntimeError(f"Missing cap for {tube.GetPath()}")
        cap.CreateDisplayColorAttr().Set(Vt.Vec3fArray([Gf.Vec3f(*COLORS[occupied[tube_name]])]))


def main():
    context = omni.usd.get_context()
    stage = context.get_stage()
    if stage is None:
        raise RuntimeError("Open the hospital scene first.")
    if stage.GetPrimAtPath(ROOT).IsValid():
        raise RuntimeError(f"Test group already exists at {ROOT}. Reopen the scene to reset.")
    if not SOURCE.is_file():
        raise FileNotFoundError(SOURCE)

    selection = context.get_selection().get_selected_prim_paths()
    old_racks = {}
    for path in selection:
        rack = rack_root(stage.GetPrimAtPath(path))
        old_racks[rack.GetPath()] = rack
    if len(old_racks) != 2:
        raise ValueError("Select exactly two different table racks in Stage.")

    earlier_test = stage.GetPrimAtPath("/InspectionTestRack")
    if earlier_test.IsValid():
        old_racks[earlier_test.GetPath()] = earlier_test

    session = stage.GetSessionLayer()
    scratch = Sdf.Layer.CreateAnonymous("four_inspection_racks.usda")
    previous_paths = list(session.subLayerPaths)
    session.subLayerPaths = [scratch.identifier, *previous_paths]
    try:
        with Usd.EditContext(stage, scratch):
            for name, y, occupied in CASES:
                configure_rack(stage, name, y, occupied)
            for rack in old_racks.values():
                UsdGeom.Imageable(rack).MakeInvisible()
                if UsdGeom.Imageable(rack).ComputeVisibility() != UsdGeom.Tokens.invisible:
                    raise RuntimeError(f"Could not hide {rack.GetPath()}")
    except Exception:
        session.subLayerPaths = previous_paths
        raise
    print(f"Placed {len(CASES)} racks under {ROOT}")
    print("Hidden:", *(str(path) for path in old_racks))


main()
