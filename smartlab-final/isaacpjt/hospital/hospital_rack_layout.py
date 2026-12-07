"""Populate the V5 hospital's staging racks at startup."""

from pathlib import Path

from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics

RACK_ASSET = Path(__file__).resolve().parents[1] / "specimen_lab/loaded-blood-tube-rack.usda"
POCKETED_RACK_ASSET = RACK_ASSET.with_name("loaded-blood-tube-rack-pocketed.usda")
ROOT = "/Hospital/StageRacks"
COLORS = {"Red": (.9, .05, .05), "Blue": (.05, .15, .9)}
TABLE_RACKS = {
    "Red": (2.57, 3.17), "Blue": (2.57, 2.83),
    "RedOverflow": (2.57, 3.39), "BlueOverflow": (2.57, 2.61),
}


def add_rack(stage, name, xy, asset, dynamic=False):
    holder = UsdGeom.Xform.Define(stage, f"{ROOT}/{name}")
    holder.AddTranslateOp().Set(Gf.Vec3d(xy[0]-.06, xy[1]-.04, .75))
    rack = stage.DefinePrim(holder.GetPath().AppendChild("Rack"), "Xform")
    rack.GetReferences().AddReference(str(asset), "/LoadedTubeRack/Rack")
    UsdPhysics.RigidBodyAPI(rack).CreateKinematicEnabledAttr(not dynamic)
    return rack


def add_tubes(stage, parent, layout, *, dynamic=False):
    for index, color in enumerate(layout):
        if color is None:
            continue
        row, col = divmod(index, 4)
        name = f"Tube_{row+1}_{col+1}"
        tube = stage.DefinePrim(parent.GetPath().AppendChild(name), "Xform")
        tube.GetReferences().AddReference(str(RACK_ASSET), f"/LoadedTubeRack/{name}")
        if dynamic:
            xf = UsdGeom.Xformable(tube)
            world = xf.ComputeLocalToWorldTransform(Usd.TimeCode.Default())
            op = xf.AddTransformOp(opSuffix="initialWorld")
            op.Set(world)
            xf.SetXformOpOrder([op], resetXformStack=True)
        else:
            tube.RemoveAPI(UsdPhysics.RigidBodyAPI)
            tube.RemoveAPI(UsdPhysics.MassAPI)
            for child in tube.GetChildren():
                child.RemoveAPI(UsdPhysics.CollisionAPI)
        UsdGeom.Gprim(tube.GetChild("Cap")).CreateDisplayColorAttr().Set([Gf.Vec3f(*COLORS[color])])


def populate(stage, rng, *, dynamic=False, handoff=False, pocketed=False):
    # Write initial transforms into the same layer where PhysX publishes poses.
    with Usd.EditContext(stage, stage.GetRootLayer()):
        stage.RemovePrim(f"{ROOT}/Conveyor")
        rack_asset = POCKETED_RACK_ASSET if pocketed else RACK_ASSET
        if pocketed:
            for name in TABLE_RACKS:
                rack = stage.GetPrimAtPath(f"{ROOT}/{name}/Rack")
                if not rack or not rack.GetReferences().SetReferences([
                    Sdf.Reference(str(rack_asset), "/LoadedTubeRack/Rack")
                ]):
                    raise RuntimeError(f"Could not install pocketed rack at {ROOT}/{name}/Rack")
        for color in COLORS:
            parent = stage.GetPrimAtPath(f"{ROOT}/{color}/Rack")
            for child in parent.GetChildren():
                if child.GetName().startswith("Tube_"):
                    stage.RemovePrim(child.GetPath())
            empty = set() if handoff and color == "Red" else set(rng.sample(range(12), 3))
            add_tubes(stage, parent, [None if i in empty else color for i in range(12)], dynamic=dynamic or (handoff and color == "Red"))
            print(f"[racks] {color} empty: {[f'{i//4+1}-{i%4+1}' for i in sorted(empty)]}", flush=True)

        if handoff:
            return
        x, y, yaw = rng.uniform(1.57, 1.63), rng.uniform(3.84, 4.02), rng.uniform(0.,360.)
        rack = add_rack(stage, "Conveyor", (x,y), rack_asset, dynamic=True)
        holder = UsdGeom.Xform(rack.GetParent())
        holder.GetOrderedXformOps()[0].Set(Gf.Vec3d(x,y,.752))
        holder.AddRotateZOp().Set(yaw)
        holder_xf = UsdGeom.Xformable(rack)
        holder_xf.AddTranslateOp().Set(Gf.Vec3d(-.06,-.04,0.))
        layout = ["Red"]*5 + ["Blue"]*5 + [None]*2
        rng.shuffle(layout)
        add_tubes(stage, rack, layout, dynamic=dynamic)
        print(f"[racks] conveyor center=({x:.3f},{y:.3f}) yaw={yaw:.1f} slots={layout}", flush=True)
