"""Compose the verified AMR hospital with the specimen handling station."""
from pathlib import Path

from pxr import Sdf, Usd, UsdUtils

PACKAGE = Path(__file__).resolve().parents[1]
HOSPITAL = Path(__file__).resolve().parents[5] / "isaacpjt" / "hospital"
STATION = HOSPITAL / "hospital_lobby_shared_reach.usda"
TEAM_SCENE = PACKAGE / "assets" / "hospital_lobby_shared_reach.usda"


def absolute_layer(path):
    source = Sdf.Layer.FindOrOpen(str(path))
    layer = Sdf.Layer.CreateAnonymous(path.name)
    layer.TransferContent(source)
    UsdUtils.ModifyAssetPaths(layer, source.ComputeAbsolutePath)
    return layer


def overlay(stage, source=STATION):
    """Replace only the workcell and its camera, retaining the team AMR stops."""
    layer = stage.GetRootLayer()
    station = absolute_layer(source)
    for path in ("/Hospital/Furniture/Collection", "/Hospital/SpecimenRacks",
                 "/Presentation/CollectionCCTV"):
        stage.RemovePrim(path)
        if not Sdf.CopySpec(station, Sdf.Path(path), layer, Sdf.Path(path)):
            raise RuntimeError(f"Could not copy mission prim {path}")


def planning_stage(scene=TEAM_SCENE):
    layer = absolute_layer(scene)
    stage = Usd.Stage.Open(layer)
    overlay(stage)
    return stage
