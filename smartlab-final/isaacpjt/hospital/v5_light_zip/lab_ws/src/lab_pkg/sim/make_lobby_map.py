"""Generate the Nav2 static occupancy map from the shared-reach hospital USD.

Run with Isaac Sim's Python or with Python and usd-core, numpy and Pillow.
"""
import argparse
import math
from pathlib import Path

import numpy as np
from PIL import Image
from pxr import Gf, Usd, UsdGeom, UsdPhysics, UsdUtils

PACKAGE = Path(__file__).resolve().parents[1]
SOURCE = PACKAGE.parents[3] / "final_scene" / "hospital_lobby_shared_reach.usda"
MAPS = PACKAGE / "maps"
RESOLUTION = 0.05
BORDER = 0.5
HEIGHT = (0.01, 0.90)
FLOOR = "/Hospital/Architecture/Floor"
MARKERS = {
    "Spawn": "/Hospital/AMR/NovaCarterSpawn",
    "Collection": "/Hospital/AMR/Stops/Collection",
    "LabA": "/Hospital/AMR/Stops/LabA",
    "LabB": "/Hospital/AMR/Stops/LabB",
}
# Nominal fallback only. Isaac startup measures the actual XY offset and writes a separate runtime file.
BASE_OFFSET_X = 0.234
FREE, OCCUPIED = 254, 0


def world_bounds(cache, prim):
    bounds = cache.ComputeWorldBound(prim).ComputeAlignedRange()
    if bounds.IsEmpty():
        raise ValueError(f"Empty collider bounds: {prim.GetPath()}")
    return np.asarray(bounds.GetMin()), np.asarray(bounds.GetMax())


def rasterize(stage):
    floor = stage.GetPrimAtPath(FLOOR)
    if not floor:
        raise ValueError(f"Hospital floor missing: {FLOOR}")
    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.proxy])
    floor_lo, floor_hi = world_bounds(cache, floor)
    origin = np.floor((floor_lo[:2] - BORDER) / RESOLUTION + 1e-8) * RESOLUTION
    upper = np.ceil((floor_hi[:2] + BORDER) / RESOLUTION - 1e-8) * RESOLUTION
    width, height = np.rint((upper - origin) / RESOLUTION).astype(int)

    # Fill the area outside the floor as occupied. Coordinates here go up in Y.
    grid = np.full((height, width), OCCUPIED, dtype=np.uint8)
    low = np.rint((floor_lo[:2] - origin) / RESOLUTION).astype(int)
    high = np.rint((floor_hi[:2] - origin) / RESOLUTION).astype(int)
    grid[low[1]:high[1], low[0]:high[0]] = FREE

    z_min, z_max = floor_hi[2] + np.asarray(HEIGHT)
    count = 0
    for prim in Usd.PrimRange(stage.GetPrimAtPath("/Hospital")):
        if prim.GetPath().HasPrefix("/Hospital/Researchers"):
            continue  # dynamic obstacles only, not part of static map
        if not prim.HasAPI(UsdPhysics.CollisionAPI):
            continue
        collision = UsdPhysics.CollisionAPI(prim)
        if collision.GetCollisionEnabledAttr().Get() is False:
            continue
        # Moving robot-arm links belong in the live lidar layer, not the static map.
        if "M0609_2FG14" in prim.GetPath().pathString.split("/"):
            continue
        lo, hi = world_bounds(cache, prim)
        if hi[2] <= z_min or lo[2] >= z_max:
            continue
        # Mark every cell overlapped by the conservative projected collider bounds.
        low = np.maximum(np.floor((lo[:2] - origin) / RESOLUTION + 1e-8).astype(int), 0)
        high = np.minimum(np.ceil((hi[:2] - origin) / RESOLUTION - 1e-8).astype(int), [width, height])
        if (low < high).all():
            grid[low[1]:high[1], low[0]:high[0]] = OCCUPIED
            count += 1
    if not count:
        raise ValueError("No obstacle colliders were found")
    return grid, origin, count


def read_markers(stage, grid, origin):
    cache = UsdGeom.XformCache()
    height, width = grid.shape
    stops = {}
    for name, path in MARKERS.items():
        prim = stage.GetPrimAtPath(path)
        if not prim:
            raise ValueError(f"AMR marker missing: {path}")
        transform = cache.GetLocalToWorldTransform(prim)
        x, y, _ = transform.ExtractTranslation()
        forward = transform.TransformDir(Gf.Vec3d(1, 0, 0))
        heading = prim.GetAttribute("hospital:headingDeg")
        # Keep the floor label orientation independent of the navigation heading.
        yaw = math.radians(heading.Get()) if heading and heading.HasAuthoredValueOpinion() else math.atan2(forward[1], forward[0])
        base_x = x + BASE_OFFSET_X * math.cos(yaw)
        base_y = y + BASE_OFFSET_X * math.sin(yaw)
        col, row = np.floor((np.asarray([base_x, base_y]) - origin) / RESOLUTION).astype(int)
        if not (0 <= col < width and 0 <= row < height and grid[row, col] == FREE):
            raise ValueError(f"{name} base_link lies outside mapped free space: ({base_x:.3f}, {base_y:.3f})")
        stops[name] = (x, y, yaw)
        print(f"[map] {name}: base_link ({base_x:.3f}, {base_y:.3f}, {math.degrees(yaw):.1f} deg) free")
    return stops


def save_points(stops, output):
    x, y, yaw = stops["Spawn"]
    lines = [
        "# Generated with the occupancy map from the hospital USD markers.",
        "amcl:",
        "  ros__parameters:",
        "    initial_pose:",
        f"      x: {x + BASE_OFFSET_X * math.cos(yaw):.6f}",
        f"      y: {y + BASE_OFFSET_X * math.sin(yaw):.6f}",
        "      z: 0.0",
        f"      yaw: {yaw:.10f}",
        "send_goal:",
        "  ros__parameters:",
        f"    base_offset_x: {BASE_OFFSET_X:.3f}",
        "    base_offset_y: 0.0",
        "    stops:",
    ]
    for name, (x, y, yaw) in stops.items():
        if name == "Spawn":
            continue
        lines.append(f"      {name}: [{x:.6f}, {y:.6f}, {math.degrees(yaw):.6f}]")
    path = output / "hospital_lobby_points.yaml"
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")
    print(f"[map] {path}")


def save(grid, origin, output):
    output.mkdir(parents=True, exist_ok=True)
    png = output / "hospital_lobby.png"
    yaml = output / "hospital_lobby.yaml"
    Image.fromarray(grid[::-1]).save(png)
    yaml.write_text(
        f"image: {png.name}\n"
        f"mode: trinary\n"
        f"resolution: {RESOLUTION}\n"
        f"origin: [{origin[0]:.3f}, {origin[1]:.3f}, 0.0]\n"
        "negate: 0\n"
        "occupied_thresh: 0.65\n"
        "free_thresh: 0.196\n",
        encoding="utf-8",
    )
    print(f"[map] {yaml} ({grid.shape[1]} x {grid.shape[0]} px)")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--lobby", type=Path, default=SOURCE)
    parser.add_argument("--output-dir", type=Path, default=MAPS)
    args = parser.parse_args()
    lobby = str(args.lobby.expanduser().resolve())
    stage = Usd.Stage.Open(lobby)
    if not stage or (hasattr(stage, "GetCompositionErrors") and stage.GetCompositionErrors()):
        raise ValueError(f"Could not compose the hospital USD: {args.lobby}")
    if not hasattr(stage, "GetCompositionErrors"):
        _, _, unresolved = UsdUtils.ComputeAllDependencies(lobby)
        if unresolved:
            raise ValueError(f"Missing USD dependencies: {unresolved}")
    if UsdGeom.GetStageMetersPerUnit(stage) != 1.0 or UsdGeom.GetStageUpAxis(stage) != UsdGeom.Tokens.z:
        raise ValueError("The hospital must use meters and Z-up")
    grid, origin, count = rasterize(stage)
    stops = read_markers(stage, grid, origin)
    save(grid, origin, args.output_dir)
    save_points(stops, args.output_dir)
    print(f"[map] {count} obstacle colliders")


if __name__ == "__main__":
    main()
