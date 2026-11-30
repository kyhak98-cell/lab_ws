"""Run the shared-reach hospital with Nova Carter ROS and its specimen deck.

With the project directory layout:
    isaac_python src/lab_pkg/sim/load_lobby_carter.py

The default hospital USD is bundled with the matching Nav2 map.
The optional contents of an existing specimen rack asset can be loaded with
--rack; the empty deck is the default.
"""
import argparse
import json
import math
import os
import sys
from pathlib import Path


def parse_args():
    opener = globals().get("HOSPITAL_OPENER", False)
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--lobby", type=Path, help="Path to the hospital USDA")
    parser.add_argument("--robot-usd", help="Override the NVIDIA Nova Carter ROS USD path")
    parser.add_argument("--overview", action="store_true", help="Use the hospital top camera")
    playback = parser.add_mutually_exclusive_group()
    playback.add_argument("--play", dest="play", action="store_true", help="Start physics immediately")
    playback.add_argument("--paused", dest="play", action="store_false", help="Wait for Play")
    parser.add_argument("--cctv", action=argparse.BooleanOptionalAction, help="Publish collection CCTV")
    parser.add_argument("--points-file", type=Path, default=Path(os.environ.get("LAB_POINTS_FILE", str(Path.home()/".ros/lab_pkg/calibrated_points.yaml"))), help="Runtime calibration shared with Nav2")
    parser.add_argument("--inspection-mission", action="store_true", help="Fill, inspect, load TargetA and dispatch to LabA")
    parser.add_argument("--rack", action="store_true", help="Add the existing specimen rack asset")
    parser.set_defaults(play=not opener, cctv=True)
    opts = parser.parse_args()
    if opts.inspection_mission and (opts.rack or opts.cctv is False):
        parser.error("--inspection-mission requires an empty deck and CCTV")
    return opts


args = parse_args()

from isaacsim import SimulationApp

simulation_app = SimulationApp({"headless": False})

# ---- imports that need the running app ----
import numpy as np
import omni.timeline
import omni.usd
from isaacsim.core.api import World
from isaacsim.core.prims import RigidPrim, SingleArticulation, SingleRigidPrim, SingleXFormPrim
from isaacsim.core.utils.extensions import enable_extension
from isaacsim.core.utils.stage import add_reference_to_stage, is_stage_loading
from omni.kit.viewport.utility import get_active_viewport
from isaacsim.storage.native import get_assets_root_path
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics

enable_extension("isaacsim.core.nodes")
enable_extension("isaacsim.ros2.bridge")  # Nova_Carter_ROS.usd has ROS 2 Action Graphs
simulation_app.update()

HERE = Path(__file__).resolve().parent
PROJECT_ASSETS = HERE.parent / "assets"
sys.path.insert(0, str(HERE))
import platform_geometry as geo  # noqa: E402
from workspace_paths import hospital_usd


def lobby_path():
    if args.lobby:
        return args.lobby.expanduser().resolve()
    return hospital_usd()


def support_asset(name):
    candidates = (LOBBY_USD.parent / name, PROJECT_ASSETS / name, HERE / name)
    return next((path for path in candidates if path.is_file()), LOBBY_USD.parent / name)

# ---- User settings (metres) ----
LOBBY_FILENAME = "hospital_lobby_shared_reach.usda"
LOBBY_USD = lobby_path()
LOBBY_PATH = "/Hospital"
SPAWN_PRIM = LOBBY_PATH + "/AMR/NovaCarterSpawn"  # marker inside the lobby asset
ROBOT_PATH = "/World/Nova_Carter_ROS"
ROBOT_REL_URL = "/Isaac/Samples/ROS2/Robots/Nova_Carter_ROS.usd"
ROBOT_OVERRIDE = args.robot_usd
MOUNT_HEIGHT = 0.260     # measure the real Nova Carter mounting surface and change
GROUND_Z = 0.0           # floor height in world coordinates
DECK_OFFSET_X = 0.0      # deck centred on the chassis footprint (+X = forward)
DECK_OFFSET_Y = 0.0
STAND_NAME_PREFIX = "Stand"  # rack/stand prims beside each stop (StandLower, Stand, ...)
ATTACH_DECK = True                  # False: bare Nova Carter (for isolating physics issues)
ADD_RACK = args.rack                # needs ATTACH_DECK
ADJUST_MASS = True                  # add deck mass + COM shift to the chassis; inertia is left unchanged
RACK_USD = support_asset("loaded-blood-tube-rack.usda")  # 120 x 80 x 78 mm, origin at a bottom corner
RACK_PATH = "/World/SpecimenRack"   # separate rigid bodies (rack + 12 tubes), NOT attached to the robot
RACK_SIZE_XY = (0.120, 0.080)
RACK_HEIGHT = 0.078
RACK_DROP_GAP = 0.002               # spawn 2 mm above the pad, gravity seats it
PUBLISH_CLOCK = True                # Nova_Carter_ROS.usd has no /clock publisher; Nav2 needs it
MONITOR_PERIOD_S = 0.1              # rack check rate (sim time)
SLIP_WARN_M = 0.02                  # horizontal slide on the deck
TUBE_TILT_WARN_DEG = 20.0
SAVE_STAGE_AS = ""       # e.g. str(LOBBY_USD.with_name("lobby_with_carter.usda")) to save the result
# --------------------------------


def setup_stage():
    if not LOBBY_USD.is_file():
        raise FileNotFoundError(f"Hospital USD missing: {LOBBY_USD}")
    arm_asset = LOBBY_USD.with_name("M0609_2FG14_LTip.usd")
    if not arm_asset.is_file():
        raise FileNotFoundError(f"Place the manipulator USD beside the hospital USD: {arm_asset}")

    context = omni.usd.get_context()
    context.new_stage()
    simulation_app.update()
    stage = context.get_stage()
    # Compose all root prims, including /Presentation cameras and lights.
    if args.inspection_mission:
        from mission_stage import planning_stage
        scene = planning_stage(LOBBY_USD)
        stage.GetRootLayer().subLayerPaths.append(scene.GetRootLayer().identifier)
    else:
        stage.GetRootLayer().subLayerPaths.append(str(LOBBY_USD))
    simulation_app.update()
    while simulation_app.is_running() and is_stage_loading():
        simulation_app.update()
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdPhysics.SetStageKilogramsPerUnit(stage, 1.0)
    stage.SetDefaultPrim(stage.GetPrimAtPath(LOBBY_PATH))
    UsdGeom.Xform.Define(stage, "/World")
    print(f"[lobby] {LOBBY_USD} -> {LOBBY_PATH}", flush=True)
    return stage


def spawn_pose(stage):
    prim = stage.GetPrimAtPath(SPAWN_PRIM)
    if not prim:
        raise RuntimeError(f"Nova Carter spawn marker missing: {SPAWN_PRIM}")
    m = UsdGeom.XformCache(Usd.TimeCode.Default()).GetLocalToWorldTransform(prim)
    t = m.ExtractTranslation()
    q = m.ExtractRotationQuat()  # Gf.Quatd
    pos = np.array([t[0], t[1], t[2]])
    quat = np.array([q.GetReal(), *q.GetImaginary()])  # w, x, y, z
    yaw = math.degrees(2 * math.atan2(quat[3], quat[0]))
    print(f"[spawn] pos={pos.round(3).tolist()} yaw={yaw:.1f} deg")
    return pos, quat


def add_robot(stage, pos, quat):
    if ROBOT_OVERRIDE:
        url = ROBOT_OVERRIDE
    else:
        root = get_assets_root_path()
        if not root:
            raise RuntimeError("NVIDIA assets root unavailable. Set ROBOT_OVERRIDE.")
        url = root.rstrip("/") + ROBOT_REL_URL
    add_reference_to_stage(url, ROBOT_PATH)
    simulation_app.update()
    while simulation_app.is_running() and is_stage_loading():
        simulation_app.update()
    SingleXFormPrim(ROBOT_PATH).set_world_pose(position=pos, orientation=quat)
    print(f"[robot] {url} -> {ROBOT_PATH}")


def find_chassis(stage):
    robot = stage.GetPrimAtPath(ROBOT_PATH)
    for p in Usd.PrimRange(robot):
        if p.GetName().lower() == "chassis_link" and p.HasAPI(UsdPhysics.RigidBodyAPI):
            return p
    raise RuntimeError(f"No rigid-body chassis_link under {ROBOT_PATH}")


def bbox_center(prim):
    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render])
    r = cache.ComputeWorldBound(prim).ComputeAlignedRange()
    if r.IsEmpty():
        raise RuntimeError(f"Empty bounding box: {prim.GetPath()}")
    return r.GetMidpoint(), r.GetSize()


def visible_bounds(root, chassis):
    """Bounds of visible physical meshes, expressed in chassis axes, not collision proxies."""
    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render], useExtentsHint=False)
    transforms = UsdGeom.XformCache()
    world_to_chassis = transforms.GetLocalToWorldTransform(chassis).GetInverse()
    bounds = []
    for prim in Usd.PrimRange(root, Usd.TraverseInstanceProxies()):
        if not prim.IsA(UsdGeom.Gprim):
            continue
        imageable = UsdGeom.Imageable(prim)
        if imageable.ComputeVisibility() == UsdGeom.Tokens.invisible:
            continue
        if imageable.ComputePurpose() not in (UsdGeom.Tokens.default_, UsdGeom.Tokens.render):
            continue
        path = str(prim.GetPath()).lower()
        if any(word in path for word in ('/collisions/', '/collision/', '/debug/', '/visualization/', 'frustum', 'pointcloud')):
            continue
        if prim.IsA(UsdGeom.Points) or prim.IsA(UsdGeom.Curves):
            continue
        if prim.IsA(UsdGeom.Mesh):
            points = UsdGeom.Mesh(prim).GetPointsAttr().Get()
            if points is not None and len(points):
                # USD uses row vectors. Transform the mesh, not its local AABB.
                matrix = np.asarray(transforms.GetLocalToWorldTransform(prim) * world_to_chassis)
                vertices = np.asarray(points) @ matrix[:3, :3] + matrix[3, :3]
                if np.isfinite(vertices).all():
                    bounds.append((vertices.min(axis=0), vertices.max(axis=0), str(prim.GetPath())))
                    continue
        r = cache.ComputeRelativeBound(prim, chassis).ComputeAlignedRange()
        if not r.IsEmpty():
            bounds.append((np.asarray(r.GetMin()), np.asarray(r.GetMax()), str(prim.GetPath())))
    if not bounds:
        raise RuntimeError(f"No visible physical geometry under {root.GetPath()}")
    return bounds


# Shared pure-Python validation; Isaac need not import ROS packages.
sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "lab_pkg"))
from nav_safety import nominal_footprint, valid_footprint


def footprint_geometry(stage, chassis):
    robot = stage.GetPrimAtPath(ROBOT_PATH)
    bounds = visible_bounds(robot, chassis)
    vlo = np.min([v[0] for v in bounds], axis=0)
    vhi = np.max([v[1] for v in bounds], axis=0)
    center = (vlo + vhi) / 2
    center[2] = 0.0
    # Deck has its own mounting datum: visible chassis, not aggregate collider bounds.
    chassis_bounds = visible_bounds(chassis, chassis)
    dlo = np.min([v[0] for v in chassis_bounds], axis=0)
    dhi = np.max([v[1] for v in chassis_bounds], axis=0)
    deck_center = (dlo + dhi) / 2
    deck_center[2] = 0.0
    # Collision bounds are only used for the navigation envelope, never for centering.
    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.proxy, UsdGeom.Tokens.render])
    for prim in Usd.PrimRange(robot, Usd.TraverseInstanceProxies()):
        if not prim.IsA(UsdGeom.Gprim) or not prim.HasAPI(UsdPhysics.CollisionAPI):
            continue
        if UsdPhysics.CollisionAPI(prim).GetCollisionEnabledAttr().Get() is False:
            continue
        r = cache.ComputeRelativeBound(prim, chassis).ComputeAlignedRange()
        if not r.IsEmpty():
            low, high = np.asarray(r.GetMin()), np.asarray(r.GetMax())
            # Reject non-vehicle-scale collision bounds (e.g. 100 m proxy).
            if (not np.all(np.isfinite([low, high])) or
                np.any((high-low)[:2] > 1.15) or
                np.any(low[:2] < vlo[:2]-.25) or np.any(high[:2] > vhi[:2]+.25)):
                print(f"[footprint] ignoring oversized/nonlocal bound: {prim.GetPath()} {low[:2]} .. {high[:2]}", flush=True)
                continue
            bounds.append((low, high, str(prim.GetPath())))
    lo = np.min([v[0] for v in bounds], axis=0)
    hi = np.max([v[1] for v in bounds], axis=0)
    min_y = min(bounds, key=lambda bound: bound[0][1])
    max_y = max(bounds, key=lambda bound: bound[1][1])
    print(
        f"[footprint measurement] visible width={vhi[1]-vlo[1]:.3f} m; "
        f"vehicle envelope width={hi[1]-lo[1]:.3f} m\n"
        f"[footprint measurement] Y min {lo[1]:+.3f} m: {min_y[2]}\n"
        f"[footprint measurement] Y max {hi[1]:+.3f} m: {max_y[2]}",
        flush=True,
    )
    print(f"[parking] visible vehicle bounds XY={vlo[:2]} .. {vhi[:2]}, centre={center[:2]}")
    print(f"[deck] visible chassis mounting centre={deck_center[:2]}")
    return center, deck_center, lo, hi


def align_robot_to_spawn(stage, chassis, spawn_pos, local_center):
    center = chassis_frame(chassis).Transform(Gf.Vec3d(*local_center))
    dx, dy = spawn_pos[0] - center[0], spawn_pos[1] - center[1]
    robot = SingleXFormPrim(ROBOT_PATH)
    pos, quat = robot.get_world_pose()
    robot.set_world_pose(position=np.array([pos[0] + dx, pos[1] + dy, pos[2]]), orientation=quat)
    simulation_app.update()
    print(f"[align] footprint centre correction ({dx:+.4f}, {dy:+.4f}) m")


def base_in_chassis(stage, chassis):
    """Prefer an authored base_link frame; otherwise use the drive axle convention."""
    cache = UsdGeom.XformCache()
    inv = chassis_frame(chassis).GetInverse()
    prims = list(Usd.PrimRange(stage.GetPrimAtPath(ROBOT_PATH), Usd.TraverseInstanceProxies()))
    frames = [p for p in prims if p.GetName().lower() == "base_link" and p.IsA(UsdGeom.Xformable)]
    if len(frames) == 1:
        m = cache.GetLocalToWorldTransform(frames[0])
        # The existing Nav2 convention assumes base_link and chassis share heading.
        heading = inv.TransformDir(m.TransformDir(Gf.Vec3d(1, 0, 0))).GetNormalized()
        if (heading-Gf.Vec3d(1,0,0)).GetLength() > .01:
            raise RuntimeError("base_link heading differs from chassis heading; inspect ROS TF")
        return np.asarray(inv.Transform(m.ExtractTranslation())), "USD base_link"
    wheels = [p for p in prims if p.HasAPI(UsdPhysics.RigidBodyAPI) and "wheel" in p.GetName().lower() and "caster" not in p.GetName().lower()]
    left = [p for p in wheels if "left" in p.GetName().lower()]
    right = [p for p in wheels if "right" in p.GetName().lower()]
    if len(left) == len(right) == 1:
        axle = [np.asarray(inv.Transform(cache.GetLocalToWorldTransform(p).ExtractTranslation())) for p in (left[0],right[0])]
        return (axle[0]+axle[1])/2, "drive axle (verify ROS TF base_link)"
    raise RuntimeError("Cannot identify base_link or left/right drive wheels; inspect Nova Carter USD")


def publish_calibration(stage, center, deck_center, base, lo, hi, spawn, yaw):
    offset = base[:2] - center[:2]
    c, sn = math.cos(yaw), math.sin(yaw)
    bx = spawn[0] + c*offset[0] - sn*offset[1]
    by = spawn[1] + sn*offset[0] + c*offset[1]
    lines = ["# Measured at Isaac Sim startup; metres/radians (stops yaw in degrees).",
             "amcl:", "  ros__parameters:", "    initial_pose:",
             f"      x: {bx:.9f}", f"      y: {by:.9f}", "      z: 0.0", f"      yaw: {yaw:.10f}",
             "send_goal:", "  ros__parameters:", f"    base_offset_x: {offset[0]:.9f}",
             f"    base_offset_y: {offset[1]:.9f}", "    stops:"]
    cache = UsdGeom.XformCache()
    for name in ("Collection", "LabA", "LabB"):
        prim = stage.GetPrimAtPath(f"/Hospital/AMR/Stops/{name}")
        t = cache.GetLocalToWorldTransform(prim).ExtractTranslation()
        heading = prim.GetAttribute("hospital:headingDeg").Get()
        lines.append(f"      {name}: [{t[0]:.9f}, {t[1]:.9f}, {heading:.9f}]")
    # Conservative union of measured chassis, deck and original navigation envelope.
    low = np.minimum(lo[:2], deck_center[:2]-[geo.DECK_X/2,geo.DECK_Y/2])-base[:2]
    high = np.maximum(hi[:2], deck_center[:2]+[geo.DECK_X/2,geo.DECK_Y/2])-base[:2]
    nominal = np.asarray(nominal_footprint(*offset))
    low = np.minimum(low, nominal.min(axis=0)); high = np.maximum(high, nominal.max(axis=0))
    footprint = [[float(high[0]),float(high[1])],[float(high[0]),float(low[1])],
                 [float(low[0]),float(low[1])],[float(low[0]),float(high[1])]]
    if not valid_footprint(footprint):
        print(f"[footprint] WARNING: invalid model bounds {footprint}; using nominal envelope", flush=True)
        footprint = nominal.tolist()
    if not valid_footprint(footprint):
        raise RuntimeError("Invalid nominal footprint; check base offset")
    for name in ("local_costmap", "global_costmap"):
        lines += [f"{name}:", f"  {name}:", "    ros__parameters:", f"      footprint: '{json.dumps(footprint)}'"]
    path = args.points_file.expanduser().resolve()
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix('.tmp')
    tmp.write_text("\n".join(lines)+"\n", encoding="utf-8")
    tmp.replace(path)
    print(f"[calibration] {path} offset XY={offset} footprint={footprint}", flush=True)


def chassis_frame(chassis):
    return UsdGeom.XformCache(Usd.TimeCode.Default()).GetLocalToWorldTransform(chassis)


def log_wheels(stage, chassis, deck_center):
    """Print wheel links in the chassis frame (+X forward), relative to the deck centre."""
    inv = chassis_frame(chassis).GetInverse()
    dc = inv.Transform(deck_center)
    for p in Usd.PrimRange(stage.GetPrimAtPath(ROBOT_PATH)):
        n = p.GetName().lower()
        if ("wheel" in n or "caster" in n) and p.HasAPI(UsdPhysics.RigidBodyAPI):
            w = inv.Transform(UsdGeom.XformCache().GetLocalToWorldTransform(p).ExtractTranslation())
            print(f"[wheel] {p.GetName():28s} x={w[0] - dc[0]:+.3f} y={w[1] - dc[1]:+.3f} m (from deck centre)")


def log_stand(stage, chassis, deck_center):
    """Compare deck centre with the nearest stand, along the robot heading."""
    lobby = stage.GetPrimAtPath(LOBBY_PATH)
    stands = [p for p in Usd.PrimRange(lobby)
              if p.GetName().startswith(STAND_NAME_PREFIX) and p.IsA(UsdGeom.Xform)]
    if not stands:
        print("[stand] WARNING: no stand prims found"); return
    plates = [p.GetChild("BareMountingPlate") for p in stands]
    plates = [p for p in plates if p]
    if not plates:
        print("[stand] WARNING: no mounting plates found")
        return
    best = min(plates, key=lambda p: (bbox_center(p)[0] - deck_center).GetLength())
    sc, _ = bbox_center(best)
    fwd = chassis_frame(chassis).TransformDir(Gf.Vec3d(1, 0, 0)).GetNormalized()
    d = sc - deck_center
    along = d * fwd
    side = math.hypot(d[0], d[1]) if abs(along) < 1e-9 else math.sqrt(max(d[0] ** 2 + d[1] ** 2 - along ** 2, 0))
    ok = "OK" if abs(along) <= 0.005 else "MISALIGNED"
    print(f"[stand] {best.GetPath()} centre=({sc[0]:.3f}, {sc[1]:.3f})  deck centre=({deck_center[0]:.3f}, {deck_center[1]:.3f})")
    print(f"[stand] offset along heading={along:+.3f} m, sideways gap={side:.3f} m -> {ok}")


def correct_explicit_mass(chassis, parts, local):
    """Copied from build_nova_carter_loaded.py.
    If the chassis has an explicit mass, PhysX ignores child collider masses,
    so add the deck mass/COM/inertia to the chassis once.
    """
    api = UsdPhysics.MassAPI(chassis)
    if not chassis.HasAPI(UsdPhysics.MassAPI):
        print("[mass] Chassis has no MassAPI; collider masses will be used by PhysX."); return
    ma = api.GetMassAttr(); m = ma.Get()
    if not ma.HasAuthoredValueOpinion() or not m or m <= 0:
        print("[mass] No positive explicit chassis mass; PhysX computes mass from shapes."); return

    def nvec(v): return np.array(tuple(v), dtype=float)
    ca = api.GetCenterOfMassAttr(); ia = api.GetDiagonalInertiaAttr(); qa = api.GetPrincipalAxesAttr()
    c = ca.Get(); d = ia.Get(); quat = qa.Get()
    added = sum(q["mass"] for q in parts)
    if c is not None and np.isfinite(nvec(c)).all():
        c0 = nvec(c)
        centers = [nvec(local.Transform(Gf.Vec3d(*q["center"]))) for q in parts]
        cnew = (m * c0 + sum((q["mass"] * v for q, v in zip(parts, centers)), np.zeros(3))) / (m + added)
        if False:  # inertia re-computation disabled: suspected cause of wobble while turning
            def parallel(mass, r): return mass * ((r @ r) * np.eye(3) - np.outer(r, r))
            rot = (Gf.Rotation(Gf.Quatd(float(quat.GetReal()), Gf.Vec3d(*tuple(quat.GetImaginary()))))
                   if quat is not None and math.isfinite(quat.GetReal()) and quat.GetLength() > 1e-8
                   else Gf.Rotation())

            def basis(transform):
                return np.column_stack([nvec(transform(Gf.Vec3d(*v))) for v in ((1, 0, 0), (0, 1, 0), (0, 0, 1))])
            r0 = basis(rot.TransformDir)
            I = r0 @ np.diag(nvec(d)) @ r0.T + parallel(m, c0 - cnew)
            for q, center in zip(parts, centers):
                a, b, h = q["size"]; mass = q["mass"]
                if q["kind"] == "Cylinder":
                    radius = a / 2; axial = mass * radius ** 2 / 2; radial = mass * (3 * radius ** 2 + h * h) / 12
                    diag = [radial] * 3; diag["XYZ".index(q["axis"])] = axial
                    R = basis(local.TransformDir)
                else:
                    diag = mass / 12 * np.array([b * b + h * h, a * a + h * h, a * a + b * b])
                    r = Gf.Rotation(Gf.Vec3d(0, 1, 0), q["angle"])
                    R = basis(lambda v: local.TransformDir(r.TransformDir(v)))
                I += R @ np.diag(diag) @ R.T + parallel(mass, center - cnew)
            eig, V = np.linalg.eigh(I)
            if np.linalg.det(V) < 0: V[:, 0] *= -1
            qrot = Gf.Matrix3d(*V.T.flatten().tolist()).ExtractRotation().GetQuat()
            ia.Set(Gf.Vec3f(*eig.tolist()))
            qa.Set(Gf.Quatf(qrot.GetReal(), Gf.Vec3f(*tuple(qrot.GetImaginary()))))
            print("[mass] Updated explicit inertia with deck estimates.")
        print("[mass] Original inertia kept for stability; validate turning with the enlarged deck.")
        ca.Set(Gf.Vec3f(*cnew.tolist()))
    else:
        print("[mass] WARNING: source COM unavailable; COM/inertia may need recalibration.")
    ma.Set(float(m + added))
    print(f"[mass] Chassis {m:.3f} -> {m + added:.3f} kg (deck estimate).")


def deck_asset():
    if abs(MOUNT_HEIGHT - geo.DEFAULT_MOUNT_Z) < 1e-9:
        path = support_asset("specimen_deck.usda")
        if not path.is_file():
            geo.write_asset(path, MOUNT_HEIGHT)
    else:
        path = LOBBY_USD.parent / f"specimen_deck_mount_{round(MOUNT_HEIGHT * 1000)}mm.usda"
        geo.write_asset(path, MOUNT_HEIGHT)
    return path


def attach_deck(stage, chassis, local_center):
    if chassis.IsInstanceProxy() or chassis.IsInstance():
        raise RuntimeError("chassis_link is instanced; cannot add the deck under it.")
    world = UsdGeom.XformCache(Usd.TimeCode.Default()).GetLocalToWorldTransform(chassis)
    axes = [world.TransformDir(Gf.Vec3d(*v)) for v in ((1, 0, 0), (0, 1, 0), (0, 0, 1))]
    if any(abs(v.GetLength() - 1) > 1e-4 for v in axes) or (axes[2] - Gf.Vec3d(0, 0, 1)).GetLength() > 1e-3:
        raise RuntimeError("Chassis must be upright with unit world scale.")

    # Deck asset is authored in floor coordinates (pad top = 0.750 m above floor),
    # so place its origin on the floor under the chassis, then express it in chassis space.
    t = world.Transform(Gf.Vec3d(*local_center))  # same centre as parking calibration
    off = axes[0] * DECK_OFFSET_X + axes[1] * DECK_OFFSET_Y
    desired = Gf.Matrix4d(1)
    desired.SetRotate(world.ExtractRotation())
    desired.SetTranslateOnly(Gf.Vec3d(t[0] + off[0], t[1] + off[1], GROUND_Z))
    local = desired * world.GetInverse()

    asset = deck_asset()
    deck_path = chassis.GetPath().AppendChild("SpecimenDeck")
    deck = UsdGeom.Xform.Define(stage, deck_path)
    if not deck.GetPrim().GetReferences().AddReference(str(asset), Sdf.Path("/SpecimenDeck")):
        raise RuntimeError(f"Could not reference the deck USD: {asset}")
    deck.MakeMatrixXform().Set(local)
    try:
        if ADJUST_MASS:
            correct_explicit_mass(chassis, geo.parts(MOUNT_HEIGHT), local)
        else:
            print("[mass] skipped (ADJUST_MASS = False)")
    except Exception as e:
        print(f"[mass] WARNING: mass/inertia adjustment failed: {e}. Verify before driving.")
    top = desired.Transform(Gf.Vec3d(0, 0, geo.DECK_Z))
    print(f"[deck] {deck_path} ({asset.name}); pad top={top[2]:.3f} m; guide top={top[2] + 0.045:.3f} m")
    return Gf.Vec3d(top[0], top[1], top[2])


def add_rack(stage, chassis, deck_center):
    """Place the rack centred on the pad, aligned with the chassis heading."""
    if not RACK_USD.is_file():
        raise FileNotFoundError(f"Rack asset not found: {RACK_USD}")
    rot = UsdGeom.XformCache(Usd.TimeCode.Default()).GetLocalToWorldTransform(chassis).ExtractRotation()
    corner = rot.TransformDir(Gf.Vec3d(-RACK_SIZE_XY[0] / 2, -RACK_SIZE_XY[1] / 2, 0))
    pos = Gf.Vec3d(deck_center[0] + corner[0], deck_center[1] + corner[1], deck_center[2] + RACK_DROP_GAP)
    add_reference_to_stage(str(RACK_USD), RACK_PATH)
    m = Gf.Matrix4d(1)
    m.SetRotate(rot)
    m.SetTranslateOnly(pos)
    UsdGeom.Xformable(stage.GetPrimAtPath(RACK_PATH)).MakeMatrixXform().Set(m)
    tubes = sorted(str(p.GetPath()) for p in stage.GetPrimAtPath(RACK_PATH).GetChildren()
                   if p.GetName().startswith("Tube") and p.HasAPI(UsdPhysics.RigidBodyAPI))
    print(f"[rack] {RACK_USD.name} -> {RACK_PATH}; centre ({deck_center[0]:.3f}, {deck_center[1]:.3f}), "
          f"{len(tubes)} tubes")
    return RACK_PATH + "/Rack", tubes


def add_clock_graph():
    import omni.graph.core as og
    og.Controller.edit(
        {"graph_path": "/World/ClockGraph", "evaluator_name": "execution"},
        {
            og.Controller.Keys.CREATE_NODES: [
                ("OnTick", "omni.graph.action.OnPlaybackTick"),
                ("SimTime", "isaacsim.core.nodes.IsaacReadSimulationTime"),
                ("PubClock", "isaacsim.ros2.bridge.ROS2PublishClock"),
            ],
            og.Controller.Keys.CONNECT: [
                ("OnTick.outputs:tick", "PubClock.inputs:execIn"),
                ("SimTime.outputs:simulationTime", "PubClock.inputs:timeStamp"),
            ],
        },
    )
    print("[clock] /clock publisher added")


def find_articulation_root(stage):
    for p in Usd.PrimRange(stage.GetPrimAtPath(ROBOT_PATH)):
        if p.HasAPI(UsdPhysics.ArticulationRootAPI):
            return str(p.GetPath())
    raise RuntimeError("No ArticulationRootAPI under the robot")


def quat_to_mat(q):
    w, x, y, z = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ])


class RackMonitor:
    """Watches the rack relative to the chassis: slide, fall-off, tube tilt."""

    def __init__(self, robot, rack, tubes, pad_top):
        self.robot, self.rack, self.tubes, self.pad_top = robot, rack, tubes, pad_top
        self.ref = None
        self.next_t = 0.0
        self.max_slip = 0.0
        self.max_tilt = 0.0
        self.failed = False

    def rel(self):
        """Rack CENTRE (its origin is a bottom corner) in the chassis frame, plus world centre and rack tilt."""
        rp, rq = self.robot.get_world_pose()
        kp, kq = self.rack.get_world_pose()
        km = quat_to_mat(kq)
        centre = np.asarray(kp) + km @ np.array([RACK_SIZE_XY[0] / 2, RACK_SIZE_XY[1] / 2, RACK_HEIGHT / 2])
        tilt = float(np.degrees(np.arccos(np.clip(km[2, 2], -1, 1))))
        return quat_to_mat(rq).T @ (centre - np.asarray(rp)), centre, tilt

    def step(self, t):
        if t < self.next_t or self.failed:
            return
        self.next_t = t + MONITOR_PERIOD_S
        rel, world, rack_tilt = self.rel()
        if self.ref is None:
            if t < 1.0:          # let the rack settle first
                return
            self.ref = rel
            print(f"[monitor] armed at t={t:.1f}s, rack centre z={world[2]:.3f} m")
            return
        slip = float(np.hypot(*(rel - self.ref)[:2]))
        tilt = 0.0
        if self.tubes is not None:
            _, tq = self.tubes.get_world_poses()
            tq = np.asarray(tq)
            tilt = float(np.degrees(np.arccos(np.clip(1 - 2 * (tq[:, 1] ** 2 + tq[:, 2] ** 2), -1, 1))).max())
        if slip > self.max_slip + 0.005 and slip > SLIP_WARN_M:
            print(f"[monitor] WARNING t={t:.1f}s rack slid {slip * 100:.1f} cm on the deck")
        if tilt > self.max_tilt + 5 and tilt > TUBE_TILT_WARN_DEG:
            print(f"[monitor] WARNING t={t:.1f}s tube tilt {tilt:.0f} deg")
        self.max_slip = max(self.max_slip, slip)
        self.max_tilt = max(self.max_tilt, tilt)
        if rack_tilt > 30 and not getattr(self, "tilt_warned", False):
            self.tilt_warned = True
            print(f"[monitor] WARNING t={t:.1f}s rack tipped {rack_tilt:.0f} deg")
        if world[2] < self.pad_top:   # centre below the pad surface = off the deck
            self.failed = True
            print(f"[monitor] FAIL t={t:.1f}s rack fell off the deck (centre z={world[2]:.3f} m)")
        if int(t) % 10 == 0 and abs(t - round(t)) < MONITOR_PERIOD_S / 2:
            print(f"[monitor] t={t:.0f}s max slide {self.max_slip * 100:.1f} cm, max tube tilt {self.max_tilt:.0f} deg")


CCTV_CAMERA = "/Presentation/CollectionCCTV"
GRAPH = "/Hospital/CollectionCCTVGraph"
TOPIC = "/hospital/cctv/image_raw"


def setup_cctv_graph(stage):
    import omni.graph.core as og
    from isaacsim.core.nodes.scripts.utils import set_target_prims
    from pxr import Usd, UsdGeom

    if not stage.GetPrimAtPath(CCTV_CAMERA).IsA(UsdGeom.Camera):
        raise RuntimeError(f"CCTV camera missing: {CCTV_CAMERA}")

    k = og.Controller.Keys
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        og.Controller.edit(
            {"graph_path": GRAPH, "evaluator_name": "execution"},
            {
                k.CREATE_NODES: [
                    ("Tick", "omni.graph.action.OnPlaybackTick"),
                    ("Context", "isaacsim.ros2.bridge.ROS2Context"),
                    ("Render", "isaacsim.core.nodes.IsaacCreateRenderProduct"),
                    ("RGB", "isaacsim.ros2.bridge.ROS2CameraHelper"),
                ],
                k.CONNECT: [
                    ("Tick.outputs:tick", "Render.inputs:execIn"),
                    ("Render.outputs:execOut", "RGB.inputs:execIn"),
                    ("Render.outputs:renderProductPath", "RGB.inputs:renderProductPath"),
                    ("Context.outputs:context", "RGB.inputs:context"),
                ],
                k.SET_VALUES: [
                    ("Context.inputs:useDomainIDEnvVar", True),
                    ("Render.inputs:width", 1280),
                    ("Render.inputs:height", 720),
                    ("RGB.inputs:type", "rgb"),
                    ("RGB.inputs:topicName", TOPIC),
                    ("RGB.inputs:frameId", "collection_cctv_optical_frame"),
                    ("RGB.inputs:frameSkipCount", 5),
                ],
            },
        )
        set_target_prims(
            primPath=f"{GRAPH}/Render", inputName="inputs:cameraPrim", targetPrimPaths=[CCTV_CAMERA]
        )


def main():
    args.points_file.expanduser().unlink(missing_ok=True)
    stage = setup_stage()
    if args.cctv:
        setup_cctv_graph(stage)
        print(f"[cctv] {TOPIC} | ROS_DOMAIN_ID={os.getenv('ROS_DOMAIN_ID') or '0'}")
    pos, quat = spawn_pose(stage)
    add_robot(stage, pos, quat)
    chassis = find_chassis(stage)
    local_center, mount_center, lo, hi = footprint_geometry(stage, chassis)
    base, source = base_in_chassis(stage, chassis)
    print(f"[calibration] base source: {source}")
    align_robot_to_spawn(stage, chassis, pos, local_center)
    rack_body, tube_paths, deck_center = None, [], None
    if ATTACH_DECK:
        deck_center = attach_deck(stage, chassis, mount_center)
        log_stand(stage, chassis, deck_center)
        log_wheels(stage, chassis, deck_center)
        if ADD_RACK:
            rack_body, tube_paths = add_rack(stage, chassis, deck_center)
    else:
        print("[deck] skipped (ATTACH_DECK = False)")
    if PUBLISH_CLOCK:
        add_clock_graph()
    art_path = find_articulation_root(stage)

    if args.inspection_mission:
        from inspection_amr_mission import setup_physics
        with Usd.EditContext(stage, stage.GetSessionLayer()):
            setup_physics(stage)
    world_options = {"physics_dt": 1 / 120, "rendering_dt": 1 / 60} if args.inspection_mission else {}
    world = World(stage_units_in_meters=1.0, **world_options)
    if SAVE_STAGE_AS:
        stage.GetRootLayer().Export(SAVE_STAGE_AS)
        print(f"[save] {SAVE_STAGE_AS}")
    robot = SingleArticulation(art_path, name="nova_carter")
    rack = SingleRigidPrim(rack_body, name="specimen_rack") if rack_body else None
    tubes = RigidPrim(tube_paths, name="specimen_tubes") if tube_paths else None
    # Finish all USD edits before creating PhysX tensor views.
    # A second SingleRigidPrim on an articulation link may modify its USD
    # schemas/instance state and invalidate the existing articulation view.
    measured = np.asarray(chassis_frame(chassis).Transform(Gf.Vec3d(*local_center)))
    error = np.linalg.norm(measured[:2]-pos[:2])
    print(f"[parking] pre-physics chassis centre={measured[:2]}, target={pos[:2]}, error={error*1000:.2f} mm", flush=True)
    if error > .005:
        raise RuntimeError("USD chassis parking correction failed; calibration not saved")
    world.reset()
    robot.initialize()
    if rack:
        rack.initialize()
    if tubes:
        tubes.initialize()
    # Read only after reset; never wrap chassis_link in another rigid prim or
    # teleport individual links while the articulation tensor view is active.
    measured_after = np.asarray(chassis_frame(chassis).Transform(Gf.Vec3d(*local_center)))
    reset_error = np.linalg.norm(measured_after[:2]-pos[:2])
    print(f"[parking] post-reset USD chassis centre={measured_after[:2]}, error={reset_error*1000:.2f} mm (USD readback)", flush=True)
    if reset_error > .005:
        print("[parking] WARNING: reset changed the chassis pose; inspect actual vehicle before starting Nav2", flush=True)
    yaw = 2*math.atan2(quat[3], quat[0])
    publish_calibration(stage, local_center, mount_center, base, lo, hi, measured_after, yaw)
    if not args.play:
        omni.timeline.get_timeline_interface().pause()
    bp, bq = robot.get_world_pose()
    yaw = math.degrees(2 * math.atan2(bq[3], bq[0]))
    print(f"[amcl] robot root pose x={bp[0]:.3f} y={bp[1]:.3f} yaw={yaw:.1f} deg "
          f"(use for AMCL initial_pose if base_link is the root)")
    monitor = RackMonitor(robot, rack, tubes, deck_center[2]) if rack else None
    if args.overview:
        camera_path = "/Presentation/Top"
    elif globals().get("HOSPITAL_OPENER", False):
        camera_path = CCTV_CAMERA
    else:
        camera_path = "/Presentation/Overview"
    camera_selected = False
    print("[OK] Running." if args.play else "[OK] Press Play to start.", flush=True)
    if args.inspection_mission:
        from inspection_amr_mission import run
        viewport = get_active_viewport()
        if viewport is not None:
            viewport.camera_path = camera_path
        while simulation_app.is_running() and not world.is_playing():
            world.render()
        if not simulation_app.is_running():
            return
        try:
            run(simulation_app, stage, world, chassis.GetPath().AppendChild("SpecimenDeck"), art_path)
        except (RuntimeError, InterruptedError) as error:
            print(f"[mission] Stopped: {error}. Restart Isaac Sim to reset the mission.", flush=True)
            omni.timeline.get_timeline_interface().pause()

    while simulation_app.is_running():
        world.step(render=True)
        if not camera_selected:
            viewport = get_active_viewport()
            if viewport is not None:
                viewport.camera_path = camera_path
                camera_selected = True
        if monitor and world.is_playing():
            monitor.step(world.current_time)


try:
    main()
finally:
    simulation_app.close()
