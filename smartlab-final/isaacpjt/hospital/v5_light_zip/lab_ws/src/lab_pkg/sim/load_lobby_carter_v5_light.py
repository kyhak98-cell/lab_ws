"""Run the shared-reach hospital with Nova Carter ROS and its specimen deck.

With the project directory layout:
    isaac_python ~/lab_ws/src/lab_pkg/sim/load_lobby_carter.py

The hospital USDA and its M0609 reference live together in ../assets.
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
    parser.add_argument("--overview", dest="overview", action="store_true", help="Use the hospital top camera (default)")
    parser.add_argument("--perspective", dest="overview", action="store_false", help="Use the previous angled overview (or CCTV with opener)")
    parser.set_defaults(overview=True)
    playback = parser.add_mutually_exclusive_group()
    playback.add_argument("--play", dest="play", action="store_true", help="Start physics immediately")
    playback.add_argument("--paused", dest="play", action="store_false", help="Wait for Play")
    parser.add_argument("--cctv", action=argparse.BooleanOptionalAction, help="Publish collection CCTV")
    parser.add_argument("--points-file", type=Path, default=Path(os.environ.get("LAB_POINTS_FILE", str(Path.home()/".ros/lab_pkg/calibrated_points.yaml"))), help="Runtime calibration shared with Nav2")
    parser.add_argument("--rail-demo", action="store_true", help="Unloaded Lab A rail motion test; not integrated pick and place")
    parser.add_argument("--rack", action="store_true", help="Add the existing specimen rack asset")
    parser.set_defaults(play=not opener, cctv=True)
    parser.add_argument("--layout-seed", type=int, help="Repeat the randomized specimen rack layout")
    parser.add_argument("--integration-cctv", action="store_true")
    parser.add_argument("--handoff-test", action="store_true")
    parser.add_argument("--integrated-handoff", action="store_true")
    parser.add_argument("--logs-only", action="store_true", help="Keep logs without saving media")
    parser.add_argument("--lab-extract-test", action="store_true")
    parser.add_argument("--lab-action", choices=("dock_unloaded", "bay_opened", "tubes_clamped",
                        "caps_parked", "inspection_complete", "caps_closed", "tubes_regripped",
                        "tubes_removed_from_bay", "scanner_loaded", "scanner_rotation_complete",
                        "tubes_stored", "arm_ready"))
    parser.add_argument("--lab-station-test", action="store_true")
    parser.add_argument("--rack-side-mm", type=float, default=100.,
                        help="Lab extraction test rack offset along the AMR Y axis in mm")
    parser.add_argument("--depth-obstacle-test", action="store_true",
                        help="Use tset3 depth measurements for the open inspection lid")
    parser.add_argument("--conveyor-camera-z", type=float, default=3.6, metavar="METERS",
                        help="ConveyorPickup world Z in metres (default: 3.6)")
    parsed = parser.parse_args()
    if not math.isfinite(parsed.conveyor_camera_z) or parsed.conveyor_camera_z <= 0:
        parser.error("--conveyor-camera-z must be a positive finite height")
    if parsed.lab_action:
        parsed.lab_station_test = True
    if parsed.depth_obstacle_test and not (parsed.lab_station_test or parsed.integrated_handoff):
        parser.error("--depth-obstacle-test requires --lab-station-test or --integrated-handoff")
    if parsed.lab_station_test:
        parsed.lab_extract_test = True
    if parsed.lab_extract_test and not -110. <= parsed.rack_side_mm <= 110.:
        parser.error("--rack-side-mm must be between -110 and 110")
    if parsed.handoff_test and parsed.integrated_handoff:
        parser.error("Choose either --handoff-test or --integrated-handoff")
    if parsed.handoff_test or parsed.integrated_handoff:
        parsed.integration_cctv = True
    return parsed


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
if args.depth_obstacle_test:
    enable_extension("isaacsim.sensors.camera")
enable_extension("isaacsim.ros2.bridge")  # Nova_Carter_ROS.usd has ROS 2 Action Graphs
simulation_app.update()

HERE = Path(__file__).resolve().parent
PROJECT_ASSETS = HERE.parent / "assets"
sys.path.insert(0, str(HERE))
import platform_geometry as geo  # noqa: E402
from hospital_environment_runtime import Researchers, ConveyorBelt, configure_soft_shadows, PlaybackClock, select_view, setup_lab_a_rail, demo_rail


def lobby_path():
    if args.lobby:
        return args.lobby.expanduser().resolve()
    candidates = (
        Path(globals().get("HOSPITAL_ENTRY_DIR", HERE)) / LOBBY_FILENAME,
        PROJECT_ASSETS / LOBBY_FILENAME,
        HERE / LOBBY_FILENAME,
    )
    return next((path for path in candidates if path.is_file()), PROJECT_ASSETS / LOBBY_FILENAME)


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



# BEGIN V5_LIGHT_ASSET: robot-only reference; deck/environment stay in original loader.
def _v5_light_robot_asset(original_url):
    from pathlib import Path
    from pxr import Usd, UsdGeom, UsdPhysics, Sdf

    original_url = str(original_url)
    local = Path(original_url).expanduser()
    if local.is_file():
        original_url = str(local.resolve())
    output = Path(__file__).resolve().parent.parent / "assets" / "nova_carter_v5_light.usda"
    camera_names = ("front_hawk", "right_hawk", "left_hawk", "back_hawk",
                    "front_owl", "back_owl", "left_owl", "right_owl")
    lidar_names = ("front_2d_lidar", "back_2d_lidar", "front_3d_lidar")
    def check(s, edit=False):
        r = s.GetDefaultPrim()
        if not r or r.GetName() != "Nova_Carter_ROS":
            raise RuntimeError("Unexpected Nova Carter default prim")
        if not any(p.GetName() == "chassis_link" and p.HasAPI(UsdPhysics.RigidBodyAPI)
                   for p in Usd.PrimRange(r)):
            raise RuntimeError("Original chassis_link not resolved")
        if any(p.GetName() == "SpecimenDeck" for p in Usd.PrimRange(r)):
            raise RuntimeError("Expected bare robot; original V5 loader attaches deck")
        for name in camera_names:
            p = r.GetChild(name)
            if not p or not p.IsDefined():
                raise RuntimeError("Camera graph not found: " + name)
            if p.IsActive() and edit:
                nodes = list(Usd.PrimRange(p))
                if (any(n.IsA(UsdGeom.Gprim) or n.HasAPI(UsdPhysics.RigidBodyAPI) for n in nodes)
                    or not ("graph" in p.GetTypeName().lower() or any(
                        "render_product" in n.GetName().lower() and n.GetAttribute("inputs:enabled") for n in nodes))):
                    raise RuntimeError("Not a verified camera-only graph: " + str(p.GetPath()))
                p.SetActive(False)
            if p.IsActive():
                raise RuntimeError("Camera still active: " + name)
        g = r.GetChild("ros_lidars")
        if not g or not g.IsActive():
            raise RuntimeError("Missing/inactive ros_lidars graph")
        for name in lidar_names:
            p = g.GetChild(name + "_render_product")
            a = p.GetAttribute("inputs:enabled") if p else None
            if not p or not p.IsActive() or not a:
                raise RuntimeError("LiDAR render product missing: " + name)
            if edit:
                a.Set(True)
            if a.Get() is not True:
                raise RuntimeError("LiDAR render product not enabled: " + name)
    if output.exists():
        existing = Usd.Stage.Open(str(output))
        if not existing or existing.GetRootLayer().customLayerData.get("sourceRobot") != original_url:
            raise RuntimeError("Existing light USD uses a different source. Inspect it before replacing: " + str(output))
        check(existing)
        print("[V5 light] using existing USD:", output, flush=True)
        return str(output)
    s = Usd.Stage.CreateInMemory()
    UsdGeom.SetStageUpAxis(s, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(s, 1.0)
    UsdPhysics.SetStageKilogramsPerUnit(s, 1.0)
    r = s.DefinePrim("/Nova_Carter_ROS", "Xform")
    s.SetDefaultPrim(r)
    if not r.GetReferences().AddReference(original_url):
        raise RuntimeError("Cannot reference original robot: " + original_url)
    s.Load()
    check(s, edit=True)
    s.GetRootLayer().customLayerData = {"sourceRobot": original_url, "variant": "v5_camera_off_lidar_on"}
    output.parent.mkdir(parents=True, exist_ok=True)
    tmp = output.with_name("nova_carter_v5_light.building.usda")
    if tmp.exists():
        raise FileExistsError(tmp)
    try:
        if not s.GetRootLayer().Export(str(tmp)):
            raise RuntimeError("USD export failed")
        reopened = Usd.Stage.Open(str(tmp))
        if not reopened:
            raise RuntimeError("Cannot reopen exported USD")
        check(reopened)
        del reopened
        if output.exists():
            raise FileExistsError(output)
        tmp.rename(output)
    finally:
        if tmp.exists():
            tmp.unlink()
    print("[V5 light] created USD:", output, flush=True)
    return str(output)
# END V5_LIGHT_ASSET

def add_robot(stage, pos, quat):
    if ROBOT_OVERRIDE:
        url = ROBOT_OVERRIDE
    else:
        root = get_assets_root_path()
        if not root:
            raise RuntimeError("NVIDIA assets root unavailable. Set ROBOT_OVERRIDE.")
        url = root.rstrip("/") + ROBOT_REL_URL
    url = _v5_light_robot_asset(url)
    add_reference_to_stage(url, ROBOT_PATH)
    simulation_app.update()
    while simulation_app.is_running() and is_stage_loading():
        simulation_app.update()
    SingleXFormPrim(ROBOT_PATH).set_world_pose(position=pos, orientation=quat)
    print(f"[robot] {url} -> {ROBOT_PATH}")


def enable_full_lidar_scans(stage):
    import omni.graph.core as og
    done, failed = [], []
    for p in Usd.PrimRange(stage.GetPrimAtPath(ROBOT_PATH), Usd.TraverseInstanceProxies()):
        node_type = p.GetAttribute("node:type")
        if not node_type or "RtxLidarHelper" not in str(node_type.Get()):
            continue
        kind = p.GetAttribute("inputs:type")
        kind = str(kind.Get()) if kind and kind.Get() is not None else "point_cloud"
        topic = p.GetAttribute("inputs:topicName")
        topic = str(topic.Get()) if topic else "?"
        path = str(p.GetPath())
        if kind != "point_cloud":
            print(f"[lidar] {path} ({kind}, {topic}) left unchanged")
            continue
        ok, why = False, ""
        try:
            attr = og.Controller.attribute(f"{path}.inputs:fullScan")
            og.Controller.set(attr, True)
            ok = bool(og.Controller.get(attr))
        except Exception as e:
            why = str(e)
        if not ok:
            usd_attr = p.GetAttribute("inputs:fullScan")
            if not usd_attr and not p.IsInstanceProxy():
                usd_attr = p.CreateAttribute("inputs:fullScan", Sdf.ValueTypeNames.Bool)
            ok = bool(usd_attr) and usd_attr.Set(True)
        (done if ok else failed).append(f"{path} ({topic})" + ("" if ok else f": {why}"))
    for d in done:
        print(f"[lidar] fullScan=True: {d} -> one 360 deg cloud per rotation")
    for f in failed:
        print(f"[lidar] WARNING: could not enable fullScan on {f}")
    if not done:
        print("[lidar] WARNING: no RTX LiDAR point-cloud helper found under the robot; "
              "/scan may still arrive as partial sectors")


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
        r = cache.ComputeRelativeBound(prim, chassis).ComputeAlignedRange()
        if not r.IsEmpty():
            bounds.append((np.asarray(r.GetMin()), np.asarray(r.GetMax())))
    if not bounds:
        raise RuntimeError(f"No visible physical geometry under {root.GetPath()}")
    return np.min([v[0] for v in bounds], axis=0), np.max([v[1] for v in bounds], axis=0)


# Shared pure-Python validation; Isaac need not import ROS packages.
sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "lab_pkg"))
from nav_safety import nominal_footprint, valid_footprint


def footprint_geometry(stage, chassis):
    robot = stage.GetPrimAtPath(ROBOT_PATH)
    vlo, vhi = visible_bounds(robot, chassis)
    center = (vlo + vhi) / 2
    center[2] = 0.0
    # Deck has its own mounting datum: visible chassis, not aggregate collider bounds.
    dlo, dhi = visible_bounds(chassis, chassis)
    deck_center = (dlo + dhi) / 2
    deck_center[2] = 0.0
    # Collision bounds are only used for the navigation envelope, never for centering.
    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.proxy, UsdGeom.Tokens.render])
    bounds = [(vlo, vhi)]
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
            bounds.append((low, high))
    lo = np.min([v[0] for v in bounds], axis=0)
    hi = np.max([v[1] for v in bounds], axis=0)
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
        x, y = t[0], t[1]
        lines.append(f"      {name}: [{x:.9f}, {y:.9f}, {heading:.9f}]")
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


def add_rack(stage, chassis, deck_center, *, side_offset=0.):
    """Place the rack on the pad, aligned with the chassis heading."""
    asset = RACK_USD
    if args.lab_extract_test:
        from hospital_rack_layout import POCKETED_RACK_ASSET
        asset = POCKETED_RACK_ASSET
    if not asset.is_file():
        raise FileNotFoundError(f"Rack asset not found: {asset}")
    rot = UsdGeom.XformCache(Usd.TimeCode.Default()).GetLocalToWorldTransform(chassis).ExtractRotation()
    offset = rot.TransformDir(Gf.Vec3d(0., side_offset, 0.))
    center = deck_center + offset
    corner = rot.TransformDir(Gf.Vec3d(-RACK_SIZE_XY[0] / 2, -RACK_SIZE_XY[1] / 2, 0))
    pos = center + corner + Gf.Vec3d(0., 0., RACK_DROP_GAP)
    add_reference_to_stage(str(asset), RACK_PATH)
    m = Gf.Matrix4d(1)
    m.SetRotate(rot)
    m.SetTranslateOnly(pos)
    UsdGeom.Xformable(stage.GetPrimAtPath(RACK_PATH)).MakeMatrixXform().Set(m)
    tubes = sorted(str(p.GetPath()) for p in stage.GetPrimAtPath(RACK_PATH).GetChildren()
                   if p.GetName().startswith("Tube") and p.HasAPI(UsdPhysics.RigidBodyAPI))
    print(f"[rack] {asset.name} -> {RACK_PATH}; centre ({center[0]:.3f}, {center[1]:.3f}), side {side_offset*1000:+.0f} mm, "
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
    if not args.lab_extract_test:
        args.points_file.expanduser().unlink(missing_ok=True)
    stage = setup_stage()
    if stage.GetPrimAtPath("/Hospital/StageRacks/Red/Rack"):
        import random
        sys.path.insert(0, str(HERE.parents[4]))
        from hospital_rack_layout import populate
        populate(stage, random.Random(args.layout_seed), dynamic=args.integration_cctv and not args.handoff_test,
                 handoff=args.handoff_test, pocketed=args.integrated_handoff or args.handoff_test)
    integration_cameras = None
    center_loading = args.integrated_handoff or args.handoff_test
    if args.cctv and not center_loading:
        setup_cctv_graph(stage)
        print(f"[cctv] {TOPIC} | ROS_DOMAIN_ID={os.getenv('ROS_DOMAIN_ID') or '0'}")
    if args.integration_cctv:
        import runpy
        from conveyor_sort_camera import (LAB_A_OUTPUT_CENTER, LAB_A_OUTPUT_SPAN,
                                          LAB_A_OUTPUT_TOPIC, SPAN)

        installer = HERE.parents[4] / "open_hospital_work_cctv.py"
        work = runpy.run_path(str(installer))
        install = work["install_work_cctv"]
        camera = work["WorkCamera"]
        install.__globals__["CAMERAS"] = (
            camera("ConveyorPickup", "conveyor_pickup", (1.60, 3.00), SPAN,
                   height_m_above_floor=args.conveyor_camera_z),
            camera("SortTable", "sort_table", (2.57, 3.00), 1.40),
            camera("LabADock", "lab_a_dock", (11.715, 4.50), 1.40),
            camera("LabAOutput", LAB_A_OUTPUT_TOPIC.rsplit("/", 1)[1],
                   LAB_A_OUTPUT_CENTER, LAB_A_OUTPUT_SPAN),
        )
        if center_loading:
            install.__globals__["CAMERAS"] += (
                camera("CollectionDeck", "collection_amr_deck", (3.815, 3.00), 1.40),
            )
        install(stage)
        if center_loading:
            from integration_cameras import IntegrationCameras, camera_for_phase
            integration_cameras = IntegrationCameras(work["GRAPH_SCOPE"])
        from integration_handoff import add_test_cameras
        add_test_cameras(stage)
    pos, quat = spawn_pose(stage)
    if args.lab_extract_test:
        from integration_handoff import add_test_cameras
        add_test_cameras(stage)
        stop = stage.GetPrimAtPath("/Hospital/AMR/Stops/LabA")
        pos = np.array(UsdGeom.XformCache().GetLocalToWorldTransform(stop).ExtractTranslation())
        heading = math.radians(stop.GetAttribute("hospital:headingDeg").Get())/2
        quat = np.array([math.cos(heading),0.,0.,math.sin(heading)])
    if center_loading:
        pos[0] = 3.815
        print(f"[spawn] centered loading parking x={pos[0]:.3f} m", flush=True)
    add_robot(stage, pos, quat)
    enable_full_lidar_scans(stage)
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
        if ADD_RACK or args.lab_extract_test:
            side_offset = args.rack_side_mm / 1000 if args.lab_extract_test else 0.
            rack_body, tube_paths = add_rack(stage, chassis, deck_center, side_offset=side_offset)
    else:
        print("[deck] skipped (ATTACH_DECK = False)")
    if PUBLISH_CLOCK:
        add_clock_graph()
    configure_soft_shadows(stage)
    # Physical chassis envelope + actual deck mounting offset, not Nav2 safety zones.
    human_low, human_high = lo[:2].copy(), hi[:2].copy()
    if ATTACH_DECK:
        deck_xy = mount_center[:2] + [DECK_OFFSET_X, DECK_OFFSET_Y]
        half_deck = np.array([geo.DECK_X/2, geo.DECK_Y/2])
        human_low = np.minimum(human_low, deck_xy-half_deck)
        human_high = np.maximum(human_high, deck_xy+half_deck)
    researchers = Researchers(stage, amr_chassis=chassis,
        amr_bounds=(*human_low, *human_high))
    conveyor = ConveyorBelt(stage)
    belt_ros = sorter = handoff = handoff_ros = None
    if args.handoff_test:
        from integration_handoff import Handoff, HandoffROS
        handoff = Handoff(stage, chassis)
    elif args.integration_cctv:
        sys.path.insert(0, str(HERE.parents[4]))
        from integration_conveyor import ConveyorControl, ConveyorROS
        from integration_collection import CollectionSort
        belt_control = ConveyorControl(conveyor)
        sorter = CollectionSort(stage, 1 / 60)
    if args.integrated_handoff:
        from integration_handoff import Handoff, HandoffROS
        handoff = Handoff(stage, chassis, sorted_tubes=sorter.occupied)
    rail_drive = setup_lab_a_rail(stage)
    lab_cycle = None
    if args.integrated_handoff or args.lab_extract_test:
        if rail_drive is None:
            raise RuntimeError("Integrated cycle requires the Lab A rail")
        from integration_lab_a import LabA
        lab_cycle = LabA(stage)
    art_path = find_articulation_root(stage)

    world = World(stage_units_in_meters=1.0)  # adds the PhysicsScene the lobby lacks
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
    extract_test = None
    if args.lab_extract_test:
        from lab_a_extract_test import LabAExtractTest
        extract_test = LabAExtractTest(lab_cycle, stage, chassis, rack_body, tube_paths,
                                       world.get_physics_dt(), robot, full_cycle=args.lab_station_test, action=args.lab_action)
    depth_test = None
    if args.depth_obstacle_test:
        from lab_depth_obstacle import LabDepthObstacleTest
        depth_test = lab_cycle.depth_test = LabDepthObstacleTest(lab_cycle)
    if args.integrated_handoff:
        lid_source = "tset3 depth" if depth_test else "USD"
        print(f"[final] mixed pickup -> RED then BLUE -> AMR -> Lab A RRT-Connect ({lid_source} lid)",
              flush=True)
    if handoff:
        def switch_camera(name):
            viewport = get_active_viewport()
            if viewport is not None:
                select_view(stage, viewport, name if name.startswith("/") else f"/Presentation/{name}")

        if args.integrated_handoff:
            for actor in (sorter, handoff, lab_cycle):
                actor.switch_camera = switch_camera

        handoff_ros = HandoffROS(handoff, world.get_physics_dt(), switch_camera,
                                 lab=lab_cycle, record_media=not args.logs_only)
    if sorter:
        sorter.dt = world.get_physics_dt()
        belt_ros = ConveyorROS(belt_control, sorter, record_media=not args.logs_only)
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
    if not args.lab_extract_test:
        publish_calibration(stage, local_center, mount_center, base, lo, hi, measured_after, yaw)
    timeline = omni.timeline.get_timeline_interface()
    if not args.play:
        timeline.pause()
    bp, bq = robot.get_world_pose()
    yaw = math.degrees(2 * math.atan2(bq[3], bq[0]))
    print(f"[amcl] robot root pose x={bp[0]:.3f} y={bp[1]:.3f} yaw={yaw:.1f} deg "
          f"(use for AMCL initial_pose if base_link is the root)")
    monitor = RackMonitor(robot, rack, tubes, deck_center[2]) if rack and not extract_test else None
    if depth_test and extract_test:
        from lab_depth_obstacle import CAMERA_PATH
        camera_path = CAMERA_PATH
    elif extract_test:
        camera_path = "/Presentation/tset2"
    elif args.integrated_handoff:
        camera_path = f'{work["CAMERA_SCOPE"]}/ConveyorPickup'
    elif args.handoff_test:
        camera_path = "/Presentation/tset1"
    elif args.overview:
        camera_path = "/Presentation/Top"
    elif globals().get("HOSPITAL_OPENER", False):
        camera_path = CCTV_CAMERA
    else:
        camera_path = "/Presentation/Overview"
    viewport = get_active_viewport()
    camera_selected = viewport is not None
    if camera_selected:
        select_view(stage, viewport, camera_path)
    clock = PlaybackClock()
    if args.play:
        timeline.play()
    print("[OK] Running." if args.play else "[OK] Press Play to start.", flush=True)
    amr_recording = None
    previous_pose = None
    if args.integrated_handoff and not args.logs_only:
        from motion_recording import AmrMissionRecording, Clip, recording_run
        video_root = recording_run(HERE.parents[4] / "recordings", "sim")
        amr_clip = Clip(video_root, "amr")
        video_clips.append(amr_clip)
        amr_recording = AmrMissionRecording(amr_clip)
        handoff_ros.on_recording_event = amr_recording.on_handoff
        follow = UsdGeom.Camera.Define(stage, "/Presentation/AMRRecording")
        follow.CreateFocalLengthAttr(16)
        follow.CreateClippingRangeAttr(Gf.Vec2f(.05, 100.))
        follow_transform = follow.MakeMatrixXform()
    while simulation_app.is_running():
        world.step(render=True)
        if not camera_selected:
            viewport = get_active_viewport()
            if viewport is not None:
                select_view(stage, viewport, camera_path)
                camera_selected = True
        if world.is_playing():
            if amr_recording:
                pose = chassis_frame(chassis)
                position = pose.ExtractTranslation()
                forward = pose.TransformDir(Gf.Vec3d(1, 0, 0)).GetNormalized()
                if previous_pose is not None and amr_recording.destination is not None:
                    delta = position - previous_pose[0]
                    moving = (math.hypot(delta[0], delta[1]) > .00015
                              or (forward - previous_pose[1]).GetLength() > .0007)
                    eye = position - 1.15 * forward + Gf.Vec3d(0, 0, 1.05)
                    target = position + .65 * forward + Gf.Vec3d(0, 0, .15)
                    follow_transform.Set(Gf.Matrix4d(1).SetLookAt(
                        eye, target, Gf.Vec3d(0, 0, 1)).GetInverse())
                    amr_recording.step(str(follow.GetPath()), clock.elapsed, moving=moving)
                previous_pose = position, forward
            if extract_test:
                extract_test.step(clock.elapsed)
                if args.lab_action and extract_test.finished:
                    break
            else:
                researchers.step(clock.elapsed)
            if belt_ros:
                previous_belt_phase = belt_ros.phase
                belt_ros.step(clock.elapsed)
                if (args.integrated_handoff and previous_belt_phase == "moving"
                        and belt_ros.phase == "settling"):
                    switch_camera("PickupClose")
            elif not handoff_ros and not extract_test:
                conveyor.step(clock.elapsed)
            if handoff_ros:
                handoff_ros.step(clock.elapsed, ready=belt_ros is None or belt_ros.phase == "sorted")
            if integration_cameras:
                integration_cameras.step(camera_for_phase(belt_ros, handoff_ros))
            if args.rail_demo:
                demo_rail(rail_drive, world.current_time)
        else:
            previous_pose = None
        if timeline.is_stopped() and clock.elapsed > 0:
            if amr_recording:
                amr_recording.close()
            clock.reset()
            if integration_cameras:
                integration_cameras.step(None)
            if args.integrated_handoff:
                viewport = get_active_viewport()
                if viewport is not None:
                    select_view(stage,viewport,camera_path)
            researchers.reset()
            if extract_test:
                extract_test.reset()
            if depth_test:
                depth_test.reset()
            if handoff_ros:
                handoff_ros.reset()
            if belt_ros:
                belt_ros.reset()
            elif not handoff_ros and not extract_test:
                conveyor.step(0.)
        if monitor and world.is_playing():
            monitor.step(world.current_time)
    action_failed = args.lab_action and not extract_test.passed
    if extract_test:
        extract_test.reset()
    if depth_test:
        depth_test.close()
    if handoff_ros:
        handoff_ros.close()
    if belt_ros:
        belt_ros.close()
    if action_failed:
        raise SystemExit(1)


video_clips = []
try:
    main()
except Exception:
    import traceback
    traceback.print_exc()
    sys.stderr.flush()
    raise
finally:
    try:
        for clip in video_clips:
            clip.stop()
    finally:
        simulation_app.close()
