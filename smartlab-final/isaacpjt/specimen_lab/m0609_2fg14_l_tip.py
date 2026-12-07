"""Isaac Sim 5.1: 2FG14 L-tip transfer using the outer lip of a loaded rack."""
import argparse
import csv
import json
import math
import traceback
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np

ARM = [f"joint_{i}" for i in range(1, 7)]
JAWS = ["fg14_left_slide", "fg14_right_slide"]
TCP = "fg14_tcp"
ORIENTATION = np.array([[0., 1., 0.], [1., 0., 0.], [0., 0., -1.]])
START = np.array([.48, -.06, .0715])
END = START + np.array([0., .12, 0.])
UP = np.array([0., 0., .08])
SEAT_UP = np.array([0., 0., .006])
SEATED_JAW = .0144
SUPPORT_MIN_N = .5
SUPPORT_FRAMES = 5
SUPPORT_LOSS_FRAMES = 12


def rotation(axis, angle):
    x, y, z = axis
    k = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + math.sin(angle)*k + (1-math.cos(angle))*(k@k)


def triples(node, attr, default):
    return np.fromstring(node.get(attr, default) if node is not None else default, sep=" ")


class ArmIK:
    def __init__(self, urdf):
        root = ET.parse(urdf).getroot()
        by_child = {j.find("child").get("link"): j for j in root.findall("joint")}
        chain = []
        link = TCP
        while link != "base_link":
            j = by_child[link]
            origin = j.find("origin")
            a, b, c = triples(origin, "rpy", "0 0 0")
            r = rotation((0, 0, 1), c) @ rotation((0, 1, 0), b) @ rotation((1, 0, 0), a)
            pos = triples(origin, "xyz", "0 0 0")
            index = ARM.index(j.get("name")) if j.get("name") in ARM else None
            axis = triples(j.find("axis"), "xyz", "1 0 0")
            chain.append((index, pos, r, axis / np.linalg.norm(axis)))
            link = j.find("parent").get("link")
        self.chain = chain[::-1]
        self.limits = np.array([
            [float(root.find(f"./joint[@name='{name}']/limit").get(side))
             for name in ARM] for side in ("lower", "upper")
        ])

    def pose(self, q):
        p, r = np.zeros(3), np.eye(3)
        axes, origins = [], []
        for i, local_p, local_r, axis in self.chain:
            p, r = p + r @ local_p, r @ local_r
            if i is not None:
                axes.append(r @ axis)
                origins.append(p.copy())
                r = r @ rotation(axis, q[i])
        axes, origins = np.asarray(axes), np.asarray(origins)
        jac = np.vstack((np.cross(axes, p - origins).T, axes.T))
        return p, r, jac, origins

    def solve(self, target, seed, *, restarts=False, orientation=None, clearance=None):
        desired = ORIENTATION if orientation is None else orientation
        rng = np.random.default_rng(42)
        seeds = [seed]
        if restarts:
            seeds += list(rng.uniform(-2.5, 2.5, (55, 6)))
        for initial in seeds:
            q = np.clip(initial, *self.limits)
            for _ in range(130):
                p, r, jac, origins = self.pose(q)
                pos_error = target - p
                rot_error = np.cross(r.T, desired.T).sum(axis=0) / 2
                if np.linalg.norm(pos_error) < 1e-5 and np.linalg.norm(r-desired) < 4e-4:
                    if clearance is None:
                        if origins[2, 2] < .16 or np.min(origins[3:5, 2]) < p[2] + .12:
                            break
                    elif not clearance(origins):
                        break
                    return q
                jac[3:] *= .30
                error = np.r_[pos_error, .30*rot_error]
                delta = jac.T @ np.linalg.solve(jac @ jac.T + .0025*np.eye(6), error)
                q = np.clip(q + np.clip(delta, -.20, .20), *self.limits)
        raise RuntimeError(f"No downward TCP pose found at {target.round(3)} m.")


def rack_motion(ik):
    # Jaw target is the travel of each side, measured outward from 55 mm total.
    segments = [
        ("settle", START+UP, .025, .6),
        ("approach", START, .025, 1.4),
        ("clamp", START, SEATED_JAW, 1.0),
        ("seat", START+SEAT_UP, SEATED_JAW, 1.6),
        ("lift", START+UP, SEATED_JAW, 1.4),
        ("transfer", END+UP, SEATED_JAW, 1.6),
        ("lower", END, SEATED_JAW, 1.4),
        ("settle at destination", END, SEATED_JAW, .45),
        ("release", END, .025, .8),
        ("retreat", END+UP, .025, 1.2),
    ]
    p, jaw = START+UP, .025
    q = ik.solve(p, np.zeros(6), restarts=True)
    q0, trajectory = q.copy(), []
    for name, target, opening, duration in segments:
        waypoints = [q.copy()]
        for alpha in np.linspace(0, 1, 17)[1:]:
            q = ik.solve(p + alpha*(target-p), q)
            waypoints.append(q.copy())
        trajectory.append((name, np.asarray(waypoints), jaw, opening, duration))
        p, jaw = target, opening
    return q0, trajectory


def run(app, args):
    import omni.usd
    import omni.physx
    import omni.timeline
    from pxr import PhysicsSchemaTools
    from isaacsim.core.api import SimulationContext
    from isaacsim.core.prims import SingleArticulation, SingleRigidPrim
    from isaacsim.core.utils.types import ArticulationAction
    from isaacsim.core.utils.viewports import set_camera_view
    from pxr import Gf, Usd, UsdGeom, UsdPhysics, UsdShade, UsdLux, PhysxSchema

    omni.usd.get_context().new_stage()
    stage = omni.usd.get_context().get_stage()
    UsdGeom.SetStageMetersPerUnit(stage, 1)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdPhysics.SetStageKilogramsPerUnit(stage, 1)
    dt = 1/120
    sim = SimulationContext(physics_dt=dt, rendering_dt=1/60, stage_units_in_meters=1)

    robot_prim = UsdGeom.Xform.Define(stage, "/World/M0609").GetPrim()
    if not robot_prim.GetReferences().AddReference(str(args.robot_usd)):
        raise RuntimeError(f"Could not reference the robot USD: {args.robot_usd}")
    robot_path = robot_prim.GetPath()
    art_roots = [prim for prim in Usd.PrimRange(robot_prim)
                 if prim.HasAPI(UsdPhysics.ArticulationRootAPI)]
    if len(art_roots) != 1:
        raise RuntimeError(f"Expected one articulation under {robot_path}, found {len(art_roots)}.")
    robot = SingleArticulation(prim_path=str(art_roots[0].GetPath()))
    if args.robot:
        ik = ArmIK(args.robot)
    else:
        payload = robot_prim.GetCustomDataByKey("m0609Kinematics")
        if not payload:
            raise RuntimeError("Robot USD has no embedded IK data; use --robot to supply a URDF.")
        data = json.loads(payload)
        ik = ArmIK.__new__(ArmIK)
        ik.chain = [
            (index, np.array(offset), np.array(rotation), np.array(axis))
            for index, offset, rotation, axis in data["chain"]
        ]
        ik.limits = np.array(data["limits"])
    q0, trajectory = rack_motion(ik)
    print(f"Robot USD: {args.robot_usd} | articulation: {art_roots[0].GetPath()}", flush=True)

    placement = UsdGeom.Xform.Define(stage, "/World/RackPlacement")
    placement.AddTranslateOp().Set(Gf.Vec3d(START[0]-.06, START[1]-.04, .0002))
    loaded = stage.DefinePrim("/World/RackPlacement/Loaded", "Xform")
    if not loaded.GetReferences().AddReference(str(args.rack)):
        raise RuntimeError("Could not reference the loaded rack USD.")
    rack_path = "/World/RackPlacement/Loaded/Rack"
    if not stage.GetPrimAtPath(rack_path).IsValid():
        raise RuntimeError("Loaded rack USD is missing the Rack rigid body.")
    rack = SingleRigidPrim(prim_path=rack_path)
    ground = UsdGeom.Cube.Define(stage, "/World/Floor")
    ground.CreateSizeAttr(1)
    ground.AddTranslateOp().Set(Gf.Vec3d(0, 0, -.01))
    ground.AddScaleOp().Set(Gf.Vec3f(2, 2, .02))
    ground.CreateDisplayColorAttr([Gf.Vec3f(.28, .32, .37)])
    UsdPhysics.CollisionAPI.Apply(ground.GetPrim())

    rubber = UsdShade.Material.Get(stage, robot_path.AppendChild("RubberPadMaterial"))
    if not rubber:
        raise RuntimeError("Robot USD is missing the rubber contact material.")
    contact = UsdPhysics.MaterialAPI(rubber.GetPrim())
    contact.GetStaticFrictionAttr().Set(args.friction)
    contact.GetDynamicFrictionAttr().Set(args.friction * .8)
    pad_thickness = .002
    for side in ("left", "right"):
        hook_path = robot_path.AppendChild(f"fg14_{side}_finger").AppendChild("LTip")
        if not stage.GetPrimAtPath(hook_path).HasAPI(UsdPhysics.CollisionAPI):
            raise RuntimeError(f"Robot USD is missing the L-tip collider: {hook_path}")
    print(f"Rubber pads: static friction={args.friction:g}, dynamic friction={args.friction * .8:g}", flush=True)
    rack_body = stage.GetPrimAtPath(rack_path)
    rack_api = PhysxSchema.PhysxRigidBodyAPI.Apply(rack_body)
    rack_api.CreateSolverPositionIterationCountAttr(32)
    rack_api.CreateSolverVelocityIterationCountAttr(16)
    PhysxSchema.PhysxContactReportAPI.Apply(rack_body).CreateThresholdAttr(0)
    contact_pairs = {}
    pad_contacts = {}
    pad_material_seen = set()
    fingers = ("fg14_left_finger", "fg14_right_finger")
    tube_contacts = set()
    hook_contacts = set()

    def collect_contacts(headers, data):
        for header in headers:
            other = [str(PhysicsSchemaTools.intToSdfPath(x)) for x in (header.actor0, header.actor1)]
            if any(path.startswith(str(robot_path) + "/") for path in other):
                tube_contacts.update(path for path in other if "/Loaded/Tube_" in path)
            finger = next((path for path in other if path.endswith("_finger")), None)
            if finger and rack_path in other:
                name = finger.rsplit("/", 1)[-1]
                contact_pairs[name] = contact_pairs.get(name, 0) + header.num_contact_data
                colliders = (header.collider0, header.collider1)
                collider_paths = [PhysicsSchemaTools.intToSdfPath(collider) for collider in colliders]
                if any(path.name == "LTip" for path in collider_paths) and header.num_contact_data:
                    hook_contacts.add(name)
                if any(path.name == "RubberPad" for path in collider_paths):
                    pad_contacts[name] = pad_contacts.get(name, 0) + header.num_contact_data
                    for i in range(header.contact_data_offset, header.contact_data_offset + header.num_contact_data):
                        point = data[i]
                        for material in (point.material0, point.material1):
                            if PhysicsSchemaTools.intToSdfPath(material) == rubber.GetPath():
                                pad_material_seen.add(name)

    physx_sim = omni.physx.get_physx_simulation_interface()
    contact_subscription = physx_sim.subscribe_contact_report_events(collect_contacts)
    for prim in stage.Traverse():
        path = str(prim.GetPath())
        if prim.HasAPI(UsdPhysics.CollisionAPI):
            finger = "fg14_left_finger/" in path or "fg14_right_finger/" in path
            if finger or path.startswith(rack_path + "/") or prim == ground.GetPrim():
                shape = PhysxSchema.PhysxCollisionAPI.Apply(prim)
                shape.CreateContactOffsetAttr(.001 if prim.GetName() == "RubberPad" else .0005)
                shape.CreateRestOffsetAttr(0)
        if prim.GetName() in JAWS and prim.IsA(UsdPhysics.PrismaticJoint):
            drive = UsdPhysics.DriveAPI.Apply(prim, "linear")
            drive.CreateTypeAttr("force")
            drive.CreateStiffnessAttr(12000)
            drive.CreateDampingAttr(110)
            drive.CreateMaxForceAttr(args.jaw_force)
        if prim.GetName() in ARM and prim.IsA(UsdPhysics.RevoluteJoint):
            drive = UsdPhysics.DriveAPI.Apply(prim, "angular")
            drive.CreateStiffnessAttr(900)
            drive.CreateDampingAttr(45)

    light = UsdLux.DomeLight.Define(stage, "/World/Light")
    light.CreateIntensityAttr(500)
    if not args.headless:
        set_camera_view(eye=[1.25, -.90, .80], target=[.36, 0, .26])

    timeline = omni.timeline.get_timeline_interface()
    stop_requested = False

    def on_timeline_event(event):
        nonlocal stop_requested
        if int(event.type) == int(omni.timeline.TimelineEventType.STOP):
            stop_requested = True

    timeline_subscription = timeline.get_timeline_event_stream().create_subscription_to_pop(
        on_timeline_event, name="LTipRestartOnStop"
    )

    def wait_for_step():
        # Pause pumps the GUI without advancing the frame index or physics.
        while app.is_running() and not stop_requested and not sim.is_stopped():
            if sim.is_playing():
                return True
            sim.render()
        return False

    def run_attempt():
        nonlocal stop_requested
        contact_pairs.clear()
        pad_contacts.clear()
        pad_material_seen.clear()
        tube_contacts.clear()
        force_rows = []
        sim.reset()
        robot.initialize()
        rack.initialize()
        stop_requested = False  # Ignore the internal stop emitted by sim.reset().
        force_view = sim.physics_sim_view.create_rigid_contact_view(
            rack_path, [str(robot_path.AppendChild(finger)) for finger in fingers],
            max_contact_data_count=256,
        )
        if force_view.sensor_count != 1 or force_view.filter_count != 2:
            raise RuntimeError("Expected one rack sensor and two finger filters.")

        indices = np.array([robot.get_dof_index(name) for name in ARM+JAWS])
        # Set the starting pose once, before the pick. All motion afterward uses drives.
        robot.set_joint_positions(np.r_[q0, .025, .025], joint_indices=indices)

        start_xyz, _ = rack.get_world_pose()
        lifted = False
        failure = None
        approach_tolerance = .005
        support_frames = 0
        lost_support_frames = 0
        for name, waypoints, open_before, open_after, duration in trajectory:
            contact_pairs.clear()
            pad_contacts.clear()
            pad_material_seen.clear()
            peak_z = float(rack.get_world_pose()[0][2])
            n = round(duration/dt)
            for frame in range(1, n+1):
                if not wait_for_step():
                    return None
                fraction = frame/n
                eased = fraction*fraction*(3-2*fraction)
                along = eased*(len(waypoints)-1)
                lower = min(int(along), len(waypoints)-2)
                q = waypoints[lower] + (along-lower)*(waypoints[lower+1]-waypoints[lower])
                jaw = open_before + eased*(open_after-open_before)
                robot.apply_action(ArticulationAction(
                    joint_positions=np.r_[q, jaw, jaw], joint_indices=indices,
                ))
                # Advance one physics tick per command in both GUI and headless modes.
                hook_contacts.clear()
                sim.step(render=False)
                if tube_contacts:
                    failure = f"Robot/tube contact detected: {sorted(tube_contacts)}"
                    break
                if name in ("seat", "lift"):
                    support_z = force_view.get_contact_force_matrix(dt)[0, :, 2]
                    both_supporting = (
                        hook_contacts.issuperset(fingers) and np.all(support_z > SUPPORT_MIN_N)
                    )
                    if name == "seat":
                        support_frames = support_frames + 1 if both_supporting else 0
                    else:
                        lost_support_frames = 0 if both_supporting else lost_support_frames + 1
                        if lost_support_frames >= SUPPORT_LOSS_FRAMES:
                            failure = (
                                "Bilateral support lost during lift: "
                                f"LTip {sorted(hook_contacts)} | left/right normal Z "
                                f"{np.round(support_z, 2)} N"
                            )
                            break
                if args.force_log:
                    measured = robot.get_joint_positions(joint_indices=indices)
                    tcp_z = ik.pose(measured[:6])[0][2]
                    rack_z = float(rack.get_world_pose()[0][2])
                    pad_gap = .055 - 2 * pad_thickness + measured[6:].sum()
                    normal = force_view.get_contact_force_matrix(dt)[0]
                    _, _, _, _, counts, _ = force_view.get_contact_data(dt)
                    friction, _, anchor_counts, anchor_starts = force_view.get_friction_data(dt)
                    forces = []
                    for i in range(len(fingers)):
                        start = int(anchor_starts[0, i])
                        count = int(anchor_counts[0, i])
                        vertical_friction = float(friction[start:start + count, 2].sum())
                        forces.extend([abs(normal[i, 1]), normal[i, 2], vertical_friction, int(counts[0, i]), count])

                    force_rows.append([name, frame, frame * dt, tcp_z, rack_z, pad_gap, *forces])
                if name == "lift":
                    peak_z = max(peak_z, float(rack.get_world_pose()[0][2]))
                if not args.headless and frame % 2 == 0:
                    sim.render()
                if stop_requested or sim.is_stopped():
                    return None
            if failure:
                break
            current, _ = rack.get_world_pose()
            print(name, "jaw/rack contact points", contact_pairs, flush=True)
            actual = robot.get_joint_positions(joint_indices=indices)
            tcp, rot, _, _ = ik.pose(actual[:6])
            print(f"{name}: tcp {tcp.round(4)}, tcp z axis {rot[:,2].round(3)}, jaws {actual[6:].round(4)}, rack quat {rack.get_world_pose()[1].round(3)}", flush=True)
            print(f"{name}: rack xyz = {np.round(current, 4)} m", flush=True)
            if name == "clamp":
                pad_gap = .055 - 2 * pad_thickness + actual[6:].sum()
                print(f"clamp: pad gap = {pad_gap * 1000:.2f} mm; pad contacts {pad_contacts}; rubber material confirmed on {sorted(pad_material_seen)}", flush=True)
            if name == "approach" and np.linalg.norm(tcp - START) > approach_tolerance:
                failure = (
                    "Approach missed the 5 mm TCP tolerance; clamp skipped. "
                    f"Target Z={START[2]*1000:.1f} mm, actual Z={tcp[2]*1000:.1f} mm."
                )
                break
            if name == "seat":
                print(
                    f"seat: LTip contact {sorted(hook_contacts)} | "
                    f"left/right normal Z {np.round(support_z, 2)} N | "
                    f"stable frames {support_frames}",
                    flush=True,
                )
                if support_frames < SUPPORT_FRAMES:
                    failure = "Both L-tips must support the rack before lifting."
                    break
            if name == "lift":
                print(f"lift: peak rack rise = {(peak_z - start_xyz[2]) * 1000:.2f} mm; pad contacts {pad_contacts}", flush=True)
                lifted = current[2]-start_xyz[2] >= .05
                if not lifted:
                    failure = "Rack did not lift at least 50 mm; transfer skipped."
                    break
        if args.force_log:
            columns = ["stage", "step", "stage_time_s", "tcp_z_m", "rack_z_m", "pad_gap_m"]
            for side in ("left", "right"):
                columns.extend(f"{side}_{quantity}" for quantity in (
                    "squeeze_y_N", "normal_z_N", "friction_z_N", "contacts", "friction_anchors",
                ))
            with args.force_log.open("w", newline="") as stream:
                writer = csv.writer(stream)
                writer.writerow(columns)
                writer.writerows(force_rows)
            print(f"Pad force log: {args.force_log}", flush=True)
        final, _ = rack.get_world_pose()
        expected = start_xyz + END-START
        error = np.abs(final-expected)
        if failure:
            print(f"FAIL: {failure}", flush=True)
        passed = failure is None and lifted and np.linalg.norm(error[:2]) < .02 and error[2] < .008
        print(f"Robot/tube contacts: {len(tube_contacts)}", flush=True)
        print(f"{'PASS' if passed else 'FAIL'}: final rack position error {np.round(error*1000, 1)} mm", flush=True)
        return passed

    print("Pause → Play: 이어서 진행 | Stop → Play: 처음부터 다시 시작", flush=True)
    last_result = False
    try:
        while app.is_running():
            result = run_attempt()
            if result is not None:
                last_result = result
                if args.headless or args.exit_after_demo:
                    return result
                sim.pause()
                print("이번 작업 종료. Stop → Play로 새 작업을 시작하세요.", flush=True)

            while app.is_running() and not (stop_requested or sim.is_stopped()):
                # Play alone after a completed or failed attempt leaves it paused.
                if sim.is_playing():
                    sim.pause()
                sim.render()
            while app.is_running() and not sim.is_playing():
                sim.render()
            if app.is_running():
                print("Stop → Play 감지: 초기 상태에서 다시 시작합니다.", flush=True)
        return last_result
    finally:
        timeline_subscription = None


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--robot-usd", type=Path,
                        default=Path(__file__).with_name("M0609_2FG14_LTip.usd"))
    parser.add_argument("--robot", type=Path, help="Optional URDF override for IK only")
    parser.add_argument("--rack", type=Path,
                        default=Path(__file__).resolve().with_name("loaded-blood-tube-rack.usda"))
    parser.add_argument("--headless", action="store_true")
    parser.add_argument("--exit-after-demo", action="store_true")
    parser.add_argument("--friction", type=float, default=1.2, help="Rubber pad static friction coefficient")
    parser.add_argument("--force-log", type=Path, help="Write per-step pad contact forces to CSV")
    parser.add_argument("--jaw-force", type=float, default=12., help="Per-jaw cap in newtons")
    import sys
    args, sys.argv[1:] = parser.parse_known_args()
    args.robot_usd, args.rack = args.robot_usd.expanduser().resolve(), args.rack.expanduser().resolve()
    if not args.robot_usd.is_file() or not args.rack.is_file():
        parser.error("Both the robot USD and the loaded rack USD must exist.")
    if args.robot is not None:
        args.robot = args.robot.expanduser().resolve()
        if not args.robot.is_file():
            parser.error(f"IK URDF not found: {args.robot}")
    if not (0 <= args.friction and 0 < args.jaw_force <= 80):
        parser.error("Friction must be nonnegative and jaw force within (0, 80] N.")
    from isaacsim import SimulationApp
    app = SimulationApp({"headless": args.headless, "fast_shutdown": False})
    try:
        passed = run(app, args)
    except Exception:
        traceback.print_exc()
        return 2
    finally:
        app.close()
    return 0 if passed else 1


if __name__ == "__main__":
    raise SystemExit(main())
