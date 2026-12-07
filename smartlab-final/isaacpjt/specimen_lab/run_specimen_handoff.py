"""Run the two-arm rack handoff in specimen_lab.usdc (Isaac Sim 5.1)."""
import argparse
from pathlib import Path

import numpy as np

from test_specimen_table_ends import ARM, JAWS, SEATED_JAW, get_ik

INTAKE = "/World/Equipment/SpecimenIntakeAndInspection"
PICK = (.765, 2.895)
CORNER_HANDOFF = (.395, 2.035)
HANDOFF = (.600, 2.035)
DROP = (1.330, 1.555)
UP = np.array([0., 0., .08])
FINGERS = ("fg14_left_finger", "fg14_right_finger")
DT = 1 / 120


def local(xy, base_y):
    return np.array([1.09 - xy[0], base_y - xy[1], -.1285])


def plan(ik, arm, pick, drop):
    """Use Cartesian waypoints, keeping the rack level through the transfer."""
    start, end = (local(xy, 2.6075 if arm == 2 else 1.9725) for xy in (pick, drop))
    transit = ([end + UP] if arm == 2 else
               [np.array([x, y, start[2] + UP[2]]) for x, y in
                ((.47, .29), (.25, .46), (0., .52))] + [end + UP])
    path = [("approach", start, .025, 1.5),
            ("clamp", start, SEATED_JAW, 1.),
            ("seat", start + [0., 0., .006], SEATED_JAW, 1.6),
            ("lift", start + UP, SEATED_JAW, 1.5)]
    path += [("transfer", point, SEATED_JAW, 1.45) for point in transit]
    path += [("lower", end, SEATED_JAW, 1.6),
             ("settle", end, SEATED_JAW, .65),
             ("release", end, .025, .85),
             ("retreat", end + UP, .025, 1.3)]
    if arm == 2:
        path.append(("park", start + UP, .025, 2.2))
        point = start + UP
    else:
        path[:0] = [("move to handoff", p, .025, 1.35)
                    for p in list(reversed(transit[:-1])) + [start + UP]]
        point = end + UP
    q = ik.solve(point, np.zeros(6), restarts=True)
    q0, opening, trajectory = q.copy(), .025, []
    for name, target, next_opening, duration in path:
        waypoints = [q.copy()]
        for alpha in np.linspace(0, 1, 21)[1:]:
            try:
                q = ik.solve(point + alpha * (target - point), q)
            except RuntimeError as error:
                raise RuntimeError(f"Arm {arm}, {name}: {error}") from error
            waypoints.append(q)
        trajectory.append((name, np.array(waypoints), opening, next_opening, duration))
        point, opening = target, next_opening
    return q0, trajectory, start


def run(app, headless, handoff):
    import omni.physx
    import omni.timeline
    import omni.usd
    from isaacsim.core.api import SimulationContext
    from isaacsim.core.prims import SingleArticulation, SingleRigidPrim
    from isaacsim.core.utils.types import ArticulationAction
    from isaacsim.core.utils.viewports import set_camera_view
    from pxr import Gf, PhysicsSchemaTools, PhysxSchema, Usd, UsdGeom, UsdPhysics

    usd = Path(__file__).with_name("specimen_lab.usdc")
    context = omni.usd.get_context()
    if not context.open_stage(str(usd)):
        raise RuntimeError(f"Cannot open {usd}")
    stage = context.get_stage()
    stage.SetEditTarget(stage.GetSessionLayer())
    rack_group = f"{INTAKE}/SampleRack"
    rack_path = f"{rack_group}/Rack"
    placement = UsdGeom.Xformable(stage.GetPrimAtPath(rack_group))
    placement.GetOrderedXformOps()[0].Set(Gf.Vec3d(PICK[0] - .06, PICK[1] - .04, .7502))
    rack = SingleRigidPrim(prim_path=rack_path)
    arms = {}
    for arm, pick, drop in ((2, PICK, handoff), (1, handoff, DROP)):
        root = stage.GetPrimAtPath(f"{INTAKE}/ArmStation{arm}/RobotMount/M0609_2FG14")
        path = root.GetPath()
        articulation, = [p for p in Usd.PrimRange(root) if p.HasAPI(UsdPhysics.ArticulationRootAPI)]
        ik = get_ik(root.GetCustomDataByKey("m0609Kinematics"))
        arms[arm] = (SingleArticulation(prim_path=str(articulation.GetPath())),
                     path, ik, plan(ik, arm, pick, drop))
        for prim in Usd.PrimRange(root):
            if prim.HasAPI(UsdPhysics.RigidBodyAPI):
                PhysxSchema.PhysxContactReportAPI.Apply(prim).CreateThresholdAttr(0)
            if prim.GetName() in ARM and prim.IsA(UsdPhysics.RevoluteJoint):
                drive = UsdPhysics.DriveAPI.Apply(prim, "angular")
                drive.CreateStiffnessAttr(900)
                drive.CreateDampingAttr(45)
            if prim.GetName() in JAWS and prim.IsA(UsdPhysics.PrismaticJoint):
                drive = UsdPhysics.DriveAPI.Apply(prim, "linear")
                drive.CreateTypeAttr("force")
                drive.CreateStiffnessAttr(12000)
                drive.CreateDampingAttr(110)
                drive.CreateMaxForceAttr(12)

    rack_body = stage.GetPrimAtPath(rack_path)
    physics = PhysxSchema.PhysxRigidBodyAPI.Apply(rack_body)
    physics.CreateSolverPositionIterationCountAttr(32)
    physics.CreateSolverVelocityIterationCountAttr(16)
    PhysxSchema.PhysxContactReportAPI.Apply(rack_body).CreateThresholdAttr(0)
    for prim in stage.Traverse():
        name = str(prim.GetPath())
        if prim.HasAPI(UsdPhysics.CollisionAPI) and (
            "/fg14_left_finger/" in name or "/fg14_right_finger/" in name
            or name.startswith(rack_path + "/")
            or name in (f"{INTAKE}/SharedTable/Worktop", f"{INTAKE}/IntakeAMR_Proxy/CargoDeck")
        ):
            shape = PhysxSchema.PhysxCollisionAPI.Apply(prim)
            shape.CreateContactOffsetAttr(.001 if prim.GetName() == "RubberPad" else .0005)
            shape.CreateRestOffsetAttr(0)
    sim = SimulationContext(physics_dt=DT, rendering_dt=1/60, stage_units_in_meters=1,
                            physics_prim_path="/World/PhysicsScene")
    if not headless:
        set_camera_view(eye=[2.55, 1.15, 2.75], target=[.84, 2.14, .81])

    active = None
    hooks, unsafe = set(), set()

    def on_contacts(headers, _):
        def path_of(value):
            return str(PhysicsSchemaTools.intToSdfPath(value))
        for header in headers:
            if not header.num_contact_data:
                continue
            actors = [path_of(header.actor0), path_of(header.actor1)]
            arm_hits = [any(actor.startswith(str(arms[i][1]) + "/") for actor in actors)
                        for i in (1, 2)]
            if all(arm_hits):
                unsafe.add("arm-to-arm")
            if any(arm_hits) and any(f"{rack_group}/Tube_" in actor for actor in actors):
                unsafe.add("arm-to-tube")
            if active and rack_path in actors:
                for finger in FINGERS:
                    if str(arms[active][1].AppendChild(finger)) in actors and any(
                        path_of(collider).endswith("/LTip") for collider in
                        (header.collider0, header.collider1)
                    ):
                        hooks.add(finger)

    contact_sub = omni.physx.get_physx_simulation_interface().subscribe_contact_report_events(on_contacts)
    timeline = omni.timeline.get_timeline_interface()
    stopped = False

    def on_timeline(event):
        nonlocal stopped
        if int(event.type) == int(omni.timeline.TimelineEventType.STOP):
            stopped = True

    timeline_sub = timeline.get_timeline_event_stream().create_subscription_to_pop(on_timeline)
    def attempt():
        nonlocal active, stopped
        unsafe.clear()
        sim.reset()
        rack.initialize()
        stopped = False
        indices, views = {}, {}
        for i, (robot, path, _, (q0, _, _)) in arms.items():
            robot.initialize()
            ids = np.array([robot.get_dof_index(name) for name in ARM + JAWS])
            initial = np.r_[q0, .025, .025]
            robot.set_joint_positions(initial, joint_indices=ids)
            robot.set_joint_velocities(np.zeros(8), joint_indices=ids)
            robot.apply_action(ArticulationAction(joint_positions=initial, joint_indices=ids))
            indices[i] = ids
            views[i] = sim.physics_sim_view.create_rigid_contact_view(
                rack_path, [str(path.AppendChild(f)) for f in FINGERS], max_contact_data_count=256)
        for active, destination in ((2, handoff), (1, DROP)):
            robot, _, ik, (_, trajectory, start) = arms[active]
            base_z = float(rack.get_world_pose()[0][2])
            supported, lost, lifted = 0, 0, False
            for name, samples, before, after, duration in trajectory:
                count = round(duration / DT)
                for frame in range(1, count + 1):
                    while app.is_running() and not stopped and not sim.is_playing() and not sim.is_stopped():
                        sim.render()
                    if not app.is_running() or stopped or sim.is_stopped():
                        return None
                    t = frame / count
                    t = t*t*(3-2*t)
                    position = t * (len(samples)-1)
                    lower = min(int(position), len(samples)-2)
                    q = samples[lower] + (position-lower)*(samples[lower+1]-samples[lower])
                    jaw = before + t * (after-before)
                    robot.apply_action(ArticulationAction(
                        joint_positions=np.r_[q, jaw, jaw], joint_indices=indices[active]))
                    hooks.clear()
                    sim.step(render=False)
                    if unsafe:
                        print(f"FAIL: {sorted(unsafe)}", flush=True)
                        return False
                    if name in ("seat", "lift"):
                        force = views[active].get_contact_force_matrix(DT)[0, :, 2]
                        both = hooks.issuperset(FINGERS) and np.all(force > .5)
                        if name == "seat":
                            supported = supported + 1 if both else 0
                        else:
                            lost = 0 if both else lost + 1
                            if lost >= 12:
                                print(f"FAIL: arm {active} lost bilateral rack support", flush=True)
                                return False
                    if not headless and frame % 2 == 0:
                        sim.render()
                if name == "approach":
                    actual = robot.get_joint_positions(joint_indices=indices[active])
                    if np.linalg.norm(ik.pose(actual[:6])[0] - start) > .005:
                        print(f"FAIL: arm {active} missed its approach pose", flush=True)
                        return False
                if name == "seat" and supported < 5:
                    print(f"FAIL: arm {active} did not seat both hooks ({supported} frames)", flush=True)
                    return False
                if name == "lift":
                    rise = float(rack.get_world_pose()[0][2]) - base_z
                    lifted = rise >= .05
                    print(f"Arm {active} rack rise: {1000*rise:.1f} mm", flush=True)
                    if not lifted:
                        return False
            final, orientation = rack.get_world_pose()
            expected = np.array([destination[0]-.06, destination[1]-.04, .75])
            error = 1000 * np.linalg.norm(final[:2] - expected[:2])
            print(f"Arm {active} placement XY error: {error:.1f} mm", flush=True)
            if error > 4 or abs(final[2] - expected[2]) > .006:
                print(f"FAIL: arm {active} placement tolerance", flush=True)
                return False
        print("PASS: same rack moved inspection → handoff → AMR; no arm-to-arm/tube contact.", flush=True)
        return True

    print("Pause → Play: 이어서 진행 | Stop → Play: 처음부터", flush=True)
    result = False
    while app.is_running():
        attempted = attempt()
        if attempted is not None:
            result = attempted
            if headless:
                break
            sim.pause()
        while app.is_running() and not (stopped or sim.is_stopped()):
            if sim.is_playing():
                sim.pause()
            sim.render()
        while app.is_running() and not sim.is_playing():
            sim.render()
    del timeline_sub, contact_sub
    return result


if __name__ == "__main__":
    import sys
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--headless", action="store_true")
    parser.add_argument("--strict-handoff", action="store_true",
                        help="Check the original yellow lower-left corner")
    args, sys.argv[1:] = parser.parse_known_args()
    from isaacsim import SimulationApp
    app = SimulationApp({"headless": args.headless, "fast_shutdown": False})
    try:
        passed = run(app, args.headless, CORNER_HANDOFF if args.strict_handoff else HANDOFF)
    except RuntimeError as error:
        print(f"FAIL: {error}", flush=True)
        passed = False
    finally:
        app.close()
    raise SystemExit(0 if passed else 1)
