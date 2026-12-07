"""Transfer all of rack A and selected slots of rack B in Isaac Sim 5.1."""
import argparse
import json
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
from m0609_2fg14_l_tip import ARM, ArmIK

ALL_SLOTS = [(r, c) for r in range(1, 4) for c in range(1, 5)]
CENTERS = {
    "FullA": (.43, -.21), "EmptyA": (.58, -.21),
    "FullB": (.43, .21), "EmptyB": (.58, .21),
}
COMPACT_INPUT = [(2, 2), (2, 3), (1, 4), (3, 1), (3, 2)]
COMPACT_CUP = (2, 2)

PICK_Z = .0837
LIFT_Z = .215
DT = 1 / 120


def parse_slot(value):
    try:
        row, column = map(int, value.split(","))
        if (row, column) in ALL_SLOTS:
            return row, column
    except ValueError:
        pass
    raise argparse.ArgumentTypeError("use ROW,COLUMN (rows 1–3, columns 1–4)")


def run(app, headless, selected, *, compact=False, direct=False, guided=False, full_head=False, wire_jaw=False, station_seconds=None, publish_ros=False):
    import omni.physx
    import omni.physics.tensors
    import omni.timeline
    import omni.usd
    from isaacsim.core.api import SimulationContext
    from isaacsim.core.prims import SingleArticulation, SingleRigidPrim
    from isaacsim.core.utils.types import ArticulationAction
    from isaacsim.core.utils.viewports import set_camera_view
    from pxr import Gf, PhysicsSchemaTools, PhysxSchema, Usd, UsdGeom, UsdLux, UsdPhysics
    from selective_vacuum import SelectiveVacuum
    from vacuum_slides import VacuumSlides

    context = omni.usd.get_context()
    context.new_stage()
    stage = context.get_stage()
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1)
    sim = SimulationContext(physics_dt=DT, rendering_dt=1/60, stage_units_in_meters=1)
    floor = UsdGeom.Cube.Define(stage, "/World/Floor")
    floor.CreateSizeAttr(1)
    floor.AddTranslateOp().Set(Gf.Vec3d(0, 0, -.01))
    floor.AddScaleOp().Set(Gf.Vec3f(2, 2, .02))
    UsdPhysics.CollisionAPI.Apply(floor.GetPrim())

    if full_head:
        world = UsdGeom.Xform.Define(stage, "/World")
        asset = HERE / ("M0609_WireJaw_3x4.usdc" if wire_jaw else "M0609_Vacuum_3x4_Guided.usda")
        if not asset.is_file() or not world.GetPrim().GetReferences().AddReference(str(asset)):
            raise RuntimeError(f"Could not load guided suction robot USD: {asset}")
    else:
        root = stage.DefinePrim("/World/M0609", "Xform")
        root.GetReferences().AddReference(str(HERE / "M0609_Vacuum_3x4.usd"))
    robot = SingleArticulation(prim_path="/World/M0609/root_joint")
    tool_path = "/World/M0609/VacuumRackTool"

    cup_parts = {}
    if compact:
        for r, c in ALL_SLOTS:
            cup_parts[r, c] = []
            for part in ("Cup", "Stem", "Lip"):
                attr = stage.GetPrimAtPath(f"{tool_path}/{part}_{r}_{c}").GetAttribute("xformOp:translate")
                cup_parts[r, c].append((attr, attr.Get()))
        PhysxSchema.PhysxContactReportAPI.Apply(stage.GetPrimAtPath(tool_path)).CreateThresholdAttr(0)

    def extend_cups(active):
        for slot, parts in cup_parts.items():
            for attr, original in parts:
                attr.Set(original if slot in active else original - Gf.Vec3d(0, 0, .012))

    slides = None
    if full_head:
        slides = VacuumSlides.from_usd(stage, world.GetPath(), ALL_SLOTS, wire=wire_jaw)
        active = {(4-r, c) for r, c in selected}
        idle_strokes = {slot: 0. if slot in active else slides.RETRACT for slot in ALL_SLOTS}
    elif direct:
        active = {(4-r, c) for r, c in selected}
        modeled = active
        # Non-participating cups remain recessed during the full-rack pickup.
        for r, c in set(ALL_SLOTS) - modeled:
            for part in ("Cup", "Stem", "Lip"):
                attr = stage.GetPrimAtPath(f"{tool_path}/{part}_{r}_{c}").GetAttribute("xformOp:translate")
                attr.Set(attr.Get() - Gf.Vec3d(0, 0, .012))
        if guided:
            for r, c in set(ALL_SLOTS) - modeled:
                for name in ("Stem", "Lip"):
                    part = stage.GetPrimAtPath(f"{tool_path}/{name}_{r}_{c}")
                    UsdGeom.Imageable(part).MakeInvisible()
                    UsdPhysics.CollisionAPI(part).CreateCollisionEnabledAttr(False)
            for name in ("Housing", "CupPlate"):
                part = stage.GetPrimAtPath(f"{tool_path}/{name}")
                if part:
                    UsdGeom.Imageable(part).MakeInvisible()
            # Rails sit beside the bores, leaving the rods' storage volume open.
            cup_centres = [
                stage.GetPrimAtPath(f"{tool_path}/Cup_{r}_{c}")
                .GetAttribute("xformOp:translate").Get() for r, c in sorted(modeled)
            ]
            centre = (cup_centres[0] + cup_centres[1]) / 2
            span_axis = int(abs(cup_centres[0][1] - cup_centres[1][1]) > .001)
            rails = [(span_axis, centre[1-span_axis] + side * .010, .047)
                     for side in (-1, 1)]
            for index, (span_axis, lateral, length) in enumerate(rails):
                along = sum(c[span_axis] for c in cup_centres) / len(cup_centres)
                for level, z in enumerate(VacuumSlides.GUIDE_HEIGHTS):
                    frame = UsdGeom.Cube.Define(stage, f"{tool_path}/GuideRail_{index}_{level}")
                    frame.CreateSizeAttr(1.)
                    mount = Gf.Vec3d(0, 0, z)
                    mount[span_axis], mount[1-span_axis] = along, lateral
                    size = Gf.Vec3f(.008, .008, .012)
                    size[span_axis] = length
                    frame.AddTranslateOp().Set(mount)
                    frame.AddScaleOp().Set(size)
                    frame.CreateDisplayColorAttr([Gf.Vec3f(.24, .31, .37)])
        slides = VacuumSlides(stage, tool_path, sorted(modeled), guided=guided)
        idle_strokes = {slot: 0. if slot in active else slides.RETRACT for slot in modeled}
        for path in [tool_path, *slides.bodies.values()]:
            PhysxSchema.PhysxContactReportAPI.Apply(stage.GetPrimAtPath(path)).CreateThresholdAttr(0)

    jaw_cycle = None
    if wire_jaw:
        from wire_jaw_cycle import WireJawCycle
        jaw_cycle = WireJawCycle(stage, slides)

    rack_asset = HERE.parent / "loaded-blood-tube-rack.usda"
    tubes, grippers = {}, {}
    centers = dict(FullA=CENTERS["FullA"], EmptyA=CENTERS["EmptyA"], Buffer=(.43, .06)) if compact else CENTERS
    if direct:
        centers = {name: CENTERS[name] for name in ("FullA", "EmptyA")}
    if full_head:
        # The longer wrist adapter shifts the reachable floor workspace.
        centers = {"FullA": (.34, -.21), "EmptyA": (.49, -.21)}
    for name, (x, y) in centers.items():
        rack = UsdGeom.Xform.Define(stage, f"/World/{name}")
        rack.AddTranslateOp().Set(Gf.Vec3d(x+.04, y-.06, 0))
        rack.AddRotateZOp().Set(90)
        rack_path = rack.GetPath()
        if name.startswith("Full"):
            rack.GetPrim().GetReferences().AddReference(str(rack_asset))
            grippers[name] = SelectiveVacuum(stage, tool_path, str(rack_path))
            tubes[name] = {
                (r,c): SingleRigidPrim(prim_path=str(rack_path.AppendChild(f"Tube_{r}_{c}")))
                for r,c in ALL_SLOTS
            }
        else:
            stage.DefinePrim(rack_path.AppendChild("Rack"), "Xform").GetReferences().AddReference(
                str(rack_asset), "/LoadedTubeRack/Rack"
            )
        rack_body = UsdPhysics.RigidBodyAPI.Get(stage, rack_path.AppendChild("Rack"))
        dynamic_source = station_seconds is not None and name == "FullA"
        rack_body.CreateKinematicEnabledAttr(not dynamic_source)
        if dynamic_source:
            print("[station] source rack FullA is dynamic (unclamped)", flush=True)

    inspection = None
    if station_seconds is not None:
        from inspection_station_cycle import InspectionStationCycle
        centers["Station"] = (.40, .035)
        station = UsdGeom.Xform.Define(stage, "/World/InspectionStation")
        station.GetPrim().GetReferences().AddReference(str(HERE / "TubeInspectionStation.usda"))
        station.AddTranslateOp().Set(Gf.Vec3d(*centers["Station"], 0.))
        inspection = InspectionStationCycle(stage, jaw_cycle, station.GetPrim(), ALL_SLOTS, publish_ros)

    light = UsdLux.DomeLight.Define(stage, "/World/Light")
    light.CreateIntensityAttr(700)
    if not headless:
        set_camera_view([1.25,-.95,.83], [.34,0,.15])

    # The old TCP and vacuum face share the same mounting orientation.
    model = Usd.Stage.Open(str(HERE.parent / "M0609_2FG14_LTip.usd"))
    data = json.loads(model.GetDefaultPrim().GetCustomDataByKey("m0609Kinematics"))
    ik = ArmIK.__new__(ArmIK)
    ik.chain = [(i,np.array(p),np.array(r),np.array(a)) for i,p,r,a in data["chain"]]
    ik.chain[-1][1][2] -= .024  # Existing flange-to-TCP offset .107; vacuum face .083.
    if full_head:
        extension = stage.GetPrimAtPath(tool_path).GetAttribute("guided:tcpExtensionM").Get()
        ik.chain[-1][1][2] += extension

    ik.limits = np.array(data["limits"])

    def slot_offset(slot):
        row, col = slot
        return np.array([-(row - 2) * .025, (col - 2.5) * .025])

    def target(name, z, slot=None, cup=COMPACT_CUP):
        xy = np.array(centers[name])
        if slot is not None:
            # Rack rows are mirrored with respect to the downward suction tool.
            xy += slot_offset(slot) - slot_offset((4 - cup[0], cup[1]))
        return np.r_[xy, z]

    if wire_jaw:
        transfers = [("FullA", "EmptyA", [(slot, slot) for slot in ALL_SLOTS])]
    elif direct:
        transfers = [("FullA", "EmptyA", list(zip(sorted(selected), ALL_SLOTS)))]
    elif compact:
        transfers = [("FullA", "Buffer", [(slot, slot) for slot in selected])]
        transfers += [("Buffer", "EmptyA", [(src, dst)])
                     for src, dst in zip(sorted(selected), ALL_SLOTS)]
    else:
        transfers = [("FullA", "EmptyA", [(slot, slot) for slot in ALL_SLOTS]),
                     ("FullB", "EmptyB", [(slot, slot) for slot in selected])]
    q0 = ik.solve(target("FullA", LIFT_Z), np.zeros(6), restarts=True)
    route = []
    previous = target("FullA", LIFT_Z)
    q = q0
    legs = []
    for source, destination, mapping in transfers:
        start, end = mapping[0] if source == "Buffer" else (None, None)
        if inspection:
            dock = PICK_Z + inspection.TRAY_Z + .001
            payout = jaw_cycle.PAYOUT
            legs.extend((source, destination, mapping, action, target(name, z))
                        for name, z, action in [
                (source, PICK_Z + payout, "grip"),
                (source, LIFT_Z, None),
                (source, LIFT_Z, "open_station"),
                ("Station", LIFT_Z, None),
                ("Station", dock + payout, "load_station"),
                ("Station", dock, "remove_caps"),
                ("Station", LIFT_Z, None),
                (source, LIFT_Z, "inspect"),
                ("Station", LIFT_Z, None),
                ("Station", dock, "replace_caps"),
                ("Station", PICK_Z + inspection.TRAY_Z + payout + .0003, "unload_station"),
                ("Station", LIFT_Z, None),
                (destination, LIFT_Z, "close_station"),
                (destination, PICK_Z + .001 + payout, "release"),
                (destination, LIFT_Z, "verify"),
            ])
        elif wire_jaw:
            legs.extend((source,destination,mapping,action,target(name,z)) for name,z,action in [
                (source,PICK_Z+jaw_cycle.PAYOUT,"grip"), (source,LIFT_Z,None),
                (destination,LIFT_Z,None), (destination,PICK_Z+.001+jaw_cycle.PAYOUT,"release"),
                (destination,LIFT_Z,"verify"), (destination,PICK_Z+.001,"decap"),
            ])
        elif direct:
            legs.extend([
                (source, destination, mapping, "grip", target(source, PICK_Z)),
                (source, destination, mapping, None, target(source, LIFT_Z)),
            ])
            for src, dst in mapping:
                cup = (4-src[0], src[1])
                xy = target(destination, LIFT_Z, dst, cup)
                down = target(destination, PICK_Z + .001 + slides.STROKE, dst, cup)
                legs.extend([
                    (source, destination, [(src, dst)], None, xy),
                    (source, destination, [(src, dst)], "insert", down),
                    (source, destination, [(src, dst)], None, xy),
                ])
        else:
            for name, z, slot, action in [
                (source,LIFT_Z,start,None),(source,PICK_Z,start,"grip"),(source,LIFT_Z,start,None),
                (destination,LIFT_Z,end,None),(destination,PICK_Z+.001,end,"release"),
                (destination,LIFT_Z,end,"verify"),
            ]:
                legs.append((source, destination, mapping, action, target(name,z,slot)))
    for source, destination, mapping, action, next_position in legs:
        points = [q]
        for alpha in np.linspace(0,1,25)[1:]:
            q = ik.solve(previous + alpha*(next_position-previous),q)
            points.append(q)
        route.append((source,destination,mapping,action,np.array(points)))
        previous = next_position

    allowed_contacts = set()
    unexpected_contacts = set()
    suction_actors = {tool_path}
    if slides:
        suction_actors.update(map(str, slides.bodies.values()))

    def on_contacts(headers, _):
        for header in headers:
            if not header.num_contact_data:
                continue
            actor0, actor1 = (str(PhysicsSchemaTools.intToSdfPath(actor))
                              for actor in (header.actor0, header.actor1))
            if actor1 in suction_actors:
                actor0, actor1 = actor1, actor0
            if actor0 in suction_actors and "/Tube_" in actor1 and actor1 not in allowed_contacts:
                unexpected_contacts.add(actor1)

    contact_sub = (omni.physx.get_physx_simulation_interface()
                   .subscribe_contact_report_events(on_contacts)) if compact or direct else None

    def verify_tube(source, destination, src, dst):
        expected = np.r_[np.array(centers[destination]) + slot_offset(dst),
                         .008 + (inspection.TRAY_Z if destination == "Station" else 0.)]
        row, col = src
        tube = stage.GetPrimAtPath(f"/World/{source}/Tube_{row}_{col}")
        actual = np.asarray(UsdGeom.XformCache().GetLocalToWorldTransform(tube).ExtractTranslation())
        if np.linalg.norm(actual[:2]-expected[:2]) > .003 or abs(actual[2]-expected[2]) > .004:
            print(f"FAIL {source} {src} → {destination} {dst}: {actual}, expected {expected}", flush=True)
            return False
        return True

    timeline = omni.timeline.get_timeline_interface()
    stopped = False

    def on_event(event):
        nonlocal stopped
        if int(event.type) == int(omni.timeline.TimelineEventType.STOP):
            stopped = True

    subscription = timeline.get_timeline_event_stream().create_subscription_to_pop(on_event)
    def wait_for_play():
        while app.is_running() and not stopped and not sim.is_stopped():
            if sim.is_playing():
                return True
            sim.render()
        return False

    def attempt():
        nonlocal stopped
        unexpected_contacts.clear()
        allowed_contacts.clear()
        held_slots = set()
        for gripper in grippers.values():
            gripper.reset()
        if jaw_cycle:
            jaw_cycle.reset()
        if inspection:
            inspection.reset()
        if compact:
            extend_cups({(4-r, c) for r, c in selected})
        if slides:
            for slot in slides.drives:
                slides.move(slot, idle_strokes[slot])
        sim.reset()
        robot.initialize()
        for rack in tubes.values():
            for tube in rack.values():
                tube.initialize()
        stopped = False
        ids = np.array([robot.get_dof_index(name) for name in ARM])
        robot.set_joint_positions(q0, joint_indices=ids)
        robot.set_joint_velocities(np.zeros(6), joint_indices=ids)
        refreshed_articulation = targets = robot_index = None

        def refresh_articulation():
            nonlocal refreshed_articulation, targets, robot_index
            sim.step(render=False, update_fabric=True)
            if not headless:
                sim.render()
            view = omni.physics.tensors.create_simulation_view("numpy")
            refreshed_articulation = view.create_articulation_view("/World/M0609/root_joint")
            targets = refreshed_articulation.get_dof_position_targets().copy()
            robot_index = np.array([0], dtype=np.int32)

        def tick_wire(frame):
            if not wait_for_play():
                return False
            sim.step(render=False, update_fabric=True)
            if not headless and frame % 2 == 0:
                jaw_cycle.update_cables()
                sim.render()
            return not stopped and not sim.is_stopped()

        source_rack_z = None
        for source, destination, mapping, action, points in route:
            if inspection and action == "grip":
                source_rack = stage.GetPrimAtPath("/World/FullA/Rack")
                source_rack_z = UsdGeom.XformCache().GetLocalToWorldTransform(
                    source_rack).ExtractTranslation()[2]
            elif source_rack_z is not None and action == "open_station":
                rack_z = UsdGeom.XformCache().GetLocalToWorldTransform(
                    source_rack).ExtractTranslation()[2]
                print(f"[station] source rack after first lift: ΔZ={(rack_z-source_rack_z)*1000:+.1f} mm",
                      flush=True)
                source_rack_z = None
            owner = "FullA" if source == "Buffer" else source
            single = source == "Buffer"
            slots = [src for src, _ in mapping]
            if compact:
                allowed_contacts.clear()
                allowed_contacts.update(f"/World/{owner}/Tube_{r}_{c}" for r, c in slots)
            if direct:
                allowed_contacts.clear()
                allowed_contacts.update(f"/World/{owner}/Tube_{r}_{c}"
                                        for r, c in (slots if action == "grip" else held_slots))
            for frame in range(360):
                if not wait_for_play():
                    return None
                t = min(frame/239, 1.)
                progress = t*t*(3-2*t)*(len(points)-1)
                i = min(int(progress),len(points)-2)
                q = points[i] + (progress-i)*(points[i+1]-points[i])
                if refreshed_articulation is None:
                    robot.apply_action(ArticulationAction(joint_positions=q, joint_indices=ids))
                else:
                    targets[0, ids] = q
                    refreshed_articulation.set_dof_position_targets(targets, robot_index)
                sim.step(render=False, update_fabric=True)
                if not headless and frame % 2 == 0:
                    if jaw_cycle:
                        jaw_cycle.update_cables()
                    sim.render()
                if unexpected_contacts:
                    print(f"FAIL: suction head contacted unselected tubes: {sorted(unexpected_contacts)}", flush=True)
                    return False
                if stopped or sim.is_stopped():
                    return None
            if jaw_cycle and action in ("grip", "release", "load_station", "unload_station"):
                if not jaw_cycle.wind(0., jaw_cycle.PAYOUT, tick_wire):
                    return None
            if action in ("grip", "unload_station"):
                gripper = grippers[owner]
                held = [(r,c) for r,c in slots if gripper.grip(
                    r,c,cup_row=COMPACT_CUP[0] if single else 4-r,
                    cup_column=COMPACT_CUP[1] if single else c,
                    cup_body=slides.bodies[4-r, c] if slides else None)]
                if len(held) != len(slots):
                    if action == "unload_station":
                        cache = UsdGeom.XformCache()
                        cap = UsdGeom.Cylinder(inspection.tube(1, 1).GetChild("Cap"))
                        target_cap = cache.GetLocalToWorldTransform(cap.GetPrim()).Transform(
                            Gf.Vec3d(0, 0, cap.GetHeightAttr().Get()/2))
                        tip = cache.GetLocalToWorldTransform(
                            stage.GetPrimAtPath(slides.bodies[3, 1])).ExtractTranslation()
                        print(f"[station] recovery cap={target_cap}, jaw={tip}", flush=True)
                    gripper.reset()
                    print(f"FAIL {source}: aligned {len(held)}/{len(slots)}", flush=True)
                    return False
                if jaw_cycle:
                    for r, c in slots:
                        jaw_cycle.jaw((4-r,c), 1.)
                if action == "unload_station":
                    inspection.unlock()
                held_slots.update(held)
                print(f"{source}: attached {held}", flush=True)
            elif action == "insert":
                src, dst = mapping[0]
                cup = (4-src[0], src[1])
                for extending in (True, False):
                    for frame in range(180):
                        if not wait_for_play():
                            return None
                        t = min((frame+1)/105, 1.)
                        t = t*t*(3-2*t)
                        slides.move(cup, slides.STROKE * (t if extending else 1-t))
                        sim.step(render=False, update_fabric=True)
                        if not headless and frame % 2 == 0:
                            sim.render()
                        if stopped or sim.is_stopped():
                            return None
                        if unexpected_contacts:
                            print(f"FAIL: indirect contact: {sorted(unexpected_contacts)}", flush=True)
                            return False
                    if guided:
                        slides.check_guides(stage, tool_path, cup, extending, idle_strokes)
                    if extending:
                        if not verify_tube(owner, destination, src, dst):
                            return False
                        grippers[owner].release(*src)
                        held_slots.remove(src)
                if not verify_tube(owner, destination, src, dst):
                    return False
                print(f"Verified direct {src} → {dst}; {len(held_slots)} still held", flush=True)
            elif action in ("release", "load_station"):
                for r,c in slots:
                    grippers[owner].release(r,c)
                    if jaw_cycle:
                        jaw_cycle.jaw((4-r,c), 0.)
                place = "Station" if action == "load_station" else destination
                print(f"{place}: released {len(slots)}", flush=True)
            if jaw_cycle and action in ("grip", "release", "load_station", "unload_station"):
                if not jaw_cycle.wind(jaw_cycle.PAYOUT, 0., tick_wire):
                    return None
            if action == "load_station":
                if not all(verify_tube(owner, "Station", src, dst) for src, dst in mapping):
                    return False
                inspection.lock()
            if action in ("open_station", "close_station"):
                if not inspection.door(action == "open_station", tick_wire):
                    return None
            elif action in ("remove_caps", "replace_caps"):
                if not inspection.caps(action == "remove_caps", tick_wire):
                    return None
            elif action == "inspect":
                inspection.require_caps_outside()
                if not (inspection.door(False, tick_wire)
                        and inspection.inspect(round(station_seconds / DT), tick_wire)
                        and inspection.door(True, tick_wire)):
                    return None
            elif action == "decap":
                if not jaw_cycle.decap(tick_wire):
                    return None
            elif (compact or wire_jaw) and action == "verify":
                for src, dst in mapping:
                    if not verify_tube(owner, destination, src, dst):
                        return False
                    print(f"Verified {destination}: {src[0]}-{src[1]} → {dst[0]}-{dst[1]}", flush=True)
                if destination == "Buffer":
                    extend_cups({COMPACT_CUP})
                    # Editing collider transforms rebuilds the tool's PhysX
                    # shapes and invalidates previously acquired tensor views.
                    refresh_articulation()
        assigned = {source: {} for source in tubes}
        for source, destination, mapping in transfers:
            owner = "FullA" if source == "Buffer" else source
            assigned[owner].update({src: (destination, dst) for src, dst in mapping})
        passed = True
        for source in tubes:
            for slot in ALL_SLOTS:
                destination, dst = assigned[source].get(slot, (source, slot))
                if not verify_tube(source, destination, slot, dst):
                    passed = False
        if passed and inspection:
            inspection.verify_finished()
        print("PASS: all requested slots transferred" if passed else "FAIL: slot verification", flush=True)
        return passed

    result = False
    try:
        while app.is_running():
            completed = attempt()
            if completed is not None:
                result = completed
                if headless:
                    break
                sim.pause()
                print("Stop → Play: restart; Pause → Play during a run: resume", flush=True)
            while app.is_running() and not (stopped or sim.is_stopped()):
                if sim.is_playing():
                    sim.pause()
                sim.render()
            while app.is_running() and not sim.is_playing():
                sim.render()
        return result
    finally:
        del subscription, contact_sub


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--b-slot", action="append", type=parse_slot)
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument("--wire-jaw-test", action="store_true", help="Transfer 12 tubes and remove one threaded cap")
    modes.add_argument("--guided-full-test", action="store_true", help="Test the full 3x4 guided hollow-rod head")
    modes.add_argument("--guided-test", action="store_true", help="Test two guided hollow rods at 25 mm pitch")
    modes.add_argument("--direct-test", action="store_true", help="Lift together, then insert with independent slides")
    modes.add_argument("--compact-test", action="store_true", help="Lift selected tubes together, then pack them into consecutive empty slots")
    modes.add_argument("--inspection-station-test", action="store_true")
    parser.add_argument("--inspection-seconds", type=float, default=4.)
    parser.add_argument("--publish-completion", action="store_true")
    parser.add_argument("--headless", action="store_true")
    args = parser.parse_args()
    selected = list(dict.fromkeys(args.b_slot or (COMPACT_INPUT if args.compact_test or args.direct_test or args.guided_full_test else [(2,3)])))
    if args.inspection_station_test and not (0 < args.inspection_seconds < float("inf")):
        parser.error("--inspection-seconds must be finite and positive")
    if args.inspection_station_test or args.wire_jaw_test:
        selected = ALL_SLOTS
    if args.guided_test:
        selected = sorted(set(args.b_slot or [(2, 2), (2, 3)]))
        if len(selected) != 2 or sum(abs(a-b) for a, b in zip(*selected)) != 1:
            parser.error("--guided-test requires two adjacent source slots")
    from isaacsim import SimulationApp
    app = SimulationApp({"headless":args.headless,"fast_shutdown":True})
    wire_jaw = args.wire_jaw_test or args.inspection_station_test
    try:
        return 0 if run(app,args.headless,selected,compact=args.compact_test,direct=args.direct_test or args.guided_test or args.guided_full_test,
                        guided=args.guided_test or args.guided_full_test, full_head=args.guided_full_test or wire_jaw, wire_jaw=wire_jaw,
                        station_seconds=args.inspection_seconds if args.inspection_station_test else None,
                        publish_ros=args.publish_completion) else 1
    except Exception:
        import traceback
        traceback.print_exc()
        sys.stderr.flush()
        return 1
    finally:
        app.close()


if __name__ == "__main__":
    sys.exit(main())
