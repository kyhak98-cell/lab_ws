"""Carry the already-seated 45-degree TargetA to the existing red destination."""
import asyncio
import json
from pathlib import Path
import runpy
import time
import traceback

HERE = Path(__file__).resolve().parent
EXISTING = HERE.parents[1]
LAB = Path.home() / "Documents/Codex/lab_ws/isaacpjt/specimen_lab"
REPORT = HERE / "inspection_diagonal_transport_result.txt"


async def transport_in_isaac(result_file):
    import numpy as np
    import omni.physx
    import omni.timeline
    import omni.usd
    from isaacsim.core.prims import SingleArticulation, SingleRigidPrim
    from isaacsim.core.utils.types import ArticulationAction
    from pxr import Gf, PhysicsSchemaTools, Usd, UsdGeom, UsdPhysics

    timeline = omni.timeline.get_timeline_interface()
    stage = omni.usd.get_context().get_stage()
    state = {"state": "ERROR", "motion_started": False}
    subscription = None
    try:
        if stage is None or not timeline.is_playing():
            raise RuntimeError("Keep the seated scene playing.")
        seated = json.loads((EXISTING / "inspection_diagonal_seat_result.txt").read_text())
        if seated["state"] != "DIAGONAL_SEAT_PASS":
            raise RuntimeError("Run the diagonal seating test first.")
        state["inspection_id"] = seated["inspection_id"]

        helper = runpy.run_path(str(EXISTING / "inspection_pickup_preview.py"))
        rack_path, arm_path = helper["RACK_PATH"], helper["ROBOT_PATH"]
        rack, arm = (stage.GetPrimAtPath(path) for path in (rack_path, arm_path))
        if not rack.IsValid() or not arm.IsValid():
            raise RuntimeError("Missing TargetA or right arm.")
        articulation, = [p for p in Usd.PrimRange(arm) if p.HasAPI(UsdPhysics.ArticulationRootAPI)]
        robot = SingleArticulation(prim_path=str(articulation.GetPath()))
        robot.initialize()
        body = SingleRigidPrim(prim_path=rack_path)
        body.initialize()

        module = runpy.run_path(str(LAB / "test_specimen_table_ends.py"))
        robot_asset = Usd.Stage.Open(str(LAB / "M0609_2FG14_LTip.usd"))
        ik = module["get_ik"](robot_asset.GetDefaultPrim().GetCustomDataByKey("m0609Kinematics"))
        indices = np.array([robot.get_dof_index(n) for n in module["ARM"] + module["JAWS"]])
        if len(set(indices)) != 8 or np.any(indices < 0):
            raise RuntimeError("Could not find the eight arm and jaw joints.")
        joints = np.asarray(robot.get_joint_positions(joint_indices=indices))
        if joints.shape != (8,) or not np.isfinite(joints).all():
            raise RuntimeError("Could not read the arm and jaw joints.")
        jaw = module["SEATED_JAW"]
        q = joints[:6].copy()
        local_tcp, facing, _, _ = ik.pose(q)

        frame = UsdGeom.XformCache().GetLocalToWorldTransform(arm)
        inverse = frame.GetInverse()
        tcp = np.array(frame.Transform(Gf.Vec3d(*local_tcp)))
        origin, quat = body.get_world_pose()
        origin = np.asarray(origin, dtype=float)
        quat = np.asarray(quat, dtype=float)

        def rotation(qwxyz):
            w, x, y, z = np.asarray(qwxyz, dtype=float)
            return np.array([
                [1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)],
            ])

        rack_basis = rotation(quat)
        rack_center_local = np.array([.06, .04, 0.])
        center = origin + rack_basis @ rack_center_local
        source = json.loads(Path(result_file).read_text(encoding="utf-8"))
        if source["inspection_id"] != seated["inspection_id"] or source["frame_id"] != "world":
            raise RuntimeError("The seating and inspection IDs or frames differ.")
        item, = source["candidates"]
        expected_tcp_xy = np.asarray(item["world_position"][:2]) + np.array(seated["pickup_xy_offset_m"])
        if (np.linalg.norm(tcp[:2] - expected_tcp_xy) > .01
                or not .825 <= tcp[2] <= .840
                or not .752 <= origin[2] <= .765
                or np.any(np.abs(joints[6:] - jaw) > .002)):
            raise RuntimeError("The arm or rack is no longer in the verified seated pose.")

        tube_bodies = []
        for row in range(1, 4):
            for col in range(1, 5):
                name = "InspectionTestTube" if (row, col) == (1, 1) else f"InspectionTestTube_{row}_{col}"
                tube_path = f"{rack.GetParent().GetPath()}/{name}"
                if not stage.GetPrimAtPath(tube_path).IsValid():
                    raise RuntimeError(f"Missing tube: {tube_path}")
                tube = SingleRigidPrim(prim_path=tube_path)
                tube.initialize()
                expected = np.array([.0225 + (col-1)*.025, .015 + (row-1)*.025, .008])
                tube_bodies.append((tube, name, expected))

        def check_tubes():
            p, orientation = body.get_world_pose()
            inv_rotation = rotation(orientation).T
            offsets = {}
            for tube, name, expected in tube_bodies:
                position = tube.get_world_pose()[0]
                distance = float(np.linalg.norm(inv_rotation @ (position - p) - expected))
                offsets[name] = 1000 * distance
                if distance > .005:
                    raise RuntimeError(f"Tube outside its slot: {name} ({1000*distance:.1f} mm).")
            state["max_tube_offset_mm"] = max(offsets.values())

        check_tubes()
        fingers = {f"{arm_path}/fg14_{side}_finger" for side in ("left", "right")}
        supported = {}
        unwanted = set()

        def on_contact(headers, data):
            for h in headers:
                if not h.num_contact_data:
                    continue
                a, b = (str(PhysicsSchemaTools.intToSdfPath(v)) for v in (h.actor0, h.actor1))
                if any(p.startswith(arm_path + "/") for p in (a, b)) and any(
                    "/InspectionTestTube" in p for p in (a, b)
                ):
                    unwanted.add("jaw-to-tube contact")
                colliders = [str(PhysicsSchemaTools.intToSdfPath(v)) for v in (h.collider0, h.collider1)]
                if rack_path in (a, b) and any(p.endswith("/LTip") for p in colliders):
                    first = h.contact_data_offset
                    if any(abs(data[i].normal[2]) >= .9 for i in range(first, first+h.num_contact_data)):
                        for finger in fingers.intersection((a, b)):
                            supported[finger] = time.monotonic()

        subscription = omni.physx.get_physx_simulation_interface().subscribe_contact_report_events(on_contact)
        destination = np.asarray(source["destination_xy_m"], dtype=float)
        if destination.shape != (2,) or not np.allclose(destination, [1.60, 2.87], atol=1e-6):
            raise RuntimeError("Destination is outside the validated diagonal test target.")
        drop_xy = tcp[:2] + destination - center[:2]
        drop_z = tcp[2] - (origin[2] - .7502)
        high_point = np.array([tcp[0], tcp[1], .92])
        high_destination = np.r_[drop_xy, .92]
        drop = np.r_[drop_xy, drop_z]
        state["drop_tcp_world_m"] = drop.tolist()
        state["target_rack_center_xy_m"] = destination.tolist()

        solver = type(ik).solve.__globals__
        original_orientation = solver["ORIENTATION"]
        axis = np.array(inverse.TransformDir(Gf.Vec3d(0, 0, 1)))
        axis /= np.linalg.norm(axis)
        yaw_delta = (item["yaw_deg"] - 90 + 90) % 180 - 90
        goal_orientation = module["rotation"](axis, np.deg2rad(yaw_delta)) @ original_orientation
        if np.linalg.norm(facing - goal_orientation) > .06:
            raise RuntimeError("The gripper no longer has the verified diagonal orientation.")

        paths = {}
        previous = tcp.copy()
        try:
            solver["ORIENTATION"] = goal_orientation
            for name, target in (("lift", high_point), ("transfer", high_destination),
                                 ("lower", drop), ("retreat", high_destination)):
                samples = max(2, int(np.ceil(np.linalg.norm(target-previous) / .003)))
                commands = []
                for fraction in np.linspace(0, 1, samples+1)[1:]:
                    xyz = previous + fraction * (target-previous)
                    point = np.array(inverse.Transform(Gf.Vec3d(*xyz)))
                    next_q = ik.solve(point, q)
                    if np.max(np.abs(next_q - q)) > .05:
                        raise RuntimeError(f"{name} required a joint step over 0.05 rad.")
                    commands.append(next_q)
                    q = next_q
                paths[name] = commands
                previous = target
        finally:
            solver["ORIENTATION"] = original_orientation

        def check_active(require_support):
            if not timeline.is_playing() or omni.usd.get_context().get_stage() != stage:
                raise RuntimeError("Simulation paused or stage changed.")
            if unwanted:
                raise RuntimeError(", ".join(sorted(unwanted)))
            if require_support and {
                p for p, stamp in supported.items() if time.monotonic() - stamp < .25
            } != fingers:
                raise RuntimeError("Lost bilateral vertical L-tip support.")

        def send(arm_joints, opening):
            robot.apply_action(ArticulationAction(
                joint_positions=np.r_[arm_joints, opening, opening], joint_indices=indices
            ))
            state["motion_started"] = True

        await asyncio.sleep(.3)
        check_active(True)
        for phase in ("lift", "transfer", "lower"):
            state["phase"] = phase
            for command in paths[phase]:
                rack_z = body.get_world_pose()[0][2]
                check_active(phase != "lower" or rack_z > .755)
                check_tubes()
                send(command, jaw)
                await asyncio.sleep(.065)
            await asyncio.sleep(.4)
            check_active(phase != "lower")
            check_tubes()
            if phase == "lift":
                rise = float(body.get_world_pose()[0][2] - origin[2])
                state["full_lift_mm"] = 1000 * rise
                if rise < .05:
                    raise RuntimeError("Rack did not rise at least 50 mm before transfer.")

        actual_position, actual_orientation = body.get_world_pose()
        actual_center = actual_position + rotation(actual_orientation) @ rack_center_local
        if abs(actual_position[2] - .7502) > .006 or np.linalg.norm(actual_center[:2] - destination) > .015:
            raise RuntimeError("Rack is not at the red drop location and table height. Jaws remain closed.")
        state["phase"] = "release"
        for opening in np.linspace(jaw, .025, 30)[1:]:
            check_active(False)
            send(paths["lower"][-1], opening)
            await asyncio.sleep(.04)
        await asyncio.sleep(.5)
        check_tubes()
        state["phase"] = "retreat"
        for command in paths["retreat"]:
            check_active(False)
            send(command, .025)
            await asyncio.sleep(.065)
        await asyncio.sleep(.4)
        check_tubes()
        position, orientation = body.get_world_pose()
        final_center = position + rotation(orientation) @ rack_center_local
        state["final_rack_center_m"] = final_center.tolist()
        state["drop_xy_error_mm"] = float(1000*np.linalg.norm(final_center[:2] - destination))
        if state["drop_xy_error_mm"] > 15 or abs(position[2] - .7502) > .006:
            raise RuntimeError("Rack moved outside drop tolerance after release.")
        state["state"] = "DIAGONAL_TRANSPORT_PASS"
    except Exception:
        if state["motion_started"]:
            timeline.pause()
        state["error"] = traceback.format_exc()
    finally:
        subscription = None
        REPORT.write_text(json.dumps(state, indent=2), encoding="utf-8")
        print(f"{state['state']}: {REPORT}")
    return state
