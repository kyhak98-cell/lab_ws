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


def run(app, headless, selected):
    import omni.timeline
    import omni.usd
    from isaacsim.core.api import SimulationContext
    from isaacsim.core.prims import SingleArticulation, SingleRigidPrim
    from isaacsim.core.utils.types import ArticulationAction
    from isaacsim.core.utils.viewports import set_camera_view
    from pxr import Gf, Usd, UsdGeom, UsdLux, UsdPhysics
    from selective_vacuum import SelectiveVacuum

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

    root = stage.DefinePrim("/World/M0609", "Xform")
    root.GetReferences().AddReference(str(HERE / "M0609_Vacuum_3x4.usd"))
    robot = SingleArticulation(prim_path="/World/M0609/root_joint")
    tool_path = "/World/M0609/VacuumRackTool"

    rack_asset = HERE.parent / "loaded-blood-tube-rack.usda"
    tubes, grippers = {}, {}
    for name, (x, y) in CENTERS.items():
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
        rack_body.CreateKinematicEnabledAttr(True)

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
    ik.limits = np.array(data["limits"])

    def target(name, z):
        return np.array([*CENTERS[name], z])

    transfers = [("FullA","EmptyA",ALL_SLOTS), ("FullB","EmptyB",selected)]
    q0 = ik.solve(target("FullA", LIFT_Z), np.zeros(6), restarts=True)
    route = []
    previous = target("FullA", LIFT_Z)
    q = q0
    for source, destination, slots in transfers:
        for name, z, action in [
            (source,LIFT_Z,None),(source,PICK_Z,"grip"),(source,LIFT_Z,None),
            (destination,LIFT_Z,None),(destination,PICK_Z+.001,"release"),
            (destination,LIFT_Z,None),
        ]:
            next_position = target(name,z)
            points = [q]
            for alpha in np.linspace(0,1,25)[1:]:
                q = ik.solve(previous + alpha*(next_position-previous),q)
                points.append(q)
            route.append((name,source,slots,action,np.array(points)))
            previous = next_position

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
        for gripper in grippers.values():
            gripper.reset()
        sim.reset()
        robot.initialize()
        for rack in tubes.values():
            for tube in rack.values():
                tube.initialize()
        stopped = False
        ids = np.array([robot.get_dof_index(name) for name in ARM])
        robot.set_joint_positions(q0, joint_indices=ids)
        robot.set_joint_velocities(np.zeros(6), joint_indices=ids)
        for name, source, slots, action, points in route:
            for frame in range(360):
                if not wait_for_play():
                    return None
                t = min(frame/239, 1.)
                progress = t*t*(3-2*t)*(len(points)-1)
                i = min(int(progress),len(points)-2)
                q = points[i] + (progress-i)*(points[i+1]-points[i])
                robot.apply_action(ArticulationAction(joint_positions=q, joint_indices=ids))
                sim.step(render=False, update_fabric=True)
                if not headless and frame % 2 == 0:
                    sim.render()
                if stopped or sim.is_stopped():
                    return None
            if action == "grip":
                gripper = grippers[source]
                held = [(r,c) for r,c in slots if gripper.grip(r,c,cup_row=4-r)]
                if len(held) != len(slots):
                    gripper.reset()
                    print(f"FAIL {source}: aligned {len(held)}/{len(slots)}", flush=True)
                    return False
                print(f"{source}: attached {held}", flush=True)
            elif action == "release":
                for r,c in slots:
                    grippers[source].release(r,c)
                print(f"{name}: released {len(slots)}", flush=True)
        passed = True
        for source,destination,slots in transfers:
            for (r,c), tube in tubes[source].items():
                rack = destination if (r,c) in slots else source
                x,y = CENTERS[rack]
                expected = np.array([x-(r-2)*.025,y+(c-2.5)*.025,.008])
                actual,_ = tube.get_world_pose()
                if np.linalg.norm(actual[:2]-expected[:2]) > .003 or abs(actual[2]-expected[2]) > .004:
                    print(f"FAIL {source} slot {(r,c)}: actual {actual}, expected {expected}", flush=True)
                    passed = False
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
        del subscription


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--b-slot", action="append", type=parse_slot)
    parser.add_argument("--headless", action="store_true")
    args = parser.parse_args()
    selected = list(dict.fromkeys(args.b_slot or [(2,3)]))
    from isaacsim import SimulationApp
    app = SimulationApp({"headless":args.headless,"fast_shutdown":True})
    try:
        return 0 if run(app,args.headless,selected) else 1
    finally:
        app.close()


if __name__ == "__main__":
    sys.exit(main())
