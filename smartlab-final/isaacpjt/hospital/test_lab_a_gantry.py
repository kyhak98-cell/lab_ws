"""Validate Lab A cross slide and Y rail position."""

import argparse
from pathlib import Path
import sys
import traceback

PROJECT = Path(__file__).resolve().parents[3] / (
    "2026-11-27/https-chatgpt-com-share-6b094871-1198"
)
SCENE = PROJECT / (
    "outputs/객체탐지/09_새맵_탁자상판_회색/hospital_lobby_shared_reach.usda"
)
RUNTIME = Path(__file__).resolve().parent / "v5_light_zip/lab_ws/src/lab_pkg/sim"
BASE = "/Hospital/Furniture/LabA/Stand/ArmMount/M0609_2FG14/M0609/base_link"
DT = 1 / 60
SPEED = .18
TOLERANCE = .010


def run(app, args):
    import omni.timeline
    from isaacsim.core.prims import SingleArticulation
    from isaacsim.core.utils.types import ArticulationAction
    import numpy as np
    import omni.usd
    from isaacsim.core.api import SimulationContext
    from isaacsim.core.utils.viewports import set_camera_view
    from pxr import UsdGeom, UsdPhysics

    sys.path.insert(0, str(RUNTIME))
    from hospital_environment_runtime import setup_lab_a_rail

    context = omni.usd.get_context()
    if not context.open_stage(str(args.scene.resolve())):
        raise RuntimeError(f"Could not open scene: {args.scene}")
    stage = context.get_stage()
    base = stage.GetPrimAtPath(BASE)
    if not base:
        raise RuntimeError(f"Lab A 3×4 robot not found: {BASE}")
    origin = UsdGeom.XformCache().GetLocalToWorldTransform(base).ExtractTranslation()
    drive = setup_lab_a_rail(stage)
    if drive is None:
        raise RuntimeError("Could not initialize Lab A rail")
    limit = UsdPhysics.PrismaticJoint(drive.GetPrim()).GetUpperLimitAttr().Get()
    if args.travel > limit:
        raise RuntimeError(f"Requested displacement exceeds the rail limit of {limit:.2f} m")

    stand = stage.GetPrimAtPath("/Hospital/Furniture/LabA/Stand")
    beam = stand.GetChild("RailYCarriage")
    moving = [beam.GetChild(name) for name in ("MovingBeam", "MovingYTrack", "NorthWallShoe", "SouthWallShoe")]
    guides = [stand.GetChild(name) for name in ("WallGuide0", "WallGuide1")]
    cache = UsdGeom.XformCache()
    origins = {p.GetName(): cache.GetLocalToWorldTransform(p).ExtractTranslation()
               for p in moving + guides}

    sim = SimulationContext(physics_dt=DT, rendering_dt=DT, stage_units_in_meters=1.)
    timeline = omni.timeline.get_timeline_interface()
    if not args.headless:
        set_camera_view(eye=[10.2, 2.65, 4.4], target=[12.62, 4.45, 1.15])
    arm = SingleArticulation(prim_path="/Hospital/Furniture/LabA/Stand/RailWorldAnchor")
    waypoints = (("dock", -.32, 0.), ("X home", 0., 0.),
                 ("north", 0., args.travel), ("south", 0., -args.travel), ("home", 0., 0.))
    index, target, settle = 0, np.zeros(2), 0
    running = False
    sim.play()
    while app.is_running():
        if timeline.is_stopped():
            if running:
                index, target, settle = 0, np.zeros(2), 0
                running = False
                print("STOP: reset. Press Play to start again.", flush=True)
            app.update()
            continue
        if not timeline.is_playing() or index == len(waypoints):
            app.update()
            if index == len(waypoints) and timeline.is_playing():
                timeline.pause()
            continue

        if not running:
            arm.initialize()
            rail_index = np.array([arm.get_dof_index("Rail_X"), arm.get_dof_index("Rail_Y")])
            running = True
        label, x, y = waypoints[index]
        destination = np.array([x,y])
        target += np.clip(destination - target, -np.array([.075,SPEED])*DT,
                          np.array([.075,SPEED])*DT)
        arm.apply_action(ArticulationAction(joint_positions=target, joint_indices=rail_index))
        sim.step(render=not args.headless, update_fabric=True)
        if not timeline.is_playing() or np.max(np.abs(target-destination)) > 1e-6:
            continue

        pos = UsdGeom.XformCache().GetLocalToWorldTransform(base).ExtractTranslation()
        displacement = pos - origin
        if (abs(displacement[0]-x) <= .001 and abs(displacement[1]-y) <= TOLERANCE
                and abs(displacement[2]) <= .02):
            print(f"[rail] {label}: ΔX={displacement[0]:+.3f} m ΔY={displacement[1]:+.3f} m "
                  f"ΔZ={displacement[2]:+.3f} m", flush=True)
            cache = UsdGeom.XformCache()
            for prim in moving + guides:
                name = prim.GetName()
                shift = cache.GetLocalToWorldTransform(prim).ExtractTranslation() - origins[name]
                expected_x = x if prim in moving else 0.
                if (shift - type(shift)(expected_x, 0., 0.)).GetLength() > .002:
                    raise RuntimeError(f"{label}: {name} moved {shift}, expected ΔX={expected_x:+.3f}; carrier={cache.GetLocalToWorldTransform(beam).ExtractTranslation()}; DOFs={arm.get_joint_positions(joint_indices=rail_index)}")
                print(f"[gantry] {label}: {name} ΔX={shift[0]:+.3f} ΔY={shift[1]:+.3f}", flush=True)
            index += 1
            settle = 0
            if index == len(waypoints):
                print("GANTRY PASS: complete beam moves in X; wall guides stay fixed. GUI restart: Stop → Play.", flush=True)
                if args.headless:
                    return 0
                timeline.pause()
        else:
            settle += 1
            if settle > 180:
                raise RuntimeError(f"{label}: rail did not reach {destination} m, measured {displacement}, DOF={arm.get_joint_positions(joint_indices=rail_index)}, applied={arm.get_applied_action()}, step={sim.current_time_step_index}")
    return 1 if args.headless else 0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scene", type=Path, default=SCENE)
    parser.add_argument("--travel", type=float, default=.60, help="One-way distance from center in meters")
    parser.add_argument("--headless", action="store_true")
    args = parser.parse_args()
    if not 0 < args.travel <= .70:
        parser.error("--travel must be in (0, 0.70]")
    from isaacsim import SimulationApp

    app = SimulationApp({"headless": args.headless, "fast_shutdown": True})
    try:
        return run(app, args)
    except Exception:
        traceback.print_exc()
        sys.stderr.flush()
        return 1
    finally:
        app.close()


if __name__ == "__main__":
    sys.exit(main())
