"""Isaac Sim 5.1 standalone demonstration of a rotary ring vial gripper."""
import argparse
import math

from isaacsim import SimulationApp


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--gravity", type=float, choices=(0.0, 9.81), default=9.81)
    parser.add_argument("--friction", type=float, default=0.5)
    parser.add_argument("--pad-force", type=float, default=1.0, help="Drive force cap per pad, N")
    parser.add_argument("--headless", action="store_true")
    parser.add_argument("--exit-after-demo", action="store_true")
    args = parser.parse_args()
    if args.friction < 0 or args.pad_force <= 0:
        parser.error("Friction must be nonnegative and pad force must be positive.")
    app = SimulationApp({"headless": args.headless})
    try:
        run(app, args)
    finally:
        app.close()


def run(app, args):
    import omni.usd
    from isaacsim.core.api import SimulationContext
    from isaacsim.core.utils.viewports import set_camera_view
    from pxr import Gf, UsdGeom, UsdLux, UsdPhysics, UsdShade

    dt = 1 / 120
    omni.usd.get_context().new_stage()
    stage = omni.usd.get_context().get_stage()
    UsdGeom.SetStageMetersPerUnit(stage, 1)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdPhysics.SetStageKilogramsPerUnit(stage, 1)
    sim = SimulationContext(physics_dt=dt, rendering_dt=1 / 60, stage_units_in_meters=1)
    scene = UsdPhysics.Scene.Get(stage, "/physicsScene")
    if not scene:
        scene = next((UsdPhysics.Scene(p) for p in stage.Traverse() if p.IsA(UsdPhysics.Scene)), None)
    if not scene:
        raise RuntimeError("SimulationContext did not create a physics scene.")
    scene.CreateGravityDirectionAttr().Set(Gf.Vec3f(0, 0, -1))
    scene.CreateGravityMagnitudeAttr().Set(args.gravity)

    material = UsdShade.Material.Define(stage, "/World/GripMaterial")
    physics_material = UsdPhysics.MaterialAPI.Apply(material.GetPrim())
    physics_material.CreateStaticFrictionAttr(args.friction)
    physics_material.CreateDynamicFrictionAttr(args.friction * 0.8)
    physics_material.CreateRestitutionAttr(0.0)

    def cube(path, position, size, color, *, collision=False, angle=0.0):
        shape = UsdGeom.Cube.Define(stage, path)
        shape.CreateSizeAttr(1)
        shape.AddTranslateOp().Set(Gf.Vec3d(*position))
        shape.AddRotateZOp().Set(angle)
        shape.AddScaleOp().Set(Gf.Vec3f(*size))
        shape.CreateDisplayColorAttr([Gf.Vec3f(*color)])
        if collision:
            UsdPhysics.CollisionAPI.Apply(shape.GetPrim())
        return shape

    def rigid(path, position, mass, *, kinematic=False):
        body = UsdGeom.Xform.Define(stage, path)
        translation = body.AddTranslateOp()
        translation.Set(Gf.Vec3d(*position))
        api = UsdPhysics.RigidBodyAPI.Apply(body.GetPrim())
        api.CreateKinematicEnabledAttr(kinematic)
        UsdPhysics.MassAPI.Apply(body.GetPrim()).CreateMassAttr(mass)
        return body, translation

    def use_grip_material(shape):
        UsdShade.MaterialBindingAPI.Apply(shape.GetPrim()).Bind(
            material, materialPurpose="physics"
        )

    tube_radius, tube_height = 0.008, 0.082
    support_top = 0.012
    tube_z = support_top + tube_height / 2
    grip_z = 0.068
    pad_depth = 0.006
    pad_radius = tube_radius + pad_depth / 2 + 0.005
    lift = 0.05

    cube("/World/Support", (0, 0, support_top / 2), (0.14, 0.12, support_top),
         (0.22, 0.30, 0.40), collision=True)

    tube, _ = rigid("/World/Vial", (0, 0, tube_z), 0.030)
    cylinder = UsdGeom.Cylinder.Define(stage, "/World/Vial/Glass")
    cylinder.CreateRadiusAttr(tube_radius)
    cylinder.CreateHeightAttr(tube_height)
    cylinder.CreateAxisAttr(UsdGeom.Tokens.z)
    cylinder.CreateDisplayColorAttr([Gf.Vec3f(0.27, 0.72, 0.87)])
    UsdPhysics.CollisionAPI.Apply(cylinder.GetPrim())
    use_grip_material(cylinder)

    head, head_position = rigid("/World/Head", (0, 0, grip_z), 0.3, kinematic=True)
    ring = UsdGeom.Xform.Define(stage, "/World/Head/RotatingRing")
    ring_angle = ring.AddRotateZOp()
    ring_angle.Set(0.0)
    for segment in range(32):
        angle = segment * 2 * math.pi / 32
        radius = 0.026
        color = (1.0, 0.65, 0.03) if segment in (0, 16) else (0.12, 0.17, 0.23)
        cube(f"/World/Head/RotatingRing/Segment{segment}",
             (radius * math.cos(angle), radius * math.sin(angle), 0),
             (0.004, 0.0055, 0.008), color, angle=math.degrees(angle))

    drive_targets = []
    for index in range(3):
        angle = index * 2 * math.pi / 3
        x = pad_radius * math.cos(angle)
        y = pad_radius * math.sin(angle)
        path = f"/World/Pad{index}"
        pad, _ = rigid(path, (x, y, grip_z), 0.012)
        surface = cube(f"{path}/Contact", (0, 0, 0), (pad_depth, 0.007, 0.016),
                       (0.94, 0.12, 0.42), collision=True, angle=math.degrees(angle))
        use_grip_material(surface)

        joint = UsdPhysics.PrismaticJoint.Define(stage, f"/World/PadJoint{index}")
        joint.CreateBody0Rel().SetTargets([head.GetPath()])
        joint.CreateBody1Rel().SetTargets([pad.GetPath()])
        joint.CreateAxisAttr(UsdPhysics.Tokens.x)
        joint.CreateLocalPos0Attr(Gf.Vec3f(x, y, 0))
        joint.CreateLocalPos1Attr(Gf.Vec3f(0))
        orientation = Gf.Rotation(Gf.Vec3d(0, 0, 1), math.degrees(angle)).GetQuat()
        for attr in (joint.CreateLocalRot0Attr(), joint.CreateLocalRot1Attr()):
            attr.Set(Gf.Quatf(orientation.GetReal(), Gf.Vec3f(orientation.GetImaginary())))
        joint.CreateLowerLimitAttr(-0.009)
        joint.CreateUpperLimitAttr(0.002)
        joint.CreateCollisionEnabledAttr(False)

        drive = UsdPhysics.DriveAPI.Apply(joint.GetPrim(), "linear")
        drive.CreateTypeAttr(UsdPhysics.Tokens.force)
        drive.CreateStiffnessAttr(2000)
        drive.CreateDampingAttr(12)
        drive.CreateMaxForceAttr(args.pad_force)
        drive_targets.append(drive.CreateTargetPositionAttr(0.0))

    light = UsdLux.DomeLight.Define(stage, "/World/Light")
    light.CreateIntensityAttr(500)
    if not args.headless:
        set_camera_view(eye=[0.29, -0.34, 0.23], target=[0, 0, 0.065])

    def smooth(value):
        value = max(0.0, min(value, 1.0))
        return value * value * (3 - 2 * value)

    def height():
        transform = tube.ComputeLocalToWorldTransform(0)
        return transform.ExtractTranslation()[2]

    sim.reset()
    peak = float("-inf")
    hold_error = 0.0
    initial_height = None
    for frame in range(int(7 / dt)):
        t = frame * dt
        closed = smooth((t - 0.75) / 1.0) * (1 - smooth((t - 5.75) / 0.65))
        offset = lift * (smooth((t - 2.0) / 1.25) - smooth((t - 4.25) / 1.25))
        ring_angle.Set(35 * closed)
        for target in drive_targets:
            target.Set(-0.0065 * closed)
        head_position.Set(Gf.Vec3d(0, 0, grip_z + offset))
        sim.step(render=not args.headless and frame % 2 == 0)
        if frame == 60:
            initial_height = height()
        if initial_height is not None:
            rise = height() - initial_height
            peak = max(peak, rise)
            if 3.5 <= t <= 4.2:
                hold_error = max(hold_error, abs(rise - lift))

    return_error = abs(height() - initial_height)
    passed = peak >= 0.045 and hold_error <= 0.005 and return_error <= 0.005
    print(f"gravity={args.gravity:g} m/s² | peak vial lift={peak * 1000:.1f} mm | "
          f"max hold error={hold_error * 1000:.1f} mm | "
          f"return error={return_error * 1000:.1f} mm | {'PASS' if passed else 'FAIL'}",
          flush=True)
    if not (args.headless or args.exit_after_demo):
        sim.pause()
        while app.is_running():
            app.update()
    if not passed:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
