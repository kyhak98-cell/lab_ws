"""Load the black belt map with a session-only dynamic rack and stop control."""
from pathlib import Path
import runpy
import sys

HERE = Path(__file__).resolve().parent
STATE = HERE / "belt_test_state"


def main():
    outputs = HERE.parents[1]
    source, = outputs.glob("*QR*/lab_ws*black*/src/lab_pkg/sim/open_hospital_only.py")
    asset = source.parents[1] / "assets/loaded-blood-tube-rack.usda"
    empty = "--empty" in sys.argv
    STATE.mkdir(exist_ok=True)
    for name in ("ready", "request", "applied"):
        (STATE / name).unlink(missing_ok=True)

    sys.path.insert(0, str(source.parent))
    from hospital_environment_runtime import ConveyorBelt

    init_original, step_original = ConveyorBelt.__init__, ConveyorBelt.step

    def init(self, stage):
        from pxr import Gf, Usd, UsdGeom, UsdPhysics

        self.test_surfaces = {}
        self.test_stopped = False
        init_original(self, stage)
        for prim in Usd.PrimRange(self.prim.GetParent()):
            velocity = prim.GetAttribute("physxSurfaceVelocity:surfaceVelocity")
            if velocity and velocity.HasAuthoredValueOpinion():
                self.test_surfaces[velocity] = velocity.Get()
        if not self.test_surfaces:
            raise RuntimeError("No conveyor surface velocities found")
        if not empty:
            if not asset.is_file():
                raise FileNotFoundError(asset)
            with Usd.EditContext(stage, stage.GetSessionLayer()):
                root = UsdGeom.Xform.Define(stage, "/ConveyorStopTestRack")
                rack = stage.DefinePrim("/ConveyorStopTestRack/Rack", "Xform")
                rack.GetReferences().AddReference(str(asset), "/LoadedTubeRack/Rack")
                if not rack.HasAPI(UsdPhysics.RigidBodyAPI):
                    raise RuntimeError("Test rack rigid body missing")
                body = UsdPhysics.RigidBodyAPI(rack)
                body.CreateRigidBodyEnabledAttr(True)
                body.CreateKinematicEnabledAttr(False)
                bounds = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_])
                box = bounds.ComputeWorldBound(rack).ComputeAlignedRange()
                center = box.GetMidpoint()
                base = Gf.Vec3d(center[0], center[1], box.GetMin()[2])
                root.AddTranslateOp().Set(Gf.Vec3d(1.60, 3.52, .752) - base)
        (STATE / "ready").write_text("empty" if empty else "rack")
        print("BELT_STOP_TEST_READY", flush=True)

    def step(self, t):
        from pxr import Gf, Usd

        stage = self.prim.GetStage()
        if t == 0 and self.test_stopped:
            with Usd.EditContext(stage, stage.GetSessionLayer()):
                for attr, value in self.test_surfaces.items():
                    attr.Set(value)
            self.test_stopped = False
            (STATE / "applied").unlink(missing_ok=True)
        if self.test_stopped:
            return
        path = STATE / "request"
        if t > 0 and self.test_surfaces and path.is_file():
            token = path.read_text()
            path.unlink()
            with Usd.EditContext(stage, stage.GetSessionLayer()):
                for attr in self.test_surfaces:
                    if not attr.Set(Gf.Vec3f(0)):
                        raise RuntimeError(f"Could not zero {attr.GetPath()}")
            self.test_stopped = True
            (STATE / "applied").write_text(token)
            print(f"BELT_SURFACES_ZERO {token}", flush=True)
            return
        step_original(self, t)

    ConveyorBelt.__init__, ConveyorBelt.step = init, step
    try:
        sys.argv = [sys.argv[0], "--map-launcher", str(source)]
        runpy.run_path(str(outputs / "open_hospital_work_cctv.py"))["main"]()
    finally:
        ConveyorBelt.__init__, ConveyorBelt.step = init_original, step_original
        (STATE / "ready").unlink(missing_ok=True)
        (STATE / "request").unlink(missing_ok=True)


if __name__ == "__main__":
    main()
