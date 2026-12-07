"""Run the gray-table four-camera map with a one-shot conveyor stop."""
from pathlib import Path
import runpy
import sys

HERE = Path(__file__).resolve().parent
BASE = HERE.parents[2]
STATE = HERE / "state"


def main():
    from functools import wraps

    STATE.mkdir(exist_ok=True)
    for name in ("ready", "request", "applied", ".applied"):
        (STATE / name).unlink(missing_ok=True)
    source = BASE / "work/lab_ws3_gray_tables/lab_ws/src/lab_pkg/sim/open_hospital_only.py"
    if not source.is_file():
        raise FileNotFoundError(source)
    sys.path.insert(0, str(source.parent))
    from hospital_environment_runtime import ConveyorBelt

    original_init = ConveyorBelt.__init__
    original_step = ConveyorBelt.step

    @wraps(original_init)
    def init(self, stage):
        self.stop_surfaces = []
        self.belt_stopped = False
        original_init(self, stage)
        from pxr import Usd
        for prim in Usd.PrimRange(self.prim.GetParent()):
            attr = prim.GetAttribute("physxSurfaceVelocity:surfaceVelocity")
            if attr and attr.HasAuthoredValueOpinion():
                self.stop_surfaces.append(attr)
        if not self.stop_surfaces:
            raise RuntimeError("No PhysX belt surfaces found")
        (STATE / "ready").write_text(str(len(self.stop_surfaces)))
        print(f"STOP_SCENE_READY surfaces={len(self.stop_surfaces)} state={STATE}", flush=True)

    @wraps(original_step)
    def step(self, t):
        if self.belt_stopped:
            return
        request = STATE / "request"
        if self.stop_surfaces and request.is_file():
            from pxr import Gf, Usd
            token = request.read_text()
            stage = self.prim.GetStage()
            with Usd.EditContext(stage, stage.GetSessionLayer()):
                for attr in self.stop_surfaces:
                    if not attr.Set(Gf.Vec3f(0)):
                        raise RuntimeError(f"Failed to stop {attr.GetPath()}")
            self.belt_stopped = True
            tmp = STATE / ".applied"
            tmp.write_text(token)
            tmp.replace(STATE / "applied")
            print(f"BELT_SURFACES_ZERO {token} | visual strips frozen", flush=True)
            return
        original_step(self, t)

    ConveyorBelt.__init__ = init
    ConveyorBelt.step = step
    launcher = runpy.run_path(str(BASE / "outputs/open_hospital_work_cctv.py"))["main"]
    sys.argv = [sys.argv[0], "--map-launcher", str(source), "--overview"]
    try:
        launcher()
    finally:
        ConveyorBelt.__init__ = original_init
        ConveyorBelt.step = original_step
        (STATE / "ready").unlink(missing_ok=True)


if __name__ == "__main__":
    main()
