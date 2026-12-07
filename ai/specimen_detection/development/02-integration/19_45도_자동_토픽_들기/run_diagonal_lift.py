"""Run a one-PC, one-shot CCTV-to-lift test in Isaac Sim."""
import asyncio
import os
from pathlib import Path
import runpy
import subprocess
from tempfile import TemporaryDirectory
import time

HERE = Path(__file__).resolve().parent
OUTPUTS = HERE.parents[1]
HOSPITAL = Path.home() / "Documents/Codex/lab_ws/isaacpjt/hospital"
WS = Path.home() / "specimen_ai_ws"
PREVIOUS = HERE.parent / "18_45도_임시토픽_반대편_운반"


def start_ros(executable, *args):
    env = os.environ.copy()
    for key in ("PYTHONHOME", "PYTHONPATH", "LD_LIBRARY_PATH", "AMENT_PREFIX_PATH",
                "COLCON_PREFIX_PATH", "CMAKE_PREFIX_PATH", "VIRTUAL_ENV"):
        env.pop(key, None)
    return subprocess.Popen([
        "/bin/bash", "-c",
        'source /opt/ros/jazzy/setup.bash && source "$1/install/local_setup.bash" '
        '&& cd "$1" && shift && exec "$@"',
        "ros-worker", str(WS), str(executable), *map(str, args),
    ], env=env)


def main():
    os.environ.setdefault("ROS_DOMAIN_ID", "153")

    from isaacsim import SimulationApp

    app = SimulationApp({"headless": False})
    workers = []
    timeline = None
    task = None
    try:
        import omni.timeline
        import omni.usd
        from isaacsim.core.utils.extensions import enable_extension
        from isaacsim.core.utils.stage import is_stage_loading
        from omni.kit.viewport.utility import get_active_viewport
        from pxr import Usd, UsdPhysics

        enable_extension("isaacsim.core.nodes")
        enable_extension("isaacsim.ros2.bridge")
        app.update()
        context = omni.usd.get_context()
        if not context.open_stage(str(HOSPITAL / "hospital_lobby_shared_reach.usda")):
            raise RuntimeError("Could not open the original hospital scene.")
        app.update()
        while app.is_running() and is_stage_loading():
            app.update()
        if not app.is_running():
            return 1

        timeline = omni.timeline.get_timeline_interface()
        timeline.stop()
        app.update()
        setup = runpy.run_path(str(PREVIOUS / "run_diagonal_topic_test.py"))
        setup["prepare"]()
        stage = context.get_stage()
        rack_body = UsdPhysics.RigidBodyAPI.Get(stage, "/Hospital/SpecimenRacks/TargetA/Rack")
        if not rack_body:
            raise RuntimeError("TargetA rack rigid body is missing.")
        with Usd.EditContext(stage, stage.GetSessionLayer()):
            rack_body.CreateRigidBodyEnabledAttr().Set(True)
            rack_body.CreateKinematicEnabledAttr().Set(False)

        camera = runpy.run_path(str(HOSPITAL / "open_hospital_lobby.py"))
        camera["setup_cctv_graph"](stage)
        viewport = get_active_viewport()
        if viewport:
            viewport.camera_path = camera["TOP_CAMERA"]

        with TemporaryDirectory(prefix="diagonal-lift-") as temp:
            goal = Path(temp) / "goal.json"
            # Only this local inspection process should answer the request.
            workers.append(start_ros(Path.home() / ".venvs/specimen_yolo/bin/python",
                                     WS / "inspect_live.py", "--ros-args",
                                     "-p", "device:=cuda:0", "-p", f"debug_dir:={WS / 'live_debug'}"))
            timeline.play()
            workers.append(start_ros("/usr/bin/python3", PREVIOUS / "relay_diagonal_goal.py",
                                     "--output", goal))
            deadline = time.monotonic() + 55
            while app.is_running() and workers[1].poll() is None:
                if workers[0].poll() is not None or time.monotonic() >= deadline:
                    raise RuntimeError("Local inspection stopped or timed out.")
                app.update()
            if not app.is_running() or workers[1].returncode != 0 or not goal.is_file():
                raise RuntimeError("No validated 45-degree goal was received.")

            import json
            data = json.loads(goal.read_text())
            print(f"LIFT_GOAL_RECEIVED {data['inspection_id']} {data['candidates']}", flush=True)
            lift = runpy.run_path(str(OUTPUTS / "inspection_diagonal_seat_retry.py"))["run"]
            task = asyncio.ensure_future(lift(str(goal), log_only_during_lift=True))
            while app.is_running() and not task.done():
                app.update()
            if not task.done():
                return 1
            result = task.result()
            print(f"LIFT_TEST_RESULT {result['state']}", flush=True)
            while app.is_running():
                app.update()
            return 0 if result["state"] == "DIAGONAL_SEAT_PASS" else 1
    finally:
        if task is not None and not task.done():
            task.cancel()
        if timeline is not None:
            timeline.pause()
        for worker in workers:
            if worker.poll() is None:
                worker.terminate()
                try:
                    worker.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    worker.kill()
                    worker.wait()
        app.close()


if __name__ == "__main__":
    raise SystemExit(main())
