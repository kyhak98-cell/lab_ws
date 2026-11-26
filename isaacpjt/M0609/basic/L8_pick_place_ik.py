"""L8 연습 문제: IK로 큐브를 집어 옮긴다.

실행: isaac_python L8_pick_place_ik.py
"""

import argparse
from pathlib import Path

from isaacsim import SimulationApp

parser = argparse.ArgumentParser()
parser.add_argument("--headless", action="store_true")
args = parser.parse_args()
simulation_app = SimulationApp({"headless": args.headless})

import numpy as np
import omni.usd
from pxr import UsdLux
from isaacsim.core.api import World
from isaacsim.core.api.controllers import BaseController
from isaacsim.core.api.objects import DynamicCuboid
from isaacsim.core.api.tasks import BaseTask
from isaacsim.core.utils.rotations import euler_angles_to_quat
from isaacsim.core.utils.stage import add_reference_to_stage
from isaacsim.core.utils.types import ArticulationAction
from isaacsim.robot.manipulators.grippers import ParallelGripper
from isaacsim.robot.manipulators.manipulators import SingleManipulator
from isaacsim.robot_motion.motion_generation import LulaKinematicsSolver

M0609_DIR = Path(__file__).resolve().parents[1]
ROBOT_USD = M0609_DIR / "robot/m0609_rg2_d455.usd"
URDF_PATH = M0609_DIR / "robot/m0609_rg2.urdf"
DESCRIPTION_PATH = M0609_DIR / "descriptor/m0609_robot_description.yaml"

ARM_JOINTS = [f"joint_{i}" for i in range(1, 7)]
HOME_DEG = [0, 0, 90, 0, 90, 0]
TCP_FRAME = "gripper_center"
PICK_XY = (0.45, 0.20)
PLACE_XY = (0.45, -0.25)
CUBE_SIZE = 0.0515
CUBE_POSITION = np.array([*PICK_XY, CUBE_SIZE / 2])
ABOVE_Z = 0.200
GRASP_Z = 0.041
TOLERANCE_RAD = np.deg2rad(1.0)
GRIPPER_FRAMES = 60
ARM_TIMEOUT_FRAMES = 360


class PickEnvTask(BaseTask):
    """장면(바닥 + M0609 + RG2 그리퍼 + 큐브)을 만들고, 시작 자세를 맞추고, 관측값을 돌려준다"""

    def set_up_scene(self, scene):
        super().set_up_scene(scene)
        scene.add_ground_plane(size=10.0, restitution=0.0)

        add_reference_to_stage(
            usd_path=str(ROBOT_USD),
            prim_path="/World/m0609_rg2_d455",
        )

        gripper = ParallelGripper(
            end_effector_prim_path="/World/m0609_rg2_d455/gripper_body",
            joint_prim_names=["finger_joint"],
            joint_opened_positions=np.array([0.0]),
            joint_closed_positions=np.array([1.0]),
            use_mimic_joints=True,
        )

        self._robot = scene.add(
            SingleManipulator(
                prim_path="/World/m0609_rg2_d455",
                name="m0609",
                end_effector_prim_path="/World/m0609_rg2_d455/gripper_body",
                gripper=gripper,
            )
        )

        self._cube = scene.add(
            DynamicCuboid(
                prim_path="/World/Cube",
                name="cube",
                position=CUBE_POSITION,
                scale=np.array([CUBE_SIZE] * 3),
                size=1.0,
                color=np.array([0, 0, 1.0]),
            )
        )

        self._task_objects[self._robot.name] = self._robot
        self._task_objects[self._cube.name] = self._cube

    def post_reset(self):
        home = np.zeros(self._robot.num_dof)
        for name, angle in zip(ARM_JOINTS, np.radians(HOME_DEG)):
            home[self._robot.get_dof_index(name)] = angle
        self._robot.set_joint_positions(home)

        self._robot.gripper.set_joint_positions(
            self._robot.gripper.joint_opened_positions,
        )

    def get_observations(self):
        return {
            self._robot.name: {
                "joint_positions": self._robot.get_joint_positions(),
            },
            self._cube.name: {
                "position": self._cube.get_world_pose()[0],
            },
        }

    def get_params(self):
        return {
            "robot_name": {"value": self._robot.name},
            "cube_name": {"value": self._cube.name},
        }

def build_steps(solver):
    # 그리퍼를 아래로 향하게 하고 L7의 홈 자세에 가까운 손목 방향을 쓴다.
    orientation = euler_angles_to_quat(np.radians([180, 0, 180]))
    seed = np.radians(HOME_DEG)
    poses = []
    for label, xy, z in (
        ("큐브 위", PICK_XY, ABOVE_Z),
        ("집기", PICK_XY, GRASP_Z),
        ("놓을 위치 위", PLACE_XY, ABOVE_Z),
        ("내려놓기", PLACE_XY, GRASP_Z),
    ):
        target = np.array([*xy, z])
        joints, success = solver.compute_inverse_kinematics(
            TCP_FRAME, target, orientation, warm_start=seed
        )
        if not success:
            raise RuntimeError(f"IK 실패 | {label} | 목표 XYZ {target}")
        print(f"IK | {label} | 목표 XYZ {target} m | 관절 {np.degrees(joints).round(1)} deg")
        poses.append(joints)
        seed = joints

    pick_above, pick_down, place_above, place_down = poses
    return [
        ("큐브 위로", "arm", pick_above),
        ("내려가기", "arm", pick_down),
        ("그리퍼 닫기", "gripper", "close"),
        ("들어 올리기", "arm", pick_above),
        ("옆으로 옮기기", "arm", place_above),
        ("내려놓기", "arm", place_down),
        ("그리퍼 열기", "gripper", "open"),
        ("올라가기", "arm", place_above),
    ]


class StepController(BaseController):
    def __init__(self, gripper, arm_indices, steps):
        super().__init__("step_controller")
        self.gripper = gripper
        self.arm_indices = arm_indices
        self.steps = steps
        self.reset()

    def reset(self):
        self.step = 0
        self.step_frames = 0

    def is_done(self):
        return self.step >= len(self.steps)

    def forward(self, current_arm):
        name, kind, value = self.steps[self.step]
        self.step_frames += 1
        if kind == "arm":
            action = ArticulationAction(
                joint_positions=value, joint_indices=self.arm_indices
            )
            finished = np.max(np.abs(current_arm - value)) < TOLERANCE_RAD
            if self.step_frames >= ARM_TIMEOUT_FRAMES and not finished:
                raise RuntimeError(f"관절 도달 시간 초과 | {name}")
        else:
            action = self.gripper.forward(action=value)
            finished = self.step_frames >= GRIPPER_FRAMES

        if finished:
            self.step += 1
            self.step_frames = 0
        return action


def main():
    world = World(stage_units_in_meters=1.0, physics_dt=1 / 120, rendering_dt=1 / 60)
    task = PickEnvTask(name="pick_env")
    world.add_task(task)
    world.reset()
    if not args.headless:
        from isaacsim.core.utils.viewports import set_camera_view

        stage = omni.usd.get_context().get_stage()
        light = UsdLux.DomeLight.Define(stage, "/World/WorkLight")
        light.CreateIntensityAttr(1000.0)
        set_camera_view(
            eye=np.array([1.25, 1.25, 1.05]),
            target=np.array([0.30, 0.0, 0.30]),
            camera_prim_path="/OmniverseKit_Persp",
        )

    solver = LulaKinematicsSolver(
        robot_description_path=str(DESCRIPTION_PATH), urdf_path=str(URDF_PATH)
    )
    if solver.get_joint_names() != ARM_JOINTS:
        raise RuntimeError(f"예상과 다른 Lula 관절 순서: {solver.get_joint_names()}")
    steps = build_steps(solver)

    params = task.get_params()
    robot_name = params["robot_name"]["value"]
    cube_name = params["cube_name"]["value"]
    robot = world.scene.get_object(robot_name)
    arm = [robot.get_dof_index(name) for name in ARM_JOINTS]
    finger = robot.get_dof_index("finger_joint")
    controller = StepController(robot.gripper, arm, steps)

    reset_needed = False
    failed = False
    while simulation_app.is_running():
        world.step(render=not args.headless)
        if world.is_stopped():
            reset_needed = True
        if not world.is_playing():
            continue
        if reset_needed:
            world.reset()
            controller.reset()
            reset_needed = failed = False
        if controller.is_done() or failed:
            continue

        observations = world.get_observations()
        joints = observations[robot_name]["joint_positions"]
        cube = observations[cube_name]["position"]
        step = controller.step
        try:
            robot.apply_action(controller.forward(joints[arm]))
        except RuntimeError as exc:
            if args.headless:
                raise
            print(f"실패 | {exc} | Stop → Play로 재시도")
            failed = True
            world.pause()
            continue

        if step == controller.step:
            continue
        tcp, _ = solver.compute_forward_kinematics(TCP_FRAME, joints[arm])
        print(
            f"{world.current_time:.2f} s | {steps[step][0]} 끝 | "
            f"TCP {tcp.round(3)} m | 그리퍼 {joints[finger]:.2f} rad | "
            f"큐브 {cube.round(3)} m"
        )
        if step == 3 and cube[2] < CUBE_SIZE / 2 + 0.08:
            message = "파지 실패 | 큐브가 충분히 올라오지 않았습니다."
            if args.headless:
                raise RuntimeError(message)
            print(message)
            failed = True
            world.pause()
        if controller.is_done():
            xy_error = np.linalg.norm(cube[:2] - PLACE_XY)
            z_error = abs(cube[2] - CUBE_SIZE / 2)
            placed = xy_error <= 0.05 and z_error <= 0.02
            print(f"적재 {'성공' if placed else '실패'} | XY 오차 {xy_error:.3f} m")
            if args.headless:
                return 0 if placed else 1
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    finally:
        simulation_app.close()
