"""L9 심화 미션. 실행: isaac_python L9_follow_target.py"""

from pathlib import Path

from isaacsim import SimulationApp

simulation_app = SimulationApp({"headless": False})

import numpy as np
import omni.usd
from pxr import UsdLux
from isaacsim.core.api import World
from isaacsim.core.api.controllers import BaseController
from isaacsim.core.api.objects import VisualCuboid
from isaacsim.core.api.tasks import BaseTask
from isaacsim.core.utils.rotations import euler_angles_to_quat
from isaacsim.core.utils.stage import add_reference_to_stage
from isaacsim.core.utils.types import ArticulationAction
from isaacsim.core.utils.viewports import set_camera_view
from isaacsim.robot.manipulators.grippers import ParallelGripper
from isaacsim.robot.manipulators.manipulators import SingleManipulator
from isaacsim.robot_motion.motion_generation import LulaKinematicsSolver

M0609_DIR = Path(__file__).resolve().parents[1]
ROBOT_PRIM = "/World/m0609_rg2_d455"
TARGET_PRIM = "/World/Target"
TCP_FRAME = "gripper_center"
ARM_JOINTS = [f"joint_{index}" for index in range(1, 7)]
HOME = np.radians([0, 0, 90, 0, 90, 0])
DOWN = euler_angles_to_quat(np.radians([180, 0, 180]))
MAX_JOINT_STEP = np.radians(3.0)


class FollowTargetTask(BaseTask):
    def __init__(self, home_tcp):
        super().__init__(name="follow_target")
        self.home_tcp = home_tcp

    def set_up_scene(self, scene):
        super().set_up_scene(scene)
        scene.add_ground_plane(size=10.0, restitution=0.0)
        add_reference_to_stage(
            usd_path=str(M0609_DIR / "robot/m0609_rg2_d455.usd"),
            prim_path=ROBOT_PRIM,
        )
        gripper_body = f"{ROBOT_PRIM}/gripper_body"
        gripper = ParallelGripper(
            end_effector_prim_path=gripper_body,
            joint_prim_names=["finger_joint"],
            joint_opened_positions=np.array([0.0]),
            joint_closed_positions=np.array([1.0]),
            use_mimic_joints=True,
        )
        self.robot = scene.add(
            SingleManipulator(
                prim_path=ROBOT_PRIM,
                name="m0609",
                end_effector_prim_path=gripper_body,
                gripper=gripper,
            )
        )
        self.target = scene.add(
            VisualCuboid(
                prim_path=TARGET_PRIM,
                name="target",
                position=self.home_tcp,
                orientation=DOWN,
                size=0.04,
                color=np.array([1.0, 0.0, 0.0]),
            )
        )

    def post_reset(self):
        self.arm = [self.robot.get_dof_index(name) for name in ARM_JOINTS]
        self.robot.set_joint_positions(HOME, joint_indices=self.arm)
        self.robot.gripper.set_joint_positions(self.robot.gripper.joint_opened_positions)
        self.target.set_world_pose(position=self.home_tcp, orientation=DOWN)

    def get_observations(self):
        position, orientation = self.target.get_world_pose()
        return {
            "joints": self.robot.get_joint_positions()[self.arm],
            "position": position,
            "orientation": orientation,
        }


class FollowController(BaseController):
    def __init__(self, solver, arm):
        super().__init__(name="follow_controller")
        self.solver = solver
        self.arm = arm
        self.reset()

    def reset(self):
        self.command = HOME.copy()
        self.following = None

    def forward(self, joints, position, orientation):
        self.following = False
        # 현재 자세에서 먼저 풀고 팔이 뒤집히는 해는 홈 자세에서 다시 계산한다.
        for seed in (joints, HOME):
            candidate, success = self.solver.compute_inverse_kinematics(
                TCP_FRAME, position, orientation, warm_start=seed
            )
            if success and np.isfinite(candidate).all() and candidate[2] > 0 and candidate[4] > 0:
                delta = np.clip(candidate - self.command, -MAX_JOINT_STEP, MAX_JOINT_STEP)
                self.command += delta
                self.following = True
                break
        return ArticulationAction(
            joint_positions=self.command.copy(), joint_indices=self.arm
        )


def main():
    world = World(stage_units_in_meters=1.0, physics_dt=1 / 120, rendering_dt=1 / 60)
    solver = LulaKinematicsSolver(
        robot_description_path=str(M0609_DIR / "descriptor/m0609_robot_description.yaml"),
        urdf_path=str(M0609_DIR / "robot/m0609_rg2.urdf"),
    )
    if solver.get_joint_names() != ARM_JOINTS:
        raise RuntimeError("Lula의 관절 순서가 M0609 팔 관절 순서와 다릅니다.")

    home_tcp, _ = solver.compute_forward_kinematics(TCP_FRAME, HOME)
    task = FollowTargetTask(home_tcp)
    world.add_task(task)
    world.reset()
    controller = FollowController(solver, task.arm)

    stage = omni.usd.get_context().get_stage()
    light = UsdLux.DomeLight.Define(stage, "/World/WorkLight")
    light.CreateIntensityAttr(1000.0)
    set_camera_view(
        eye=np.array([1.25, 1.25, 1.05]),
        target=np.array([0.30, 0.0, 0.30]),
    )
    omni.usd.get_context().get_selection().set_selected_prim_paths([TARGET_PRIM], False)
    print("빨간 타겟을 선택한 뒤 W(이동), E(회전)로 조작하세요.")

    reset_needed = False
    while simulation_app.is_running():
        world.step(render=True)
        if world.is_stopped():
            reset_needed = True
        if not world.is_playing():
            continue
        if reset_needed:
            world.reset()
            controller.reset()
            reset_needed = False

        previous = controller.following
        action = controller.forward(**task.get_observations())
        task.robot.apply_action(action)
        if controller.following != previous:
            print("따라감" if controller.following else "기다림 | 사용할 수 있는 IK 해 없음")


if __name__ == "__main__":
    try:
        main()
    finally:
        simulation_app.close()
