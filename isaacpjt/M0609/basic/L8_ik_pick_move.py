from pathlib import Path

from isaacsim import SimulationApp

simulation_app = SimulationApp({"headless": False})

import numpy as np
import omni.kit.commands
from isaacsim.core.api import World
from isaacsim.core.api.objects import VisualCuboid
from isaacsim.core.prims import SingleArticulation
from isaacsim.core.utils.rotations import euler_angles_to_quat
from isaacsim.core.utils.stage import add_reference_to_stage
from isaacsim.core.utils.types import ArticulationAction
from isaacsim.robot_motion.motion_generation import LulaKinematicsSolver


M0609_DIR = Path(__file__).resolve().parents[1]
ROBOT_USD = M0609_DIR / "robot/m0609_rg2_d455.usd"
URDF_PATH = M0609_DIR / "robot/m0609_rg2.urdf"
DESCRIPTION_PATH = M0609_DIR / "descriptor/m0609_robot_description.yaml"

ROBOT_PRIM = "/World/m0609_rg2_d455"
ARM_JOINTS = [f"joint_{i}" for i in range(1, 7)]
HOME_DEG = [0, 0, 90, 0, 90, 0]
TCP_FRAME = "gripper_center"

# 첫 번째 실행은 1, 두 번째 실행은 2로 설정합니다.
TARGET_NUMBER = 2
TARGETS = {
    1: [0.45, 0.00, 0.45],
    2: [1.00, 0.00, 0.45],
}
TARGET_POS = np.array(TARGETS[TARGET_NUMBER])
TARGET_ORIENT = euler_angles_to_quat(np.radians([180, 0, 0]))

MOVE_FRAME = 60
CHECK_FRAME = 240


def main():
    world = World(stage_units_in_meters=1.0)
    world.scene.add_default_ground_plane()
    omni.kit.commands.execute(
        "SetLightingMenuModeCommand", lighting_mode="Default"
    )

    add_reference_to_stage(usd_path=str(ROBOT_USD), prim_path=ROBOT_PRIM)
    robot = world.scene.add(
        SingleArticulation(prim_path=ROBOT_PRIM, name="m0609")
    )
    world.scene.add(
        VisualCuboid(
            prim_path="/World/Marker",
            name="marker",
            position=TARGET_POS,
            orientation=TARGET_ORIENT,
            size=0.03,
            color=np.array([1.0, 0.0, 0.0]),
        )
    )
    world.reset()

    arm_indices = [robot.get_dof_index(name) for name in ARM_JOINTS]
    home_rad = np.radians(HOME_DEG)
    home = np.zeros(robot.num_dof)
    home[arm_indices] = home_rad
    robot.set_joint_positions(home)

    solver = LulaKinematicsSolver(
        robot_description_path=str(DESCRIPTION_PATH),
        urdf_path=str(URDF_PATH),
    )
    joints, success = solver.compute_inverse_kinematics(
        TCP_FRAME,
        TARGET_POS,
        TARGET_ORIENT,
        warm_start=home_rad,
    )

    print(f"목표 {TARGET_NUMBER} | XYZ {TARGET_POS.round(3)} m | IK 성공 {success}")
    if success:
        print(f"목표 관절 각도 | {np.degrees(joints).round(1)} deg")
    else:
        print("IK 해를 찾지 못했습니다. 홈 자세를 유지합니다.")

    frame = 0
    while simulation_app.is_running():
        world.step(render=True)
        if not world.is_playing():
            continue

        frame += 1
        if frame == MOVE_FRAME and success:
            robot.apply_action(
                ArticulationAction(joint_positions=joints, joint_indices=arm_indices)
            )
            print(f"{frame} 프레임 | 이동 시작")

        if frame == CHECK_FRAME:
            current_joints = robot.get_joint_positions()[arm_indices]
            tcp_pos, _ = solver.compute_forward_kinematics(TCP_FRAME, current_joints)
            error_m = np.linalg.norm(tcp_pos - TARGET_POS)
            print(f"실제 관절 각도 | {np.degrees(current_joints).round(1)} deg")
            print(f"실제 TCP | XYZ {tcp_pos.round(3)} m | 위치 오차 {error_m:.4f} m")


try:
    main()
finally:
    simulation_app.close()