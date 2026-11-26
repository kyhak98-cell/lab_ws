"""[L4 예제] M0609 로봇 불러오기와 관절 제어

실행: isaac_python L4_robot_joints.py
"""

from pathlib import Path

# ============================================================
# 1. 앱 시작 (Isaac 모듈보다 먼저)
# ============================================================
from isaacsim import SimulationApp

simulation_app = SimulationApp({"headless": False})

# ============================================================
# 2. Isaac 모듈 import (앱을 켠 뒤에)
# ============================================================
import numpy as np
import omni.kit.commands
from isaacsim.core.api import World
from isaacsim.core.prims import SingleArticulation
from isaacsim.core.utils.stage import add_reference_to_stage
from isaacsim.core.utils.types import ArticulationAction

ROBOT_USD = Path(__file__).resolve().parents[1] / "robot" / "m0609_rg2_d455.usd"  # isaacpjt/M0609/robot

world = World(stage_units_in_meters=1.0)
world.scene.add_default_ground_plane()
# 조명: 화면 위 Lighting 메뉴에서 "Default" 를 고른 것과 같다
omni.kit.commands.execute("SetLightingMenuModeCommand", lighting_mode="Default")

# (가) 로봇 USD 참조: 파일의 기본 prim(로봇)을 /World/m0609_rg2_d455 에 넣는다
add_reference_to_stage(usd_path=str(ROBOT_USD), prim_path="/World/m0609_rg2_d455")
robot = world.scene.add(SingleArticulation(prim_path="/World/m0609_rg2_d455", name="m0609"))
world.reset()  # reset 후에 관절 정보를 읽을 수 있다

# (나) 관절 정보
print("관절 개수:", robot.num_dof)
for index, name in enumerate(robot.dof_names):
    print(f"  {index:2d} {name}")
arm = [robot.get_dof_index(f"joint_{i}") for i in range(1, 7)]
finger = robot.get_dof_index("finger_joint")
print("arm (팔 관절 6개가 관절 배열의 몇 번째인지):", arm)
print("finger (그리퍼가 관절 배열의 몇 번째인지):", finger)

# (다) 순간이동: joint_1 45 deg, 그리퍼 열기
start = np.zeros(robot.num_dof)
start[arm] = np.radians([45, 0, 90, 0, 90, 0])  # 팔
start[finger] = 0.0                             # 그리퍼 열기 (0.0 rad)
print("순간이동 명령 start (관절 12개, rad):", np.round(start, 3).tolist())
robot.set_joint_positions(start)
q = robot.get_joint_positions()
print(f"순간이동 후 | joint_1 {np.degrees(q[arm[0]]):6.1f} deg | 그리퍼 {abs(q[finger]):.2f} rad")


# ============================================================
# 3. 메인 루프 (창이 열려 있는 동안 한 프레임씩 진행)
# ============================================================
MOVE_FRAME = 100
TOLERANCE = 0.02
WAIT_FRAMES = 1

# 목표 자세 설정
target = start.copy()
target[arm] = np.radians([-45, 0, 90, 0, 90, 0])
target[finger] = 0.9

# 제어할 관절
controlled_joints = arm + [finger]

# 초기 자세 유지
robot.apply_action(ArticulationAction(
    joint_positions=start[controlled_joints],
    joint_indices=np.array(controlled_joints)
))

frame = 0
wait_count = 0
moving_to_target = True
current_target = target

while simulation_app.is_running():
    world.step(render=True)
    frame += 1

    # 최초 이동 명령
    if frame == MOVE_FRAME:
        robot.apply_action(ArticulationAction(
            joint_positions=current_target[controlled_joints],
            joint_indices=np.array(controlled_joints)
        ))

    if frame >= MOVE_FRAME:
        q = robot.get_joint_positions()

        # 현재 위치와 목표 위치의 오차 계산
        error = np.abs(
            q[controlled_joints] - current_target[controlled_joints]
        )

        # 목표 자세 도착 확인
        if np.all(error < TOLERANCE):
            wait_count += 1

            if wait_count >= WAIT_FRAMES:

                # 도착 프레임 및 관절 각도 출력
                print(
                    f"{frame} 프레임 | "
                    f"joint_1 {np.degrees(q[arm[0]]):6.1f} deg, "
                    f"{np.degrees(current_target[arm[0]]):.0f} deg 도착"
                )

                # 이동 방향 전환
                moving_to_target = not moving_to_target
                current_target = target if moving_to_target else start

                robot.apply_action(ArticulationAction(
                    joint_positions=current_target[controlled_joints],
                    joint_indices=np.array(controlled_joints)
                ))

                wait_count = 0
        else:
            wait_count = 0

# ============================================================
# 4. 종료
# ============================================================
# simulation_app.close()