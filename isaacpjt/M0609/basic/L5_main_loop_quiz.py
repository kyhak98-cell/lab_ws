"""[L5 연습] Stop -> Play 해도 처음부터 다시

실행: isaac_python L5_main_loop_quiz.py
      창에서 Play 중에 Stop -> 다시 Play를 눌러 보라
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

# 로봇 USD 파일 경로
ROBOT_USD = Path(__file__).resolve().parents[1] / "robot" / "m0609_rg2_d455.usd"

# 로봇의 초기 관절 각도
HOME_DEG = [0, 0, 90, 0, 90, 0]

# 목표 각도 도착 판단 허용 오차
TOLERANCE_DEG = 1.0

# 시뮬레이션 환경 생성
world = World(stage_units_in_meters=1.0)

# 기본 바닥 생성
world.scene.add_default_ground_plane()

# 기본 조명 설정
omni.kit.commands.execute(
    "SetLightingMenuModeCommand",
    lighting_mode="Default"
)

# USD 파일에서 로봇 불러오기
add_reference_to_stage(
    usd_path=str(ROBOT_USD),
    prim_path="/World/m0609_rg2_d455"
)

# 로봇을 Articulation 객체로 등록
robot = world.scene.add(
    SingleArticulation(
        prim_path="/World/m0609_rg2_d455",
        name="m0609"
    )
)

# 시뮬레이션 초기화
world.reset()

# 로봇의 1~6번 관절 인덱스 가져오기
arm = [robot.get_dof_index(f"joint_{i}") for i in range(1, 7)]

# 그리퍼 관절 인덱스 가져오기
finger = robot.get_dof_index("finger_joint")

# 홈 자세 생성
home = np.zeros(robot.num_dof)

# 관절 각도를 Degree에서 Radian으로 변환
home[arm] = np.radians(HOME_DEG)

# world.reset() 호출 시 돌아갈 기본 자세 등록
robot.set_joints_default_state(positions=home)

# 로봇을 현재 홈 자세로 이동
robot.set_joint_positions(home)


def send_goal(goal_deg):
    """joint_1을 목표 각도로 이동시키고 그리퍼를 제어한다."""

    # 홈 자세 배열 복사
    target = home.copy()

    # joint_1의 목표 각도 설정
    target[arm[0]] = np.radians(goal_deg)

    # -45도 방향이면 그리퍼 닫기
    # +45도 방향이면 그리퍼 열기
    target[finger] = 0.9 if goal_deg < 0 else 0.0

    # 로봇 모터에 목표 관절 위치 전달
    robot.apply_action(
        ArticulationAction(joint_positions=target)
    )


# 최초 목표 각도 설정
goal_deg = -45.0

# 최초 이동 명령 전달
send_goal(goal_deg)

# ============================================================
# 3. 메인 루프 (창이 열려 있는 동안 한 프레임씩 진행)
# ============================================================

# TODO 1: 초기화 필요 여부를 저장하는 변수
reset_needed = False

while simulation_app.is_running():

    # 시뮬레이션을 한 프레임 진행하고 화면 렌더링
    world.step(render=True)

    # TODO 2: Stop 버튼을 누르면 초기화 예약
    if world.is_stopped():
        reset_needed = True

    # 시뮬레이션이 Play 상태일 때만 실행
    if world.is_playing():

        # TODO 3: Stop 이후 다시 Play를 누르면 초기화
        if reset_needed:

            # 시뮬레이션 및 로봇의 물리 상태 초기화
            world.reset()

            # 목표 각도를 최초 상태로 초기화
            goal_deg = -45.0

            # 최초 이동 명령을 다시 전달
            send_goal(goal_deg)

            # 반복 초기화를 방지하기 위해 False로 변경
            reset_needed = False

            # 초기화 완료 메시지 출력
            print("reset 완료: 홈 자세에서 처음부터 다시 시작")

        # joint_1의 현재 관절 각도를 Degree로 변환
        joint_1_deg = np.degrees(
            robot.get_joint_positions()[arm[0]]
        )

        # 현재 각도와 목표 각도의 차이가 허용 오차 미만인지 확인
        if abs(joint_1_deg - goal_deg) < TOLERANCE_DEG:

            # 목표 각도에 도착했을 때 현재 상태 출력
            print(
                f"시각 {world.current_time:5.2f} s | "
                f"joint_1 {joint_1_deg:6.1f} deg, "
                f"{goal_deg:.0f} deg 도착"
            )

            # 목표 각도를 반대 방향으로 변경
            # -45 -> 45, 45 -> -45
            goal_deg = -goal_deg

            # 변경된 목표 각도를 로봇에 전달
            send_goal(goal_deg)

# ============================================================
# 4. 종료
# ============================================================

# Isaac Sim 애플리케이션 종료
simulation_app.close()