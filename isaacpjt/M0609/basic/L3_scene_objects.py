# ============================================================
# 1. 앱 시작
# ============================================================
from isaacsim import SimulationApp

simulation_app = SimulationApp({"headless": False})

# ============================================================
# 2. Isaac 모듈 import
# ============================================================
import numpy as np
import omni.kit.commands

from isaacsim.core.api import World
from isaacsim.core.api.objects import DynamicCone, VisualCone
from isaacsim.core.utils.rotations import (
    euler_angles_to_quat,
    quat_to_euler_angles,
)

world = World(stage_units_in_meters=1.0)
world.scene.add_default_ground_plane()

# 조명 설정
omni.kit.commands.execute(
    "SetLightingMenuModeCommand",
    lighting_mode="Default",
)

# ============================================================
# 연습문제 1. 원뿔 두 개 추가
# ============================================================
# 빨간색 원뿔 (중력 및 충돌 적용)
red = world.scene.add(
    DynamicCone(
        prim_path="/World/Red",
        name="red",
        position=np.array([0.4, 0.0, 0.5]),
        orientation=euler_angles_to_quat(
            np.array([60, 0, 0]),
            degrees=True,
        ),
        radius=0.05,
        height=0.15,
        color=np.array([1.0, 0.0, 0.0]),
    )
)

# 노란색 원뿔 (중력 및 충돌 미적용)
yellow = world.scene.add(
    VisualCone(
        prim_path="/World/Yellow",
        name="yellow",
        position=np.array([0.4, 0.0, 0.8]),
        radius=0.05,
        height=0.15,
        color=np.array([1.0, 1.0, 0.0]),
    )
)

world.reset()

# ============================================================
# 3. 메인 루프
# ============================================================
frame = 0

while simulation_app.is_running():
    world.step(render=True)
    frame += 1

    # 이름으로 빨간색 원뿔 조회
    red = world.scene.get_object("red")

    # 빨간색 원뿔의 현재 위치와 자세 가져오기
    red_position, red_orientation = red.get_world_pose()

    # ========================================================
    # 연습문제 2. 위치 및 자세 복사
    # ========================================================
    yellow.set_world_pose(
        position=red_position + np.array([0.0, 0.0, 0.3]),
        orientation=red_orientation,
    )

    # ========================================================
    # 연습문제 3. 60프레임마다 위치 및 각도 출력
    # ========================================================
    if frame % 60 == 0:
        red_angles = quat_to_euler_angles(
            red_orientation,
            degrees=True,
        )

        print(
            f"{frame} 프레임 | "
            f"red 위치: {np.round(red_position, 3)} | "
            f"red 각도(deg): {np.round(red_angles, 1)}"
        )

# ============================================================
# 4. 종료
# ============================================================
simulation_app.close()