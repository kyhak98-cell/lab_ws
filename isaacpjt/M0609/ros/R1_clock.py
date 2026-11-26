"""[R1 심화 예제] 시뮬레이션 시간과 시스템 시간 비교

실행: isaac_python R1_clock.py

토픽 확인:
    ros2 topic echo /clock
    ros2 topic echo /system_clock
"""

from pathlib import Path
import time  # [추가] 실제 시간 및 경과 시간 계산

# ============================================================
# 1. Isaac Sim 앱 시작
# ============================================================
from isaacsim import SimulationApp

simulation_app = SimulationApp({"headless": False})

# ============================================================
# 2. Isaac 모듈 import
# ============================================================
import omni.graph.core as og
from isaacsim.core.api import World
from isaacsim.core.utils.extensions import enable_extension
from isaacsim.core.utils.stage import open_stage

SCENE_USD = (
    Path(__file__).resolve().parents[1]
    / "scenes"
    / "pick_place_cube.usd"
)

GRAPH_PATH = "/World/Graph/ROS_Clock"

# ============================================================
# 3. ROS2 Bridge 확장 활성화
# ============================================================
enable_extension("isaacsim.ros2.bridge")

# [추가] 시간 조회용 OmniGraph 노드 확장 활성화
enable_extension("isaacsim.core.nodes")

simulation_app.update()

# ============================================================
# 4. 작업 씬 불러오기
# ============================================================
open_stage(str(SCENE_USD))

world = World(stage_units_in_meters=1.0)

# ============================================================
# 5. Clock Action Graph 생성
# ============================================================
og.Controller.edit(
    {
        "graph_path": GRAPH_PATH,
        "evaluator_name": "execution"
    },
    {
        # ----------------------------------------------------
        # 노드 생성
        # ----------------------------------------------------
        og.Controller.Keys.CREATE_NODES: [

            # Play 중 매 프레임 실행 신호
            (
                "OnPlaybackTick",
                "omni.graph.action.OnPlaybackTick"
            ),

            # ROS2 통신 설정
            (
                "Context",
                "isaacsim.ros2.bridge.ROS2Context"
            ),

            # 시뮬레이션 시간 읽기
            (
                "ReadSimTime",
                "isaacsim.core.nodes.IsaacReadSimulationTime"
            ),

            # 시뮬레이션 시간 발행
            (
                "PublishClock",
                "isaacsim.ros2.bridge.ROS2PublishClock"
            ),

            # [추가] 실제 시스템 시간 읽기
            (
                "ReadSystemTime",
                "isaacsim.core.nodes.IsaacReadSystemTime"
            ),

            # [추가] 실제 시스템 시간 발행
            (
                "PublishSystemClock",
                "isaacsim.ros2.bridge.ROS2PublishClock"
            ),
        ],

        # ----------------------------------------------------
        # 노드 연결
        # ----------------------------------------------------
        og.Controller.Keys.CONNECT: [

            # 기존 시뮬레이션 Clock 연결
            (
                "OnPlaybackTick.outputs:tick",
                "PublishClock.inputs:execIn"
            ),
            (
                "Context.outputs:context",
                "PublishClock.inputs:context"
            ),
            (
                "ReadSimTime.outputs:simulationTime",
                "PublishClock.inputs:timeStamp"
            ),

            # [추가] 시스템 Clock 실행 신호 연결
            (
                "OnPlaybackTick.outputs:tick",
                "PublishSystemClock.inputs:execIn"
            ),

            # [추가] 시스템 Clock ROS2 Context 연결
            (
                "Context.outputs:context",
                "PublishSystemClock.inputs:context"
            ),

            # [추가] 실제 시스템 시간을 Publisher에 연결
            (
                "ReadSystemTime.outputs:systemTime",
                "PublishSystemClock.inputs:timeStamp"
            ),
        ],

        # ----------------------------------------------------
        # 토픽 이름 설정
        # ----------------------------------------------------
        og.Controller.Keys.SET_VALUES: [

            # 기존 시뮬레이션 시간 토픽
            (
                "PublishClock.inputs:topicName",
                "/clock"
            ),

            # [추가] 실제 시스템 시간 토픽
            (
                "PublishSystemClock.inputs:topicName",
                "/system_clock"
            ),
        ],
    },
)

print("Clock Graph 생성:", GRAPH_PATH)
print("Simulation Clock Topic: /clock")
print("System Clock Topic: /system_clock")

# ============================================================
# 6. 초기화 및 Pause
# ============================================================
world.reset()
world.pause()

print("Play 버튼을 누르면 두 Clock이 발행됩니다.")

# ============================================================
# 7. 시간 비교 변수 설정
# ============================================================
frame = 0

# [추가] 최초 시간 저장 변수
start_sim_time = None
start_system_time = None

# ============================================================
# 8. 메인 루프
# ============================================================
try:
    while simulation_app.is_running():

        world.step(render=True)

        # Play 상태가 아니면 아래 코드 실행하지 않음
        if not world.is_playing():
            continue

        frame += 1

        # [추가] 현재 시뮬레이션 시간
        sim_time = float(
            og.Controller.get(
                og.Controller.attribute(
                    GRAPH_PATH
                    + "/ReadSimTime.outputs:simulationTime"
                )
            )
        )

        # [추가] 실제 시스템 시간 (Unix Timestamp)
        system_time = time.time()

        # [추가] 첫 실행 시 기준 시간 저장
        if start_sim_time is None:
            start_sim_time = sim_time
            start_system_time = system_time

        # [추가] 두 시계의 경과 시간 계산
        sim_elapsed = sim_time - start_sim_time

        system_elapsed = (
            system_time - start_system_time
        )

        # [추가] 두 경과 시간의 차이
        time_diff = sim_elapsed - system_elapsed

        # [추가] Real Time Factor 계산
        rtf = (
            sim_elapsed / system_elapsed
            if system_elapsed > 0
            else 0.0
        )

        # [수정] 60프레임마다 시간 비교 결과 출력
        if frame % 60 == 0:

            print("=" * 55)

            print(f"Frame            : {frame}")
            print(f"Simulation sec   : {int(sim_time)}")
            print(f"System sec       : {int(system_time)}")

            print(f"Simulation elapsed : {sim_elapsed:.3f} s")
            print(f"System elapsed     : {system_elapsed:.3f} s")

            print(f"Time Difference    : {time_diff:.3f} s")
            print(f"RTF                : {rtf:.3f}")

            print("=" * 55)

# ============================================================
# 9. 종료
# ============================================================
finally:
    simulation_app.close()