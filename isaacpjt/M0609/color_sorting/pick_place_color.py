"""[색상 분류 미션 - PC A] Pick & Place FSM + ROS 색상 감지

6단계: 5단계 + Pick & Place FSM
       큐브 위 -> 큐브 높이로 내려가 관찰 -> /color_id 확정 대기 -> 집기 -> 들기
       -> 같은 색 마커로 이동 -> 놓기 -> 빠지기 -> 결과 확인
       (Stop -> Play 하면 큐브 색을 다시 랜덤으로 정하고 처음부터)

실행 (새 터미널, ros_set 하지 말 것):
    isaac_ros
    isaac_python isaacpjt/M0609/color_sorting/pick_place_color.py
"""

import random
from pathlib import Path

# ============================================================
# 1. 앱 시작 (Isaac 모듈보다 먼저)
# ============================================================
from isaacsim import SimulationApp

simulation_app = SimulationApp({"headless": False})

# ============================================================
# 2. ROS2 bridge 켜기 (앱을 켠 직후, 다른 Isaac 모듈 import 보다 먼저)
# ============================================================
from isaacsim.core.utils.extensions import enable_extension

enable_extension("isaacsim.ros2.bridge")  # ROS2 bridge 확장 켜기
enable_extension("isaacsim.core.nodes")  # R1의 시뮬레이션 시간 노드
simulation_app.update()                   # 확장이 실제로 로드되도록 한 프레임 돌린다

# ============================================================
# 3. Isaac 모듈 import (bridge 를 켠 뒤에)
# ============================================================
import numpy as np
import omni.graph.core as og
import omni.kit.commands
import omni.usd
from isaacsim.core.api import World
from isaacsim.core.api.objects import DynamicCuboid, VisualCuboid
from isaacsim.core.utils.stage import is_stage_loading, open_stage
from isaacsim.core.utils.types import ArticulationAction
from isaacsim.robot.manipulators.grippers import ParallelGripper
from isaacsim.robot.manipulators.manipulators import SingleManipulator

# ROS2 (Isaac 안에 들어 있는 rclpy. ROS2 bridge 를 켠 뒤에만 import 가능)
import rclpy
from pxr import Usd
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import Int32

# ------------------------------------------------------------
# 경로와 이름
# ------------------------------------------------------------
M0609_DIR = Path(__file__).resolve().parents[1]                  # .../isaacpjt/M0609
SCENE_USD = M0609_DIR / "scenes" / "pick_place_cube_ros.usd"     # Clock Graph + Camera Graph 가 들어 있는 씬
ROBOT_PRIM = "/World/m0609_rg2_d455"                             # 씬 안의 로봇 prim 경로

# ------------------------------------------------------------
# 큐브와 마커
# ------------------------------------------------------------
CUBE_SIZE = 0.0515            # 큐브 한 변 (m). 그리퍼 닫힘 0.75 rad 는 이 크기 기준
PICK_RADIUS = 0.45            # 로봇 중심에서 큐브까지 거리 (m). L7 의 PICK 자세가 닿는 거리
COLORS = {                    # 색 이름: (RGB, color_id)
    "blue": (np.array([0.0, 0.0, 1.0]), 1),
    "green": (np.array([0.0, 1.0, 0.0]), 2),
}
# Pick 위치: 로봇 정면 가운데 (두 마커 사이). L7 에서 집기에 성공한 위치
PICK_POSITION = np.array([PICK_RADIUS, 0.0, CUBE_SIZE / 2])   # [0.45, 0, 0.02575]
# 마커 각도: PICK 자세에서 joint_1 만 이만큼 돌리면 마커 위 (deg)
MARKER_ANGLES_DEG = {
    "blue": -45.0,
    "green": 45.0,
}
MARKER_SIZE = np.array([0.08, 0.08, 0.002])   # 마커 판 크기 [x, y, 두께] (m)

# ------------------------------------------------------------
# ROS2: PC B 가 보내는 색 결과
# ------------------------------------------------------------
COLOR_TOPIC = "/color_id"      # std_msgs/msg/Int32. 1 = 파랑, 2 = 초록
CONFIRM_COUNT = 3              # 같은 값이 연속 이만큼 와야 "확정" (한 번 튄 값 무시)
ID_TO_COLOR = {cid: name for name, (_, cid) in COLORS.items()}   # {1: "blue", 2: "green"}

# ------------------------------------------------------------
# 로봇 자세와 FSM 설정 (자세는 L7 에서 검증한 값, deg)
# ------------------------------------------------------------
ARM_JOINTS = ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"]
ABOVE_DEG = [0, 12, 83, 0, 85, 0]    # 큐브 위: 그리퍼가 아래를 보고, 그리퍼 끝이 바닥에서 약 0.2 m
PICK_DEG = [0, 18, 101, 0, 61, 0]    # 집는 자세: 그리퍼 끝이 큐브 높이 (관찰 자세로도 씀: 카메라에 큐브만 보이고 마커는 안 보임)
TOLERANCE_DEG = 1.0                  # 팔 관절 6개가 모두 목표와 이만큼 안으로 들어오면 "도착"
GRIPPER_FRAMES = 60                  # 그리퍼 닫기/열기는 이만큼 기다린다 (60 프레임 = 1 초)
OBSERVE_SETTLE_FRAMES = 30           # 관찰 자세 도착 후 이만큼 기다렸다가 색을 받기 시작 (움직이던 때 영상 버리기, 0.5 초)
WAIT_LOG_SEC = 3.0                   # 색을 기다리는 동안 이 간격(초)으로 "기다리는 중" 출력
PLACE_TOLERANCE = 0.03               # 큐브가 마커 중심에서 이 거리(m) 안이면 Place 성공


def polar_to_xy(radius, angle_deg):
    """로봇 중심 기준 (거리, 각도) -> 바닥 위 (x, y)"""
    angle = np.radians(angle_deg)
    return radius * np.cos(angle), radius * np.sin(angle)


def spawn_random_cube(cube):
    """큐브 색을 파랑/초록 중 랜덤으로 정하고 가운데 pick 위치에 놓는다. 고른 색 이름을 돌려준다"""
    color = random.choice(list(COLORS))                      # "blue" 또는 "green"
    rgb, _ = COLORS[color]
    cube.get_applied_visual_material().set_color(rgb)        # 큐브 재질 색 바꾸기
    cube.set_world_pose(position=PICK_POSITION, orientation=np.array([1.0, 0.0, 0.0, 0.0]))  # 가운데, 회전 없음
    cube.set_linear_velocity(np.zeros(3))                    # 움직이던 속도 없애기
    cube.set_angular_velocity(np.zeros(3))
    return color


# ------------------------------------------------------------
# ROS2 노드: /color_id 를 받아 두기만 한다 (판단은 메인 루프가)
# ------------------------------------------------------------
class ColorListener(Node):
    """/color_id 를 구독해서 '같은 값이 연속 몇 번 왔는지' 를 기억한다"""

    def __init__(self):
        super().__init__("isaac_color_listener")      # 노드 이름 (ros2 node list 에 보임)
        # BEST_EFFORT: PC B 가 reliable 로 보내든 best_effort 로 보내든 둘 다 받을 수 있다
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Int32, COLOR_TOPIC, self._callback, qos)
        self.clear()

    # 언제: 새 판을 시작할 때 (이전 판의 늦은 메시지를 버린다)
    def clear(self):
        self.last_id = None   # 마지막으로 받은 값
        self.count = 0        # 그 값이 연속으로 온 횟수

    # 언제: /color_id 메시지가 올 때마다 (rclpy.spin_once 안에서 불린다)
    def _callback(self, msg):
        if msg.data != self.last_id:
            print(f"[수신] /color_id = {msg.data}")
        if msg.data not in ID_TO_COLOR:               # 1, 2 가 아니면 무시 (0 = 모름 등)
            return
        if msg.data == self.last_id:
            self.count += 1
        else:
            self.last_id = msg.data
            self.count = 1

    # 확정된 color_id (1 또는 2). 아직이면 None
    def confirmed_id(self):
        if self.last_id is not None and self.count >= CONFIRM_COUNT:
            return self.last_id
        return None


# ------------------------------------------------------------
# Pick & Place 상태 머신 (FSM)
#   상태마다 "할 일(명령)" 과 "다음 상태로 넘어갈 조건" 이 있다
# ------------------------------------------------------------
def with_joint1(pose_deg, joint1_deg):
    """자세(deg 6개)에서 joint_1 만 바꾼 새 자세"""
    return [joint1_deg] + list(pose_deg[1:])


class PickPlaceFSM:
    """APPROACH -> DESCEND -> SETTLE -> WAIT_COLOR -> GRASP -> LIFT -> MOVE_TO_MARKER
       -> PLACE_DOWN -> RELEASE -> RETREAT -> CHECK -> DONE"""

    def __init__(self, gripper, arm_indices, listener):
        self._gripper = gripper          # 그리퍼 객체 (forward("open"/"close") 로 명령을 만든다)
        self._arm_indices = arm_indices  # 팔 관절 6개가 관절 배열(12개)의 몇 번째인지
        self._listener = listener        # ColorListener (/color_id)
        self.reset()

    # 언제: 처음, 그리고 Stop -> Play 로 world.reset() 할 때
    def reset(self):
        self.state = "APPROACH"
        self.frames = 0                  # 지금 상태에서 지난 프레임 수
        self.color_id = None             # 확정된 color_id (1 또는 2)
        self.marker_angle = None         # 갈 마커의 joint_1 각도 (deg)

    def go(self, next_state, now):
        print(f"시각 {now:5.2f} s | {self.state} -> {next_state}")
        self.state = next_state
        self.frames = 0

    def _arm(self, pose_deg):
        """팔 관절 6개 목표 명령 (그리퍼는 그대로)"""
        return ArticulationAction(joint_positions=np.radians(pose_deg), joint_indices=self._arm_indices)

    @staticmethod
    def _arrived(current_arm, pose_deg):
        return np.max(np.abs(np.degrees(current_arm) - pose_deg)) < TOLERANCE_DEG

    # 언제: 매 프레임 / 받는 값: 팔 관절 6개 지금 각도 (rad), 시뮬 시각 (s)
    # 돌려줄 값: ArticulationAction (None 이면 명령을 새로 안 보냄 = 마지막 목표 유지)
    def forward(self, current_arm, now):
        self.frames += 1
        s = self.state

        if s == "APPROACH":                              # 큐브 위로 (바로 내려가면 손가락이 큐브를 칠 수 있다)
            if self._arrived(current_arm, ABOVE_DEG):
                self.go("DESCEND", now)
            return self._arm(ABOVE_DEG)

        if s == "DESCEND":                               # 큐브 높이로 내려가기 (그리퍼는 열린 채)
            if self._arrived(current_arm, PICK_DEG):
                self.go("SETTLE", now)
            return self._arm(PICK_DEG)

        if s == "SETTLE":                                # 멈춘 채 잠깐 기다리기 (움직이던 때 찍힌 영상의 결과는 버린다)
            if self.frames >= OBSERVE_SETTLE_FRAMES:
                self._listener.clear()                   # 지금부터 온 값만 쓴다
                self.go("WAIT_COLOR", now)
            return None

        if s == "WAIT_COLOR":                            # PC B 의 /color_id 확정 대기 (팔은 그대로)
            color_id = self._listener.confirmed_id()
            if color_id is not None:
                self.color_id = color_id
                self.marker_angle = MARKER_ANGLES_DEG[ID_TO_COLOR[color_id]]
                print(f"시각 {now:5.2f} s | color_id {color_id} ({ID_TO_COLOR[color_id]}) 확정 -> 마커 각도 {self.marker_angle:+.0f} deg")
                self.go("GRASP", now)
            elif self.frames % int(WAIT_LOG_SEC * 60) == 0:
                print(f"시각 {now:5.2f} s | /color_id 기다리는 중... ({self.frames / 60:.0f} s)")
            return None

        if s == "GRASP":                                 # 그리퍼 닫기
            if self.frames >= GRIPPER_FRAMES:
                self.go("LIFT", now)
            return self._gripper.forward(action="close")

        if s == "LIFT":                                  # 들어 올리기
            if self._arrived(current_arm, ABOVE_DEG):
                self.go("MOVE_TO_MARKER", now)
            return self._arm(ABOVE_DEG)

        if s == "MOVE_TO_MARKER":                        # 들고 있는 채로 마커 위로 회전
            target = with_joint1(ABOVE_DEG, self.marker_angle)
            if self._arrived(current_arm, target):
                self.go("PLACE_DOWN", now)
            return self._arm(target)

        if s == "PLACE_DOWN":                            # 바닥 높이까지 내리기
            target = with_joint1(PICK_DEG, self.marker_angle)
            if self._arrived(current_arm, target):
                self.go("RELEASE", now)
            return self._arm(target)

        if s == "RELEASE":                               # 그리퍼 열기
            if self.frames >= GRIPPER_FRAMES:
                self.go("RETREAT", now)
            return self._gripper.forward(action="open")

        if s == "RETREAT":                               # 위로 빠지기
            target = with_joint1(ABOVE_DEG, self.marker_angle)
            if self._arrived(current_arm, target):
                self.go("CHECK", now)
            return self._arm(target)

        if s == "CHECK":                                 # 결과 확인은 메인 루프가 한 번 하고 DONE 으로
            return None

        return None  # DONE: 아무 명령도 안 보냄


def setup_clock(stage):
    """R1과 같은 시뮬레이션 시계를 현재 실행 세션에 구성한다."""
    graph_path = '/World/AutoPickClock'
    clock_nodes = []
    for prim in stage.Traverse():
        node_type = prim.GetAttribute('node:type')
        if not node_type or not str(node_type.Get()).endswith('.ROS2PublishClock'):
            continue
        topic = prim.GetAttribute('inputs:topicName').Get() or 'clock'
        namespace = prim.GetAttribute('inputs:nodeNamespace').Get() or ''
        if topic == '/clock' or (topic == 'clock' and not namespace.strip('/')):
            clock_nodes.append(prim)

    # 기존 GUI 발행 노드만 비활성화해서 RGB·Depth 등 다른 그래프를 보존한다.
    for prim in clock_nodes:
        if not prim.SetActive(False):
            raise RuntimeError(f'기존 /clock 노드 비활성화 실패: {prim.GetPath()}')
        print(f'[CLOCK] 기존 발행 노드 비활성화: {prim.GetPath()}', flush=True)

    keys = og.Controller.Keys
    og.Controller.edit({'graph_path': graph_path, 'evaluator_name': 'execution'}, {
        keys.CREATE_NODES: [
            ('Tick', 'omni.graph.action.OnPlaybackTick'),
            ('Context', 'isaacsim.ros2.bridge.ROS2Context'),
            ('ReadSimTime', 'isaacsim.core.nodes.IsaacReadSimulationTime'),
            ('PublishClock', 'isaacsim.ros2.bridge.ROS2PublishClock'),
        ],
        keys.CONNECT: [
            ('Tick.outputs:tick', 'PublishClock.inputs:execIn'),
            ('Context.outputs:context', 'PublishClock.inputs:context'),
            ('ReadSimTime.outputs:simulationTime', 'PublishClock.inputs:timeStamp'),
        ],
        keys.SET_VALUES: [
            ('Context.inputs:useDomainIDEnvVar', True),
            ('PublishClock.inputs:topicName', '/clock'),
        ],
    })
    print(f'[CLOCK] {graph_path} → /clock (Play 중 발행)', flush=True)


# ============================================================
# 4. 씬 열기 -> World 만들기 (반드시 이 순서)
# ============================================================
print(f"씬 열기: {SCENE_USD}")
open_stage(str(SCENE_USD))                # 저장된 씬을 연다 (로봇, 바닥, 카메라 그래프 포함)
while is_stage_loading():                 # 씬이 다 열릴 때까지 기다린다
    simulation_app.update()

stage = omni.usd.get_context().get_stage()
with Usd.EditContext(stage, stage.GetSessionLayer()):
    setup_clock(stage)

world = World(
    stage_units_in_meters=1.0,            # 길이 단위: 1 = 1 m
    physics_dt=1.0 / 120.0,               # 물리 계산 주기 (s). 한 프레임에 물리 계산 2 번
    rendering_dt=1.0 / 60.0,              # 한 프레임 시간 (s)
)
# 조명: 화면 위 Lighting 메뉴에서 "Default" 를 고른 것과 같다 (색 감지를 위해 고정)
omni.kit.commands.execute(
    "SetLightingMenuModeCommand",
    lighting_mode="Default",
)
# 이번 미션에서 안 쓰는 빨간 블록은 끈다 (Stage 에서 회색으로 보임)
with Usd.EditContext(stage, stage.GetSessionLayer()):
    red_block = stage.GetPrimAtPath("/World/red_block")
    if red_block.IsValid():
        red_block.SetActive(False)

# ============================================================
# 5. 큐브 1개 (가운데 pick 위치. 색은 reset 때마다 spawn_random_cube 가 정한다)
# ============================================================
cube = world.scene.add(
    DynamicCuboid(
        prim_path="/World/cube",                   # Stage 에 만들 prim 경로
        name="cube",                               # 장면에서 찾을 때 쓰는 이름
        position=PICK_POSITION,                    # 가운데 pick 위치
        scale=np.array([CUBE_SIZE] * 3),           # 한 변 0.0515 m
        size=1.0,
        color=COLORS["blue"][0],                   # 처음 색 (바로 랜덤으로 바뀐다)
    )
)

# ============================================================
# 6. Place 마커 2개 (충돌 없는 얇은 판)
# ============================================================
markers = {}
for color, (rgb, _) in COLORS.items():
    x, y = polar_to_xy(PICK_RADIUS, MARKER_ANGLES_DEG[color])
    markers[color] = world.scene.add(
        VisualCuboid(
            prim_path=f"/World/marker_{color}",
            name=f"marker_{color}",
            position=np.array([x, y, MARKER_SIZE[2] / 2]),  # 바닥 위에 얇게
            scale=MARKER_SIZE,
            size=1.0,
            color=rgb,
        )
    )

# ============================================================
# 7. 로봇 객체 (로봇은 씬에 이미 있으므로 감싸기만 한다)
# ============================================================
gripper = ParallelGripper(
    end_effector_prim_path=f"{ROBOT_PRIM}/gripper_body",  # 그리퍼 본체 prim
    joint_prim_names=["finger_joint"],                    # 구동 관절 (RG2 는 하나)
    joint_opened_positions=np.array([0.0]),               # 열림 각도 (rad)
    joint_closed_positions=np.array([0.75]),              # 닫힘 각도 (rad). 5 cm 큐브 기준
    use_mimic_joints=True,                                # 나머지 손가락은 mimic 관절이 따라감
)
robot = world.scene.add(
    SingleManipulator(
        prim_path=ROBOT_PRIM,                             # 씬 안의 로봇 prim
        name="m0609",                                     # 장면에서 찾을 때 쓰는 이름
        end_effector_prim_path=f"{ROBOT_PRIM}/gripper_body",
        gripper=gripper,
    )
)
world.reset()  # 물리 초기화 + 재생 시작 (큐브·마커도 시작 위치로)
cube_color = spawn_random_cube(cube)  # 정답 색 (로그용. 로봇 동작은 /color_id 로 정한다)
print(f"로봇 준비 완료: 관절 {robot.num_dof} 개")
print(f"  cube 색 {cube_color} 위치 {np.round(cube.get_world_pose()[0], 3)}")
for color in COLORS:
    print(f"  marker_{color} 위치 {np.round(markers[color].get_world_pose()[0], 3)}")

arm = [robot.get_dof_index(name) for name in ARM_JOINTS]  # 팔 관절 6개가 관절 배열(12개)의 몇 번째인지

# ============================================================
# 8. ROS2 시작 (/color_id 구독) + FSM
# ============================================================
rclpy.init()
color_listener = ColorListener()
print(f"{COLOR_TOPIC} 구독 시작 (같은 값 {CONFIRM_COUNT} 번 연속이면 확정)")
fsm = PickPlaceFSM(gripper=robot.gripper, arm_indices=arm, listener=color_listener)


def check_result():
    """큐브가 어느 마커 위에 있는지, 감지한 색이 정답과 같은지 출력"""
    cube_pos = cube.get_world_pose()[0]
    detected = ID_TO_COLOR[fsm.color_id]
    marker_pos = markers[detected].get_world_pose()[0]
    dist = np.linalg.norm(cube_pos[:2] - marker_pos[:2])     # 바닥 평면 거리 (m)
    placed = dist < PLACE_TOLERANCE
    print("=" * 60)
    print(f"결과 | 정답 {cube_color} | 감지 {detected} -> {'일치' if detected == cube_color else '불일치'}")
    print(f"     | 큐브 {np.round(cube_pos, 3)} | {detected} 마커까지 {dist * 100:.1f} cm -> {'Place 성공' if placed else 'Place 실패'}")
    print("=" * 60)
    print("다시 하려면 Stop -> Play (큐브 색이 다시 랜덤으로 정해진다)")


# ============================================================
# 9. 메인 루프 (창이 열려 있는 동안 한 프레임씩 진행)
# ============================================================
reset_needed = False
while simulation_app.is_running():
    world.step(render=True)               # 한 프레임 진행 (render=True: 화면도 그린다 -> 카메라 영상도 나간다)
    rclpy.spin_once(color_listener, timeout_sec=0.0)  # 와 있는 ROS 메시지 처리 (기다리지 않음)

    # Stop 을 감지해 둔다
    if world.is_stopped() and not reset_needed:
        reset_needed = True
    if not world.is_playing():
        continue
    # Stop 다음 첫 Play 프레임: 처음 상태로
    if reset_needed:
        world.reset()
        cube_color = spawn_random_cube(cube)  # 새 판: 색을 다시 랜덤으로
        color_listener.clear()                # 이전 판에 받은 값은 버린다
        fsm.reset()
        reset_needed = False
        print(f"reset 완료: 처음부터 다시 시작 (cube 색 {cube_color})")

    # FSM: 관측 -> 계산 -> 명령
    current_arm = robot.get_joint_positions()[arm]             # 팔 6개 지금 각도 (rad)
    action = fsm.forward(current_arm, world.current_time)
    if action is not None:
        robot.apply_action(action)

    # 다 놓고 빠졌으면 결과를 한 번 출력하고 DONE
    if fsm.state == "CHECK":
        check_result()
        fsm.go("DONE", world.current_time)

# ============================================================
# 10. 종료
# ============================================================
color_listener.destroy_node()
rclpy.shutdown()
simulation_app.close()