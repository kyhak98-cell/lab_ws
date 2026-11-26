"""M0609 + RG2: 랜덤 Pick, 고정 Place 테스트 (Isaac Sim 5.1).
검증된 고정 위치 Pick & Place 코드의 관절 자세와 FSM, Stop → Play 초기화를 재사용.
실행: isaac_python pick_place_color_random.py --no-rgb
Pick 각도 -30~15도, Place 30도, 반경 0.45m. 색상은 파란색 고정.
--pick-angle -30 또는 --seed 42로 재현 가능한 시험 가능.
실제 USD에서 파지/운반 및 충돌 검증 필요.
"""
import argparse
import sys
import traceback
from pathlib import Path

parser = argparse.ArgumentParser()
parser.add_argument('--usd', type=Path, default=Path(__file__).resolve().parents[1] / 'scenes' / 'pick_place_cube_ros.usd')
# [수정] D455 Wrist Camera의 RGB 카메라 경로 직접 지정
parser.add_argument(
    "--camera-prim",
    type=str,
    default=(
        "/World/m0609_rg2_d455/angle_bracket/"
        "realsense_d455/RSD455/"
        "Camera_OmniVision_OV9782_Color"
    )
)
parser.add_argument('--no-rgb', action='store_true', help='새 카메라 그래프를 건너뛰고 Pick & Place 시험')
parser.add_argument('--cube-prim', default='', help='기존 장면에서 교체할 큐브 prim 경로')
# [추가] 경계 각도를 직접 시험하거나 랜덤 순서를 재현하는 옵션
parser.add_argument('--pick-angle', type=float, default=None, help='고정 시험 각도 (-30~15도), 생략 시 랜덤')
parser.add_argument('--seed', type=int, default=None, help='랜덤 생성 시드 (생략 시 매 실행 랜덤)')
args = parser.parse_args()
if args.pick_angle is not None and not -30.0 <= args.pick_angle <= 15.0:
    parser.error('--pick-angle은 -30~15도 범위여야 합니다.')
if args.seed is not None and args.seed < 0:
    parser.error('--seed는 0 이상의 정수여야 합니다.')

from isaacsim import SimulationApp
simulation_app = SimulationApp({'headless': False})

try:
    import numpy as np
    import omni.usd
    import omni.timeline  # [추가] GUI Stop 이벤트 직접 감지
    import omni.graph.core as og
    from pxr import Usd, UsdGeom, UsdPhysics, Sdf, Gf
    from isaacsim.core.utils.extensions import enable_extension
    from isaacsim.core.utils.stage import is_stage_loading
    from isaacsim.core.api import World
    from isaacsim.core.api.objects import DynamicCuboid
    from isaacsim.core.api.materials import PreviewSurface
    from isaacsim.core.utils.types import ArticulationAction
    from isaacsim.robot.manipulators.grippers import ParallelGripper
    from isaacsim.robot.manipulators.manipulators import SingleManipulator
except Exception:
    traceback.print_exc(file=sys.stderr)
    sys.stderr.flush()
    simulation_app.close()
    raise SystemExit(1)

# [설정] 기존 L7에서 사용한 팔 관절 자세와 큐브 크기
ROBOT_PRIM = '/World/m0609_rg2_d455'
GRIPPER_PRIM = ROBOT_PRIM + '/gripper_body'
ARM_NAMES = [f'joint_{i}' for i in range(1, 7)]
HOME = np.array([0., 0., 90., 0., 90., 0.])
ABOVE = np.array([0., 12., 83., 0., 85., 0.])
PICK = np.array([0., 18., 101., 0., 61., 0.])
SIZE = 0.0515
RADIUS = 0.45
PICK_ANGLE_RANGE = (-30.0, 15.0)  # Place 30도와 최소 15도 간격을 확보
rng = np.random.default_rng(args.seed)  # Stop → Play마다 동일 RNG에서 다음 각도를 추출
PLACE_ANGLE = 30.0     # 고정 Place 방향 (deg)
PLACE_XY_TOL = 0.05    # 적재 위치 XY 허용 오차 (m)
PLACE_Z_TOL = 0.02     # 바닥 위 큐브 중심 높이 허용 오차 (m)
COLORS = {1: ('blue', [0., 0., 1.]), 2: ('green', [0., 1., 0.])}
ARM_TOL = 1.0  # 도착 허용 오차 (deg)
GRIP_FRAMES = 60
OBSERVE_FRAMES = 90  # 큐브 위에서 카메라 관측 시간 확보
TIMEOUT_FRAMES = 600



def open_scene():
    """[추가] 새 장면을 만들지 않고 사용자 USD를 직접 연다."""
    path = args.usd.expanduser().resolve()
    print(f'[USD] 장면 열기: {path}', flush=True)
    if not path.is_file():
        raise FileNotFoundError(path)
    # 바이너리 USD에서 확인된 상대 참조 파일. 원래 폴더 구조를 유지한다.
    if not path.with_name('pick_place_cube.usd').exists():
        raise FileNotFoundError(f'참조 USD 누락: {path.with_name("pick_place_cube.usd")}')
    if not omni.usd.get_context().open_stage(str(path)):
        raise RuntimeError(f'USD 열기 실패: {path}')
    # [수정] USD 및 상대 참조 로딩이 끝날 때까지 기다린 뒤 Prim 검사
    simulation_app.update()
    for _ in range(1200):
        if not is_stage_loading():
            break
        simulation_app.update()
    else:
        raise RuntimeError('USD 로딩 완료를 확인하지 못했습니다.')
    stage = omni.usd.get_context().get_stage()
    if stage is None:
        raise RuntimeError('USD Stage를 가져오지 못했습니다.')
    print('[USD] 장면 로딩 완료', flush=True)
    if not stage.GetPrimAtPath(ROBOT_PRIM).IsValid() or not stage.GetPrimAtPath(GRIPPER_PRIM).IsValid():
        print('[USD] World 하위 Prim:', [str(p.GetPath()) for p in stage.Traverse() if str(p.GetPath()).startswith('/World/')][:80], flush=True)
        raise RuntimeError(f'로봇/그리퍼 prim 누락: {ROBOT_PRIM}, {GRIPPER_PRIM}. 원래 USD 참조 파일과 prim 경로를 확인하세요.')
    # [수정] 물리 위치와 USD 위치가 서로 다른 레이어에 기록되는 문제를 피한다.
    # 루트 레이어는 메모리에서만 수정하며 Save()를 호출하지 않는다.
    stage.SetEditTarget(stage.GetRootLayer())
    return stage


def replace_old_cube(stage):
    """기존 장면 큐브를 비활성화하고 테스트 큐브 하나만 남긴다.
    이름이 불명확하면 임의로 다른 물체를 제거하지 않고 경로를 요청한다.
    """
    if args.cube_prim:
        p = stage.GetPrimAtPath(args.cube_prim)
        if not p.IsValid() or not str(p.GetPath()).startswith('/World/') or str(p.GetPath()).startswith(ROBOT_PRIM):
            raise RuntimeError('--cube-prim 경로가 올바르지 않습니다.')
        candidates = [p]
    else:
        candidates = []
        for p in stage.Traverse():
            path = str(p.GetPath())
            if path.startswith(ROBOT_PRIM) or not path.startswith('/World/'):
                continue
            name = p.GetName().lower()
            if p.HasAPI(UsdPhysics.RigidBodyAPI) and ('cube' in name or 'box' in name or 'red_b' in name):
                candidates.append(p)
        # 상위 rigid body 아래 중복 후보 제거
        candidates = [p for p in candidates if not any(p != q and p.GetPath().HasPrefix(q.GetPath()) for q in candidates)]
        # [수정] 기존 USD의 red_b/Cube 같은 자식 이름도 검사한다.
        if not candidates:
            for p in stage.Traverse():
                path = str(p.GetPath())
                if not path.startswith('/World/') or path.startswith(ROBOT_PRIM + '/') or path == ROBOT_PRIM:
                    continue
                if not p.HasAPI(UsdPhysics.RigidBodyAPI):
                    continue
                if any('cube' in c.GetName().lower() or 'red_b' in c.GetName().lower() for c in Usd.PrimRange(p)):
                    candidates.append(p)
        if len(candidates) != 1:
            paths = [str(p.GetPath()) for p in stage.Traverse() if p.HasAPI(UsdPhysics.RigidBodyAPI) and not str(p.GetPath()).startswith(ROBOT_PRIM)]
            raise RuntimeError(f'기존 큐브 경로를 확정할 수 없습니다. --cube-prim 지정 필요. 외부 rigid body: {paths}')
    for p in candidates:
        print('[SCENE] 기존 큐브 비활성화:', p.GetPath())
        p.SetActive(False)


def find_camera(stage):
    """[추가] 로봇 내부 RGB 카메라를 찾는다. Depth/IR 카메라는 제외."""
    root = stage.GetPrimAtPath(ROBOT_PRIM)
    paths = [str(p.GetPath()) for p in Usd.PrimRange(root, Usd.TraverseInstanceProxies()) if p.IsA(UsdGeom.Camera)]
    print('[CAMERA] 후보:', paths, flush=True)
    if args.camera_prim:
        if args.camera_prim not in paths:
            raise RuntimeError('--camera-prim은 위 로봇 카메라 목록 중 하나여야 합니다.')
        return args.camera_prim
    candidates = [p for p in paths if not any(s in p.lower() for s in ('depth', 'infrared', 'infra_red', 'ir_left', 'ir_right', '_left', '_right'))]
    rgb = [p for p in candidates if any(s in p.lower() for s in ('rgb', 'color'))]
    wrist = [p for p in candidates if 'wrist' in p.lower()]
    for group in ([p for p in rgb if p in wrist], rgb, wrist, candidates):
        if len(group) == 1:
            return group[0]
        if len(group) > 1:
            break
    raise RuntimeError('RGB 카메라를 확정할 수 없습니다. --camera-prim으로 지정하세요.')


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


def setup_rgb(stage, camera):
    """[추가] 기존 RGB Helper는 중복 발행 방지를 위해 비활성화하고 새 그래프 구성."""
    # [수정] 기존 RGB Helper를 끄고 새 Wrist RGB 그래프 하나만 사용한다.
    # 기존 카메라 연결이 실제 Wrist인지 확인되지 않았기 때문이다.
    helpers = []
    for p in list(stage.Traverse()):
        node_type = p.GetAttribute('node:type')
        kind = p.GetAttribute('inputs:type')
        topic = p.GetAttribute('inputs:topicName')
        if node_type and 'ROS2CameraHelper' in str(node_type.Get()) and ((kind and kind.Get() == 'rgb') or (topic and topic.Get() in ('rgb', '/rgb'))):
            helpers.append(p)
    for p in helpers:
        enabled = p.GetAttribute('inputs:enabled')
        if not enabled:
            enabled = p.CreateAttribute('inputs:enabled', Sdf.ValueTypeNames.Bool)
        if not enabled.Set(False):
            raise RuntimeError(f'기존 RGB Helper 비활성화 실패: {p.GetPath()}')
        print('[ROS2] 기존 RGB Helper 비활성화:', p.GetPath(), flush=True)
    k = og.Controller.Keys
    graph = '/World/AutoPickWristRGB'
    og.Controller.edit({'graph_path': graph, 'evaluator_name': 'execution'}, {
        k.CREATE_NODES: [('Tick', 'omni.graph.action.OnPlaybackTick'),
                         ('Context', 'isaacsim.ros2.bridge.ROS2Context'),
                         ('Render', 'isaacsim.core.nodes.IsaacCreateRenderProduct'),
                         ('RGB', 'isaacsim.ros2.bridge.ROS2CameraHelper')],
        k.CONNECT: [('Tick.outputs:tick', 'Render.inputs:execIn'),
                    ('Render.outputs:execOut', 'RGB.inputs:execIn'),
                    ('Render.outputs:renderProductPath', 'RGB.inputs:renderProductPath'),
                    ('Context.outputs:context', 'RGB.inputs:context')],
        k.SET_VALUES: [('Context.inputs:useDomainIDEnvVar', True),
                       ('Render.inputs:width', 640), ('Render.inputs:height', 480),
                       ('RGB.inputs:type', 'rgb'), ('RGB.inputs:topicName', '/rgb'),
                       ('RGB.inputs:frameId', 'wrist_camera_optical_frame'),
                       ('RGB.inputs:frameSkipCount', 5)],
    })
    # [수정] target 타입 카메라 입력은 공식 USD 관계 설정 방식 사용
    # [수정] Isaac Sim 5.1 카메라 발행 예제에서 사용하는 관계 설정 API
    from isaacsim.core.nodes.scripts.utils import set_target_prims
    set_target_prims(
        primPath=graph + '/Render',
        inputName='inputs:cameraPrim',
        targetPrimPaths=[camera],
    )
    print('[ROS2] Wrist RGB:', camera, '-> /rgb (sensor_msgs/msg/Image)')


def random_spawn():
    # [변경] 색상은 파란색 고정, Pick 위치만 원호 위에서 랜덤 선택한다.
    # 각도는 로봇 J1 목표 각도 및 큐브 yaw에도 동일하게 적용한다.
    cid = 1
    angle = float(rng.uniform(*PICK_ANGLE_RANGE)) if args.pick_angle is None else args.pick_angle
    # 기존 파지 자세를 재사용하기 위해 반경과 큐브 중심 높이는 유지한다.
    rad = np.radians(angle)
    pos = np.array([RADIUS*np.cos(rad), RADIUS*np.sin(rad), SIZE/2])
    quat = np.array([np.cos(rad/2), 0., 0., np.sin(rad/2)])
    return cid, angle, pos, quat


def pose_at(pose, angle):
    """기존 L7 자세에서 joint_1만 지정한 방향으로 변경."""
    result = pose.copy()
    result[0] = angle
    return result


class AutoPickPlace:
    """랜덤 위치 파지 및 고정 위치 적재 FSM. 실제 큐브 위치로 결과 검증."""
    def __init__(self, robot, cube, materials):
        self.robot, self.cube, self.materials = robot, cube, materials
        self.arm = np.array([robot.get_dof_index(n) for n in ARM_NAMES])
        self.finger = robot.get_dof_index('finger_joint')

    def reset(self, spawn):
        # [수정] world.reset 전에 등록한 기본 위치와 동일한 위치를 사용한다.
        cid, angle, pos, quat = spawn
        self.spawn_position = pos.copy()
        # [수정] 새 큐브는 이미 정지 상태에서 지정 좌표/색상으로 생성했다.
        # 물리 시작 후 다시 순간이동시키지 않는다.
        self.settle_frames = 0
        self.checked = False
        home = np.zeros(self.robot.num_dof)
        home[self.arm] = np.radians(HOME)
        self.robot.set_joint_positions(home)
        self.robot.gripper.set_joint_positions(np.array([0.]))
        indices = np.append(self.arm, self.finger)
        self.robot.apply_action(ArticulationAction(joint_positions=home[indices], joint_indices=indices))
        # [핵심] 스폰 각도에 맞추어 J1을 회전한다. 나머지 관절은 검증된 자세 유지.
        above, pick = pose_at(ABOVE, angle), pose_at(PICK, angle)
        # [추가] Pick과 동일한 반경에서 J1만 회전하여 Place 자세를 구한다.
        place_above = pose_at(ABOVE, PLACE_ANGLE)
        place_down = pose_at(PICK, PLACE_ANGLE)
        rad = np.radians(PLACE_ANGLE)
        self.place_position = np.array([RADIUS*np.cos(rad), RADIUS*np.sin(rad), SIZE/2])
        # [추가] 각 상태의 완료 조건을 검사하고 순서대로 진행한다.
        self.steps = [
            ('PICK_ABOVE', 'arm', above),
            ('PICK_DOWN', 'arm', pick),
            ('GRASP', 'gripper', 'close'),
            ('LIFT', 'arm', above),
            ('CHECK_PICK', 'wait', 30),
            ('PLACE_ABOVE', 'arm', place_above),
            ('PLACE_DOWN', 'arm', place_down),
            ('RELEASE', 'gripper', 'open'),
            ('RETREAT', 'arm', place_above),
            ('HOME', 'arm', HOME),
            ('CHECK_PLACE', 'wait', 60),
        ]
        print(f'[TARGET] Pick angle={angle:.2f} deg | Place angle={PLACE_ANGLE:.2f} deg | Place XYZ={self.place_position.round(4)}', flush=True)
        self.step = self.frames = self.stable = 0
        self.failed = False
        actual_pos = self.cube.get_world_pose()[0]
        print(f'[SPAWN] {COLORS[cid][0]} ID={cid} | 목표 XYZ={pos.round(3)} | 실제 XYZ={actual_pos.round(3)} | angle={angle:.1f} deg', flush=True)
        print(f'[ARM] 관절 인덱스={self.arm.tolist()} | 첫 목표={above.tolist()}', flush=True)

    def update(self):
        if self.failed or self.step >= len(self.steps):
            return
        # [추가] 물리 프레임이 실제로 진행된 후 위치를 재확인한다.
        # 큐브를 강제로 매 프레임 고정하지 않는다 (파지 물리 보존).
        if not self.checked:
            self.settle_frames += 1
            actual = self.cube.get_world_pose()[0]
            if self.settle_frames in (1, 10, 30):
                print(f'[CHECK] frame={self.settle_frames} | cube XYZ={actual.round(4)}', flush=True)
            if self.settle_frames < 30:
                return
            self.checked = True
        # [추가] 내려가기 전까지 큐브가 스폰 위치에 남아 있는지 검사.
        if self.step == 0:
            actual = self.cube.get_world_pose()[0]
            xy_error = np.linalg.norm(actual[:2] - self.spawn_position[:2])
            if xy_error > 0.01:
                print(f'[FAIL] 큐브 위치 변경: 목표={self.spawn_position.round(4)} | 실제={actual.round(4)} | XY 오차={xy_error:.4f} m', flush=True)
                self.failed = True
                return
        name, kind, value = self.steps[self.step]
        self.frames += 1
        if self.frames == 1:
            print(f'[STEP START] {name} | {value}', flush=True)
        if kind == 'arm':
            self.robot.apply_action(ArticulationAction(joint_positions=np.radians(value), joint_indices=self.arm))
            actual = np.degrees(self.robot.get_joint_positions()[self.arm])
            error = np.max(np.abs(actual - value))
            if self.frames % 60 == 0:
                print(f'[ARM] {name} | 실제={actual.round(1)} | 목표={value} | 최대오차={error:.2f} deg', flush=True)
            self.stable = self.stable + 1 if error < ARM_TOL else 0
            done = self.stable >= 5
        elif kind == 'gripper':
            self.robot.apply_action(self.robot.gripper.forward(action=value))
            done = self.frames >= GRIP_FRAMES
        else:
            done = self.frames >= value
        if not done and self.frames >= TIMEOUT_FRAMES:
            print('[FAIL] 단계 시간 초과:', name)
            self.failed = True
            return
        if done:
            pos = self.cube.get_world_pose()[0]
            print(f'[STEP] {name} 완료 | cube XYZ={pos.round(3)}')
            self.step += 1
            self.frames = self.stable = 0
            # [추가] 파지 실패 시 Place로 넘어가지 않는다.
            if name == 'CHECK_PICK':
                if pos[2] <= self.spawn_position[2] + 0.08:
                    self.failed = True
                    print('[PICK] 실패: 큐브 높이 부족', flush=True)
                    return
                print('[PICK] 성공: 큐브 들어 올림 확인', flush=True)
            # [추가] 내려놓은 후 큐브 중심과 목표 위치를 비교한다.
            if name == 'CHECK_PLACE':
                xy_error = np.linalg.norm(pos[:2] - self.place_position[:2])
                z_error = abs(pos[2] - self.place_position[2])
                success = xy_error <= PLACE_XY_TOL and z_error <= PLACE_Z_TOL
                self.failed = not success
                print(f'[PLACE] {"성공" if success else "실패"} | XY 오차={xy_error:.4f} m | Z 오차={z_error:.4f} m', flush=True)
                if success:
                    print('[DONE] 랜덤 위치 Pick & Place 완료. Stop → Play로 다음 위치 시험.', flush=True)


def main():
    # 기존 USD에 ROS 그래프가 있을 수 있으므로 Bridge 초기화는 유지한다.
    print('[INIT] ROS2 Bridge 활성화', flush=True)
    enable_extension('isaacsim.ros2.bridge')
    enable_extension('isaacsim.core.nodes')
    simulation_app.update()
    stage = open_scene()
    setup_clock(stage)
    print('[INIT] 기존 큐브 확인', flush=True)
    replace_old_cube(stage)
    print('[INIT] World 및 로봇 등록', flush=True)
    # 기존 장면의 바닥/조명/로봇을 재사용. 새 바닥이나 로봇을 추가하지 않는다.
    world = World(stage_units_in_meters=1., physics_dt=1/120, rendering_dt=1/60)
    gripper = ParallelGripper(end_effector_prim_path=GRIPPER_PRIM, joint_prim_names=['finger_joint'],
                              joint_opened_positions=np.array([0.]), joint_closed_positions=np.array([1.]), use_mimic_joints=True)
    robot = world.scene.add(SingleManipulator(prim_path=ROBOT_PRIM, name='m0609', end_effector_prim_path=GRIPPER_PRIM, gripper=gripper))
    materials = {cid: PreviewSurface(prim_path=f'/World/AutoPickMaterials/{name}', color=np.array(rgb)) for cid,(name,rgb) in COLORS.items()}
    # [수정] 매 작업마다 새 Prim과 물리 객체를 생성한다.
    def create_cube(spawn, number):
        cid, angle, pos, quat = spawn
        name = f'auto_pick_cube_{number}'
        path = f'/World/AutoPickCube_{number}'
        obj = world.scene.add(DynamicCuboid(
            prim_path=path, name=name, position=pos, orientation=quat,
            size=SIZE, visual_material=materials[cid]))
        obj.set_default_state(position=pos, orientation=quat)
        print(f'[CUBE] 새 큐브 생성: {path} | XYZ={pos.round(4)}', flush=True)
        return obj, name, path

    spawn = random_spawn()
    cube, cube_name, cube_path = create_cube(spawn, 1)
    # [수정] 카메라 오류가 발생해도 큐브 및 로봇 초기화가 중단되지 않도록 분리.
    # 그래프는 첫 world.reset() 전에 구성한다.
    if not args.no_rgb:
        try:
            print('[INIT] Wrist Camera 확인', flush=True)
            camera = find_camera(stage)
            print('[INIT] RGB 그래프 구성', flush=True)
            setup_rgb(stage, camera)
        except Exception:
            detail = traceback.format_exc()
            print('[RGB ERROR] 카메라 구성 실패. Pick & Place 테스트는 계속합니다.', flush=True)
            print(detail, flush=True)
            Path('pick_place_rgb_error.log').write_text(detail, encoding='utf-8')
            # 불완전한 새 그래프가 실행되지 않도록 제거
            graph = stage.GetPrimAtPath('/World/AutoPickWristRGB')
            if graph.IsValid():
                graph.SetActive(False)
    else:
        print('[RGB] 새 카메라 그래프 생성을 건너뜁니다.', flush=True)

    # [추가] 기존 USD에 별도 관절 제어 그래프가 있으면 충돌 가능성을 알린다.
    for prim in stage.Traverse():
        node_type = prim.GetAttribute('node:type')
        if node_type and 'ArticulationController' in str(node_type.Get()):
            print(f'[WARN] 기존 관절 제어 노드 발견: {prim.GetPath()}', flush=True)

    print('[INIT] 물리 초기화', flush=True)
    world.reset()
    controller = AutoPickPlace(robot, cube, materials)
    print('[INIT] 랜덤 위치 큐브 및 제어 초기화', flush=True)
    controller.reset(spawn)
    # world.reset()이 물리를 시작하므로 추가 Play 호출은 하지 않는다.
    print('[READY] 랜덤 위치 Pick & Place 시작', flush=True)
    # [수정] 프레임 단위의 상태 확인뿐 아니라 실제 Stop 이벤트도 기억한다.
    # GUI에서 Stop -> Play가 한 프레임 사이에 발생해도 초기화를 놓치지 않는다.
    timeline = omni.timeline.get_timeline_interface()
    reset_needed = False
    resetting = False
    run_number = 1

    def on_timeline_event(event):
        nonlocal reset_needed
        # world.reset() 자체가 발생시키는 Stop은 사용자 Stop과 구분한다.
        if int(event.type) == int(omni.timeline.TimelineEventType.STOP) and not resetting:
            reset_needed = True
            print('[STOP] 다음 Play에서 새 작업 시작', flush=True)

    # 구독 객체가 소멸하면 이벤트가 끊기므로 루프가 끝날 때까지 보관한다.
    timeline_subscription = timeline.get_timeline_event_stream().create_subscription_to_pop(
        on_timeline_event, name='AutoPickStopRestart'
    )

    try:
        while simulation_app.is_running():
            world.step(render=True)

            # 이벤트가 누락되는 경우를 대비한 기존 상태 검사
            if world.is_stopped():
                if not reset_needed:
                    print('[STOP] 초기화 대기', flush=True)
                reset_needed = True
                continue

            # Pause는 기존 작업 유지 (Stop과 다르게 새 큐브를 생성하지 않음)
            if not world.is_playing():
                continue

            if reset_needed:
                resetting = True
                try:
                    print('[RESET] Play 감지: 물리 및 Controller 재초기화', flush=True)
                    # [수정] Play로 이미 시작된 물리를 먼저 완전히 정지한다.
                    world.stop()
                    simulation_app.update()
                    # 기존 큐브를 Scene registry와 USD Stage 양쪽에서 제거한다.
                    world.scene.remove_object(cube_name, registry_only=True)
                    stage.RemovePrim(cube_path)
                    if stage.GetPrimAtPath(cube_path).IsValid():
                        raise RuntimeError(f'기존 큐브 제거 실패: {cube_path}')
                    simulation_app.update()
                    # 이전 물리 핸들과 Prim 경로를 재사용하지 않는다.
                    run_number += 1
                    spawn = random_spawn()
                    cube, cube_name, cube_path = create_cube(spawn, run_number)
                    # 새로운 USD 위치가 물리 초기화 전에 반영되도록 갱신한다.
                    simulation_app.update()
                    world.reset(soft=False)
                    controller = AutoPickPlace(robot, cube, materials)
                    controller.reset(spawn)
                    if not world.is_playing():
                        world.play()
                    print(f'[READY] 작업 {run_number} 시작 | playing={world.is_playing()}', flush=True)
                finally:
                    reset_needed = False
                    resetting = False
                # 다음 물리 프레임부터 위치 검증 및 Pick을 시작한다.
                continue

            controller.update()
    finally:
        # 종료 시 이벤트 구독 해제
        timeline_subscription = None


# [수정] 종료 전에 예외와 발생 줄을 출력하고 별도 파일에도 저장
try:
    main()
except Exception as exc:
    detail = traceback.format_exc()
    print(f'\n[ERROR] {type(exc).__name__}: {exc}', file=sys.stderr, flush=True)
    print(detail, file=sys.stderr, flush=True)
    try:
        log_path = Path.cwd() / 'pick_place_error.log'
        log_path.write_text(detail, encoding='utf-8')
        print(f'[ERROR] 상세 로그: {log_path}', flush=True)
    except OSError:
        pass
    raise SystemExit(1)
finally:
    simulation_app.close()
