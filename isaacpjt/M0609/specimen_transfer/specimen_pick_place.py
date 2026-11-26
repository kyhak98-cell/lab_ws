"""Isaac Sim 5.1: M0609 검체 랙 자세 티칭 + 물리 Pick & Place FSM.
실행: isaac_python specimen_pick_place.py
터미널 help 명령으로 사용법 확인. 원본 USD는 수정/저장하지 않는다.
로봇이 직접 파지하며 랙의 순간이동/강제 부착은 하지 않는다.
"""
import argparse
import json
import queue
import threading
from pathlib import Path

parser = argparse.ArgumentParser()
parser.add_argument('--usd', type=Path, default=Path(__file__).resolve().parents[1] / 'scenes/specimen_transfer.usd')
parser.add_argument('--poses', type=Path, default=Path(__file__).resolve().with_name('specimen_poses.json'))
args = parser.parse_args()
if not args.usd.expanduser().is_file():
    parser.error(f'USD 파일 없음: {args.usd}')

from isaacsim import SimulationApp
app = SimulationApp({'headless': False})

import numpy as np
import omni.usd
from isaacsim.core.api import World
from isaacsim.core.prims import SingleRigidPrim
from isaacsim.core.utils.stage import is_stage_loading
from isaacsim.core.utils.types import ArticulationAction
from isaacsim.robot.manipulators.grippers import ParallelGripper
from isaacsim.robot.manipulators.manipulators import SingleManipulator

ROBOT = '/World/m0609_rg2_d455'
GRIPPER = ROBOT + '/gripper_body'
ROOT = '/World/SpecimenTransfer'
RACK = ROOT + '/Rack'
ARM_NAMES = [f'joint_{i}' for i in range(1, 7)]
POSE_NAMES = ['HOME', 'PICK_ABOVE', 'PICK_DOWN', 'TRANSFER', 'PLACE_ABOVE', 'PLACE_DOWN']
# 한 렌더 프레임당 명령 변화량 제한(약 18도/s, 60Hz 기준)
MAX_STEP = 0.3
ARM_TOL = 1.0
GRIP_FRAMES = 90
LIFT_MIN = 0.08
PLACE_XY_TOL = 0.04
PLACE_Z_TOL = 0.025

HELP = '''\n명령어 (Isaac Sim 실행 터미널에서 입력)
 status                 현재 관절 각도/그리퍼/랙 위치 출력
 set 0 0 90 0 90 0      6개 관절 목표 각도 지정(deg, 예시일 뿐 안전 자세 아님)
 j 2 -5                 2번 관절을 현재 목표에서 -5도 조정
 open / close           그리퍼 열기 / 닫기
 save HOME              현재 실제 관절 자세 저장(JSON)
 save PICK_ABOVE / PICK_DOWN / TRANSFER / PLACE_ABOVE / PLACE_DOWN
 goto HOME              저장한 자세로 천천히 이동
 poses                  저장한 자세 목록 출력
 reset                  USD 초기 상태로 물리 리셋 (저장한 자세 유지)
 run                    저장된 6개 자세로 자동 Pick & Place
 abort                  자동/수동 이동 중단 및 시뮬레이션 일시정지
 quit                   종료
 help                   도움말
※ 티칭 시 이동 경로를 화면에서 확인. abort 후 GUI Play 또는 reset.
'''


def read_commands(commands):
    # input()만 별도 스레드에서 처리한다. Isaac Sim API는 메인 스레드에서만 호출.
    while True:
        try:
            line = input().strip()
        except (EOFError, KeyboardInterrupt):
            return
        if line:
            commands.put(line)
        if line.lower() == 'quit':
            return


class Controller:
    def __init__(self, world, robot, rack, place_xy, table_top):
        self.world, self.robot, self.rack = world, robot, rack
        self.place = np.array([*place_xy, table_top])
        self.poses = {}
        if args.poses.is_file():
            data = json.loads(args.poses.read_text(encoding='utf-8'))
            for name in POSE_NAMES:
                if name in data:
                    p = np.asarray(data[name], dtype=float)
                    if p.shape == (6,) and np.isfinite(p).all():
                        self.poses[name] = p
        self.reset_state()

    def joints(self):
        return np.degrees(self.robot.get_joint_positions()[self.arm])

    def position(self):
        return np.asarray(self.rack.get_world_pose()[0])

    def reset_state(self):
        self.arm = np.array([self.robot.get_dof_index(n) for n in ARM_NAMES])
        self.finger = self.robot.get_dof_index('finger_joint')
        self.target = self.joints().copy()
        self.command = self.target.copy()
        self.grip = None
        self.steps = []
        self.index = self.frames = self.stable = 0
        self.auto = False
        self.initial_rack = self.position().copy()
        self.settle = 60
        self.manual_wait = False
        self.manual_grip_frames = 0
        print('[RESET] rack XYZ=', self.initial_rack.round(4), flush=True)

    def status(self):
        tool, _ = self.robot.end_effector.get_world_pose()
        print('[STATUS] joints deg=', self.joints().round(2), '| target=', self.target.round(2), flush=True)
        print('[STATUS] gripper joint=', round(float(self.robot.get_joint_positions()[self.finger]), 4), '| gripper_body XYZ=', np.asarray(tool).round(4), '| rack XYZ=', self.position().round(4), flush=True)

    def target_arm(self, values):
        p = np.asarray(values, dtype=float)
        if p.shape != (6,) or not np.isfinite(p).all():
            raise ValueError('6개의 유한한 관절 각도가 필요합니다.')
        # 이 검사는 입력 실수 방지용이며 로봇 실제 관절 제한/충돌 검사를 대체하지 않는다.
        if np.any(np.abs(p) > 360):
            raise ValueError('각도 입력 범위 초과')
        self.target = p.copy()
        self.stable = 0

    def drive(self):
        # 관절 위치 명령을 조금씩 변경한다. 실제 관절 도달 후 다음 상태 진행.
        self.command += np.clip(self.target - self.command, -MAX_STEP, MAX_STEP)
        self.robot.apply_action(ArticulationAction(joint_positions=np.radians(self.command), joint_indices=self.arm))
        if self.grip is not None:
            self.robot.apply_action(self.robot.gripper.forward(action=self.grip))
        err = np.max(np.abs(self.joints() - self.target))
        self.stable = self.stable + 1 if err <= ARM_TOL and np.max(np.abs(self.command-self.target)) < 0.01 else 0
        return self.stable >= 5

    def begin(self):
        missing = [n for n in POSE_NAMES if n not in self.poses]
        if missing:
            raise ValueError(f'저장되지 않은 자세: {missing}')
        if self.settle > 0:
            raise ValueError('물리 안착 이후 run을 입력하세요.')
        if np.linalg.norm(self.position() - self.initial_rack) > 0.025:
            raise ValueError('랙이 초기 위치에서 벗어났습니다. reset 후 다시 시도하세요.')
        if np.max(np.abs(self.joints()-self.poses['HOME'])) > ARM_TOL:
            raise ValueError('먼저 goto HOME 후 도착을 확인하세요. HOME으로 이동하는 경로도 확인해야 합니다.')
        self.initial_rack = self.position().copy()
        self.steps = [
            ('OPEN', 'grip', 'open'), ('PICK_ABOVE', 'arm', self.poses['PICK_ABOVE']),
            ('PICK_DOWN', 'arm', self.poses['PICK_DOWN']), ('GRASP', 'grip', 'close'),
            ('LIFT', 'arm', self.poses['PICK_ABOVE']), ('CHECK_PICK', 'wait', 30),
            ('TRANSFER', 'arm', self.poses['TRANSFER']), ('CHECK_TRANSFER', 'wait', 15),
            ('PLACE_ABOVE', 'arm', self.poses['PLACE_ABOVE']),
            ('PLACE_DOWN', 'arm', self.poses['PLACE_DOWN']), ('RELEASE', 'grip', 'open'),
            ('RETREAT', 'arm', self.poses['PLACE_ABOVE']),
            ('CHECK_PLACE', 'wait', 60),
        ]
        self.index = self.frames = self.stable = 0
        self.manual_wait = False
        self.auto = True
        print('[RUN] 자동 운반 시작. 충돌 위험 시 abort 또는 Pause.', flush=True)

    def fail(self, reason):
        self.auto = False
        self.manual_wait = False
        self.world.pause()
        print('[FAIL]', reason, '| 시뮬레이션 일시정지. 확인 후 reset.', flush=True)

    def update(self):
        if self.settle:
            self.settle -= 1
            if not self.settle:
                self.initial_rack = self.position().copy()
                print('[READY] 랙 안착 XYZ=', self.initial_rack.round(4), flush=True)
            return
        if self.auto:
            name, kind, value = self.steps[self.index]
            if self.frames == 0:
                print('[STEP START]', name, value, flush=True)
                if kind == 'arm':
                    self.target_arm(value)
                if kind == 'grip':
                    self.grip = value
            self.frames += 1
            reached = self.drive()
            if kind == 'arm':
                done = reached
            elif kind == 'grip':
                done = self.frames >= GRIP_FRAMES
            else:
                done = self.frames >= value
            if not done:
                if self.frames > 2400:
                    self.fail(f'{name} 도달 시간 초과')
                return
            p = self.position()
            print('[STEP]', name, '완료 | rack XYZ=', p.round(4), flush=True)
            if name in ('CHECK_PICK', 'CHECK_TRANSFER') and p[2] < self.initial_rack[2] + LIFT_MIN:
                self.fail(f'{name}: 랙 상승 높이 부족/이탈 가능성')
                return
            if name == 'CHECK_PLACE':
                xy = np.linalg.norm(p[:2]-self.place[:2])
                z = abs(p[2]-self.place[2])
                if xy > PLACE_XY_TOL or z > PLACE_Z_TOL:
                    self.fail(f'적재 오차 XY={xy:.4f}m Z={z:.4f}m')
                    return
                print(f'[DONE] 검체 랙 적재 위치 검증 성공 | XY={xy:.4f}m Z={z:.4f}m', flush=True)
                print('[DONE] 랙의 자세 및 검체관 충돌은 화면으로 추가 확인. HOME 복귀는 안전 경로 확인 후 수동 goto HOME.', flush=True)
            self.index += 1
            self.frames = self.stable = 0
            if self.index == len(self.steps):
                self.auto = False
        else:
            reached = self.drive()
            if self.manual_grip_frames > 0:
                self.manual_grip_frames -= 1
            if self.manual_wait and reached:
                self.manual_wait = False
                print('[ARRIVED] 관절 도착', self.joints().round(2), flush=True)

    def handle(self, line):
        words = line.split()
        cmd = words[0].lower()
        if cmd == 'quit':
            return False
        if cmd == 'help':
            print(HELP, flush=True)
        elif cmd == 'status':
            self.status()
        elif cmd == 'poses':
            for name in POSE_NAMES:
                print(name, self.poses.get(name, '미저장'), flush=True)
        elif cmd == 'abort':
            self.fail('사용자 중단')
            # Pause 후 다시 Play할 때 이전 목표로 움직이지 않도록 현재 자세 유지.
            self.command = self.target = self.joints().copy()
            self.grip = None
        elif cmd == 'reset':
            self.world.reset()
            self.reset_state()
        elif self.auto:
            print('[BUSY] 자동 실행 중. abort 또는 완료 이후 입력.', flush=True)
        elif not self.world.is_playing():
            print('[WAIT] GUI Play 또는 reset 먼저 실행.', flush=True)
        elif cmd in ('set', 'j', 'goto'):
            if cmd == 'set':
                p = list(map(float, words[1:]))
            elif cmd == 'j':
                i = int(words[1]) - 1
                if not 0 <= i < 6:
                    raise ValueError('관절 번호 1~6')
                p = self.target.copy()
                p[i] += float(words[2])
            else:
                p = self.poses[words[1].upper()]
            self.target_arm(p)
            self.manual_wait = True
        elif cmd in ('open', 'close'):
            self.grip = cmd
            self.manual_grip_frames = GRIP_FRAMES
        elif cmd == 'save':
            name = words[1].upper()
            if name not in POSE_NAMES:
                raise ValueError(f'가능한 이름: {POSE_NAMES}')
            if self.manual_wait or self.manual_grip_frames:
                raise ValueError('관절/그리퍼 이동 완료 후 저장하세요.')
            self.poses[name] = self.joints().copy()
            args.poses.parent.mkdir(parents=True, exist_ok=True)
            args.poses.write_text(json.dumps({k:v.tolist() for k,v in self.poses.items()}, indent=2), encoding='utf-8')
            print('[SAVE]', name, self.poses[name].round(2), '|', args.poses, flush=True)
        elif cmd == 'run':
            self.begin()
        else:
            print('[COMMAND] 알 수 없는 명령. help 입력.', flush=True)
        return True


def main():
    from pxr import Usd, UsdGeom, UsdPhysics
    if not omni.usd.get_context().open_stage(str(args.usd.expanduser().resolve())):
        raise RuntimeError('USD 장면 열기 실패')
    app.update()
    for _ in range(1200):
        if not is_stage_loading():
            break
        app.update()
    else:
        raise RuntimeError('USD 로딩 시간 초과')
    stage = omni.usd.get_context().get_stage()
    for path in (ROBOT, GRIPPER, RACK, ROOT+'/PickTable/Top', ROOT+'/PlaceTable/Top'):
        if not stage.GetPrimAtPath(path).IsValid():
            raise RuntimeError(f'Prim 누락: {path}. 환경 구성 및 USD 저장 확인.')
    if not stage.GetPrimAtPath(RACK).HasAPI(UsdPhysics.RigidBodyAPI):
        raise RuntimeError('랙 Rigid Body 누락')
    # 책상 중심 및 높이를 실제 USD에서 읽는다.
    bbox = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render])
    bounds = bbox.ComputeWorldBound(stage.GetPrimAtPath(ROOT+'/PlaceTable/Top')).ComputeAlignedRange()
    center = bounds.GetMidpoint()
    table_top = float(bounds.GetMax()[2])
    print('[TARGET] Place XY=', (center[0],center[1]), 'table top=', table_top, flush=True)
    # 원본 파일은 보존하고 현재 세션에서 기존 ROS 그래프만 비활성화.
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        graph = stage.GetPrimAtPath('/World/Graph')
        if graph.IsValid() and graph.IsActive():
            graph.SetActive(False)
    world = World(stage_units_in_meters=1.0, physics_dt=1/120, rendering_dt=1/60)
    gripper = ParallelGripper(end_effector_prim_path=GRIPPER, joint_prim_names=['finger_joint'],
                              joint_opened_positions=np.array([0.]), joint_closed_positions=np.array([1.]), use_mimic_joints=True)
    robot = world.scene.add(SingleManipulator(prim_path=ROBOT, name='m0609', end_effector_prim_path=GRIPPER, gripper=gripper))
    rack = world.scene.add(SingleRigidPrim(prim_path=RACK, name='specimen_rack'))
    world.reset()
    ctl = Controller(world, robot, rack, (center[0],center[1]), table_top)
    commands = queue.Queue()
    threading.Thread(target=read_commands, args=(commands,), daemon=True).start()
    print(HELP, flush=True)
    stopped = False
    while app.is_running():
        world.step(render=True)
        if world.is_stopped():
            stopped = True
        elif world.is_playing() and stopped:
            world.reset()
            ctl.reset_state()
            stopped = False
        # 명령은 메인 스레드에서 처리
        while not commands.empty():
            line = commands.get_nowait()
            try:
                if not ctl.handle(line):
                    return
                if line.split()[0].lower() == 'reset':
                    stopped = False
            except (ValueError, KeyError, IndexError) as exc:
                print('[INPUT ERROR]', exc, flush=True)
        if world.is_playing():
            ctl.update()


try:
    main()
finally:
    app.close()
