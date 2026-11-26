"""Isaac Sim 5.1 Script Editor: 검체 랙 운반 실습 장면 구성.
기존 M0609 장면을 Stop 상태로 열고, 원본과 다른 파일명으로 Save As 한 뒤 실행.
이 스크립트는 책상/랙/물리 속성만 만든다. 로봇 관절은 움직이지 않는다.
랙의 하단 박스 Collider는 초기 파지 시험용 근사 형상이다.
"""
from pathlib import Path
from math import sin, cos, radians
import omni.usd
import omni.timeline
from pxr import Gf, Usd, UsdGeom, UsdPhysics, UsdShade

# ===== 사용자 설정 =====
RACK_USD = Path(__file__).resolve().parents[2] / 'assets/specimen_rack/Large+Tube+and+Rack.usd'
ROBOT_PATH = '/World/m0609_rg2_d455'
ROOT = '/World/SpecimenTransfer'
TABLE_TOP = 0.70         # 바닥 기준 책상 상판 높이 (m)
TABLE_SIZE = (0.36, 0.28, 0.04)  # X, Y, 두께 (m)
RADIUS = 0.45            # 로봇 원점 기준 Pick/Place 수평 반경 (m)
PICK_ANGLE = -60.0
PLACE_ANGLE = 60.0
TARGET_LENGTH = 0.14    # 초기 시험용 최대 수평 길이 (m), 실제 랙 규격 아님
RACK_YAW = 0.0          # Z축 회전; 파지 방향 확인 후 변경
RACK_MASS = 0.30        # 시험용 가정 (kg)
PROXY_HEIGHT = 0.04     # 하단 랙 본체 Collider 높이의 초기 추정 (m)
DISABLE_OLD_ROS_GRAPHS = True  # 이번 독립 물리 시험은 ROS 통신 불필요


def xy(angle):
    a = radians(angle)
    return RADIUS*cos(a), RADIUS*sin(a)


def box(stage, path, center, size, color, collision=True):
    """단위 Cube를 원하는 치수로 스케일; rigid body가 없으면 정적 Collider."""
    cube = UsdGeom.Cube.Define(stage, path)
    cube.CreateSizeAttr(1.0)
    cube.CreateDisplayColorAttr([Gf.Vec3f(*color)])
    xf = UsdGeom.Xformable(cube.GetPrim())
    xf.AddTranslateOp().Set(Gf.Vec3d(*center))
    xf.AddScaleOp().Set(Gf.Vec3f(*size))
    if collision:
        UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
    return cube.GetPrim()


def table(stage, name, center, color):
    """상판과 다리 4개: 모두 정적 Collider."""
    path = ROOT + '/' + name
    UsdGeom.Xform.Define(stage, path)
    x, y = center
    w, d, t = TABLE_SIZE
    box(stage, path+'/Top', (x, y, TABLE_TOP-t/2), (w,d,t), color)
    h = TABLE_TOP-t
    for i, (dx, dy) in enumerate([(a,b) for a in (-1,1) for b in (-1,1)]):
        box(stage, path+f'/Leg_{i+1}',
            (x+dx*(w/2-.035), y+dy*(d/2-.035), h/2),
            (.035,.035,h), (.28,.30,.33))


def deactivate(stage, path):
    prim = stage.GetPrimAtPath(path)
    if prim.IsValid() and prim.IsActive():
        prim.SetActive(False)
        print('[OFF]', path)


def main():
    # 물리가 진행 중인 장면의 토폴로지를 변경하지 않는다.
    timeline = omni.timeline.get_timeline_interface()
    if not timeline.is_stopped():
        raise RuntimeError('먼저 Stop 버튼을 눌러 물리를 완전히 정지하세요.')
    stage = omni.usd.get_context().get_stage()
    if stage is None or not stage.GetPrimAtPath(ROBOT_PATH).IsValid():
        raise RuntimeError('기존 M0609 로봇 USD 장면을 먼저 열어주세요.')
    if UsdGeom.GetStageUpAxis(stage) != UsdGeom.Tokens.z or abs(UsdGeom.GetStageMetersPerUnit(stage)-1.0) > 1e-6:
        raise RuntimeError('대상 Stage가 Z-up / meter 단위인지 확인하세요.')
    path = RACK_USD.expanduser().resolve()
    if not path.is_file():
        raise FileNotFoundError(f'RACK_USD 설정을 실제 파일 경로로 수정하세요: {path}')
    source = Usd.Stage.Open(str(path))
    if source is None:
        raise RuntimeError(f'랙 USD 열기 실패: {path}')
    src_root = source.GetDefaultPrim()
    if not src_root.IsValid():
        roots = list(source.GetPseudoRoot().GetChildren())
        if len(roots) != 1:
            raise RuntimeError('원본 USD의 defaultPrim 또는 사용할 루트 Prim을 지정해야 합니다.')
        src_root = roots[0]
    up = UsdGeom.GetStageUpAxis(source)
    print('[SOURCE]', path, 'root=', src_root.GetPath(), 'upAxis=', up,
          'metersPerUnit=', UsdGeom.GetStageMetersPerUnit(source))

    # 이전 실행에서 만든 그룹만 제거해 재실행 가능하게 한다.
    with Usd.EditContext(stage, stage.GetRootLayer()):
        if stage.GetPrimAtPath(ROOT).IsValid():
            stage.RemovePrim(ROOT)
        UsdGeom.Xform.Define(stage, ROOT)
        # 사용자 원본 장면의 큐브는 이번 랙 운반에 불필요.
        for old in ('/World/red/Cube','/World/red_block/Cube'):
            deactivate(stage, old)
        if DISABLE_OLD_ROS_GRAPHS:
            deactivate(stage, '/World/Graph')
        else:
            deactivate(stage, '/World/Graph/ROS_Odometry')
        if not any(p.IsA(UsdPhysics.Scene) for p in stage.Traverse()):
            phys = UsdPhysics.Scene.Define(stage, ROOT+'/PhysicsScene')
            phys.CreateGravityDirectionAttr(Gf.Vec3f(0,0,-1))
            phys.CreateGravityMagnitudeAttr(9.81)

        pick = xy(PICK_ANGLE)
        place = xy(PLACE_ANGLE)
        table(stage, 'PickTable', pick, (.60,.70,.79))
        table(stage, 'PlaceTable', place, (.60,.76,.65))
        # 적재 구역 표식은 시각 요소만 사용 (물리 충돌 없음).
        px, py = place
        for i, (dx,dy,sx,sy) in enumerate([(0,.083,.17,.005),(0,-.083,.17,.005),(.083,0,.005,.17),(-.083,0,.005,.17)]):
            box(stage, ROOT+f'/PlaceMark_{i}', (px+dx,py+dy,TABLE_TOP+.001),
                (sx,sy,.001), (.12,.47,.24), collision=False)

        # 랙의 최상위 Xform이 하나의 동적 강체. 하위 USD는 시각 모델.
        root_path = ROOT+'/Rack'
        rack = UsdGeom.Xform.Define(stage, root_path)
        norm = UsdGeom.Xform.Define(stage, root_path+'/Normalize')
        axis = UsdGeom.Xform.Define(stage, root_path+'/Normalize/Axis')
        if up == UsdGeom.Tokens.y:
            axis.AddRotateXOp().Set(90.0)  # Y-up 모델을 Z-up으로 변경
        elif up != UsdGeom.Tokens.z:
            raise RuntimeError(f'지원하지 않는 모델 Up-axis: {up}')
        asset = UsdGeom.Xform.Define(stage, root_path+'/Normalize/Axis/Asset').GetPrim()
        if not asset.GetReferences().AddReference(str(path), src_root.GetPath()):
            raise RuntimeError('검체 랙 Reference 추가 실패')

        # 기존 모델에 물리 속성이 있으면 중첩 강체/Collider 방지 위해 검토 요청.
        physics_prims = [str(p.GetPath()) for p in Usd.PrimRange(asset, Usd.TraverseInstanceProxies())
                         if p.HasAPI(UsdPhysics.RigidBodyAPI) or p.HasAPI(UsdPhysics.CollisionAPI)]
        if physics_prims:
            raise RuntimeError(f'원본 모델의 기존 물리 속성부터 확인 필요: {physics_prims}')
        meshes = [str(p.GetPath()) for p in Usd.PrimRange(asset, Usd.TraverseInstanceProxies()) if p.IsA(UsdGeom.Mesh)]
        print('[MESH] 개수:', len(meshes))
        for m in meshes[:40]: print('  ', m)

        # OBJ의 단위/원점이 불명확하므로 실제 geometry bounds를 측정해 초기 크기로 정규화.
        cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render, UsdGeom.Tokens.proxy])
        bounds = cache.ComputeWorldBound(asset).ComputeAlignedRange()
        if bounds.IsEmpty():
            raise RuntimeError('모델 bounds가 비어 있습니다. 원본 USD 및 참조를 확인하세요.')
        lo, hi = bounds.GetMin(), bounds.GetMax()
        raw = [hi[i]-lo[i] for i in range(3)]
        if min(raw) <= 1e-9:
            raise RuntimeError(f'모델 치수 오류: {raw}')
        s = TARGET_LENGTH / max(raw[0], raw[1])
        dims = [v*s for v in raw]
        # Rack 원점을 수평 중심 및 바닥으로 이동한다.
        norm.AddTranslateOp().Set(Gf.Vec3d(-(lo[0]+hi[0])*s/2, -(lo[1]+hi[1])*s/2, -lo[2]*s))
        norm.AddScaleOp().Set(Gf.Vec3f(s,s,s))
        rack.AddTranslateOp().Set(Gf.Vec3d(*pick,TABLE_TOP+.002))
        rack.AddRotateZOp().Set(RACK_YAW)
        print('[DIM] 원본 stage bounds:', [round(v,6) for v in raw])
        print('[DIM] 정규화 랙 XYZ (mm):', [round(v*1000,2) for v in dims])
        print('[DIM] 정규화 배율:', s)

        # 첫 물리 시험용: 랙의 낮은 본체만 하나의 단순 박스 Collider로 근사한다.
        # 실제 랙 벽 위치/높이와 다르면 반드시 크기를 수정할 것.
        h = min(PROXY_HEIGHT,dims[2])
        proxy = box(stage, root_path+'/RackBodyCollider', (0,0,h/2),
                    (dims[0],dims[1],h), (.3,.5,.7))
        UsdGeom.Imageable(proxy).MakeInvisible()  # 표시만 숨김; Collider는 유지
        body = UsdPhysics.RigidBodyAPI.Apply(rack.GetPrim())
        body.CreateRigidBodyEnabledAttr(True)
        body.CreateKinematicEnabledAttr(False)
        UsdPhysics.MassAPI.Apply(rack.GetPrim()).CreateMassAttr(RACK_MASS)
        material = UsdShade.Material.Define(stage, ROOT+'/RackPhysicsMaterial')
        pm = UsdPhysics.MaterialAPI.Apply(material.GetPrim())
        pm.CreateStaticFrictionAttr(.8)
        pm.CreateDynamicFrictionAttr(.6)
        pm.CreateRestitutionAttr(0.0)
        UsdShade.MaterialBindingAPI.Apply(proxy).Bind(material, UsdShade.Tokens.weakerThanDescendants, 'physics')
        print('[PICK] XY=', tuple(round(v,4) for v in pick), 'table Z=', TABLE_TOP)
        print('[PLACE] XY=', tuple(round(v,4) for v in place), 'table Z=', TABLE_TOP)
        print('[COLLIDER] 하단 근사 박스 XYZ (mm):', [round(v*1000,2) for v in [dims[0],dims[1],h]])
        print('[READY] 장면 구성 완료. Play로 랙 낙하/안착 확인. 로봇 자동 이동은 아직 없음.')
        print('[SAVE] 원본이 아닌 새 실습 USD 파일에 저장하세요.')

main()
