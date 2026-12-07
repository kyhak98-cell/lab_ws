from pathlib import Path
import json
from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics, UsdShade, Vt

asset_dir = Path(__file__).resolve().parent
robot = asset_dir / 'M0609_2FG14_LTip.usd'
rack = asset_dir / 'loaded-blood-tube-rack.usda'
output = asset_dir / 'specimen_lab.usdc'
stage = Usd.Stage.CreateInMemory()
world = UsdGeom.Xform.Define(stage, '/World')
stage.SetDefaultPrim(world.GetPrim())
UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
UsdGeom.SetStageMetersPerUnit(stage, 1.0)
physics = UsdPhysics.Scene.Define(stage, '/World/PhysicsScene')
physics.CreateGravityDirectionAttr((0, 0, -1))
physics.CreateGravityMagnitudeAttr(9.81)
for path in ('Building','Equipment','Materials','Cameras','Lighting'):
    UsdGeom.Scope.Define(stage,f'/World/{path}')
palette = dict(floor=(.75,.80,.82), wall=(.73,.84,.87), white=(.92,.95,.95),
               dark=(.09,.17,.24), steel=(.30,.44,.51), teal=(.13,.51,.53),
               cyan=(.06,.68,.82), gold=(.95,.63,.10), pale=(.62,.77,.78),
               violet=(.47,.31,.67), green=(.22,.64,.43))
materials = {}
for name,color in palette.items():
    path = '/World/Materials/'+name
    mat = UsdShade.Material.Define(stage,path)
    shader = UsdShade.Shader.Define(stage,path+'/Surface')
    shader.CreateIdAttr('UsdPreviewSurface')
    shader.CreateInput('diffuseColor',Sdf.ValueTypeNames.Color3f).Set(color)
    shader.CreateInput('roughness',Sdf.ValueTypeNames.Float).Set(.58)
    mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(),'surface')
    materials[name] = mat

def group(parent,name,xyz=None):
    result=UsdGeom.Xform.Define(stage,f'{parent}/{name}')
    if xyz is not None:
        result.AddTranslateOp().Set(Gf.Vec3d(*xyz))
    return str(result.GetPath())

def box(parent,name,xy,z,size,finish='white',collision=False):
    prim=UsdGeom.Cube.Define(stage,f'{parent}/{name}')
    prim.CreateSizeAttr(1)
    prim.AddTranslateOp().Set(Gf.Vec3d(*xy,z))
    prim.AddScaleOp().Set(Gf.Vec3f(*size))
    prim.CreateDisplayColorAttr([palette[finish]])
    UsdShade.MaterialBindingAPI.Apply(prim.GetPrim()).Bind(materials[finish])
    if collision:
        UsdPhysics.CollisionAPI.Apply(prim.GetPrim())
    return prim

building='/World/Building'
equipment='/World/Equipment'
box(building,'Floor',(6.3,4.2),-.08,(12.6,8.4,.16),'floor',True)
def wall(name,x1,y1,x2,y2):
    dx,dy=abs(x2-x1),abs(y2-y1)
    width=min(dx or 1e9,dy or 1e9,.12)
    return box(building,name,((x1+x2)/2,(y1+y2)/2),1.20,(dx or width,dy or width,2.4),'wall',True)
for args in [
    ('South',0,-.06,12.6,-.06),('North',0,8.46,12.6,8.46),
    ('West',-.06,0,-.06,8.4),('East',12.66,0,12.66,8.4),
    ('IntakeNorth',0,3.46,2.92,3.46),('IntakeEastLower',2.86,0,2.86,.67),
    ('IntakeEastUpper',2.86,1.97,2.86,3.40),
    ('LabAB',9.30,5.60,12.6,5.60),('LabBC',9.30,2.80,12.6,2.80),
    ('MonitorStorage',2.80,5.85,2.80,8.40),('StorageCharging',5.35,5.85,5.35,8.40),
    ('ChargingEast',7.55,5.85,7.55,8.40),
    ('MonitorFrontLeft',0,5.85,.72,5.85),('MonitorFrontRight',1.95,5.85,2.80,5.85),
    ('StorageFrontLeft',2.80,5.85,3.10,5.85),('StorageFrontRight',4.45,5.85,5.35,5.85),
]:
    wall(*args)
for i,cy in enumerate((1.40,4.20,7.00)):
    wall(f'LabWestSouth{i}',9.24,cy-1.40,9.24,cy-.70)
    wall(f'LabWestNorth{i}',9.24,cy+.70,9.24,cy+1.40)

def desk(parent,name,x,y,w,d,h=.75,finish='white'):
    g=group(parent,name,(x,y,0))
    box(g,'Worktop',(0,0),h-.025,(w,d,.05),finish,True)
    for i,(sx,sy) in enumerate([(-1,-1),(-1,1),(1,-1),(1,1)]):
        box(g,f'Leg{i}',(sx*(w/2-.075),sy*(d/2-.075)),(h-.05)/2,
            (.065,.065,h-.05),'steel',True)
    return g
def monitor(parent,name,x,y,h):
    g=group(parent,name,(x,y,h))
    box(g,'Foot',(0,0),.022,(.24,.17,.044),'steel')
    box(g,'Neck',(0,.05),.14,(.055,.065,.23),'steel')
    box(g,'Display',(0,.055),.31,(.53,.07,.30),'dark')
    box(g,'Panel',(0,.014),.31,(.48,.012,.25),'cyan')
def dock(parent,name,x,y,w,d):
    g=group(parent,name,(x,y,0))
    for i in (-1,1):
        side='Positive' if i>0 else 'Negative'
        box(g,'StripeX'+side,(i*w/2,0),.004,(.034,d,.008),'gold')
        box(g,'StripeY'+side,(0,i*d/2),.004,(w,.034,.008),'gold')
    return g
def cart(parent,name,x,y,deck_height,deck_size=(.49,.34)):
    g=group(parent,name,(x,y,0))
    box(g,'AMRProxyBody',(0,0),.15,(.61,.43,.23),'dark',True)
    box(g,'CargoColumn',(0,0),(.26+deck_height-.045)/2,(.30,.29,deck_height-.305),'steel',True)
    box(g,'CargoDeck',(0,0),deck_height-.0225,(*deck_size,.045),'pale',True)
    for sy in (-1,1):
        for sx in (-1,1):
            box(g,('Front' if sx>0 else 'Rear')+('L' if sy>0 else 'R'),
                (sx*.20,sy*.207),.076,(.13,.055,.15),'dark')
    box(g,'StatusLight',(.305,0),.19,(.012,.19,.024),'cyan')
    return g

intake=group(equipment,'SpecimenIntakeAndInspection')
desk(intake,'SharedTable',.58,2.14,.50,1.60)
for name,y,d,col in [('Intake',1.665,.65,'pale'),('Handoff',2.29,.60,'gold'),('Inspection',2.765,.35,'teal')]:
    box(intake,name+'Zone',(.58,y),.753,(.472,d-.026,.006),col)
intake_prim=stage.GetPrimAtPath(intake)
intake_prim.SetDisplayName('검체 접수 및 검수 스테이션')
intake_prim.CreateAttribute('layout:handoffPoint',Sdf.ValueTypeNames.Point3d,custom=True).Set((.58,2.29,.75))
intake_prim.CreateAttribute('layout:amrLoadPoint',Sdf.ValueTypeNames.Point3d,custom=True).Set((1.44,1.40,.75))
for i,y in enumerate((1.9725,2.6075),1):
    g=group(intake,f'ArmStation{i}',(1.09,y,0))
    box(g,'AnchorPlate',(0,0),.029,(.38,.38,.058),'dark',True)
    box(g,'Column',(0,0),.48,(.24,.24,.844),'steel',True)
    box(g,'MountPlate',(0,0),.926,(.34,.34,.048),'teal',True)
    mount=group(g,'RobotMount',(0,0,.95))
    UsdGeom.Xformable(stage.GetPrimAtPath(mount)).AddRotateZOp().Set(180)
    robot_path=group(mount,'M0609_2FG14')
    stage.GetPrimAtPath(robot_path).GetReferences().AddReference(str(robot))
dock(intake,'IntakeDock',1.44,1.34,.87,.78)
cart(intake,'IntakeAMR_Proxy',1.44,1.40,.75,deck_size=(.35,.40))
sample=group(intake,'SampleRack',(.52,1.625,.7501))
stage.GetPrimAtPath(sample).GetReferences().AddReference(str(rack))

monitoring=group(equipment,'Monitoring')
desk(monitoring,'Console',1.40,7.82,2.1,.66)
for i,x in enumerate((.86,1.94)):
    monitor(monitoring,f'Screen{i}',x,7.91,.75)
    box(monitoring,f'ConsoleSeat{i}',(x,7.13),.22,(.45,.44,.44),'steel',True)
storage=group(equipment,'SpecimenStorage')
for i,x in enumerate((3.25,4.03,4.81)):
    g=group(storage,f'Shelf{i}',(x,8.08,0))
    for j,h in enumerate((.11,.52,.93,1.34,1.76)):
        box(g,f'ShelfBoard{j}',(0,0),h,(.70,.49,.048),'steel',True)
    for j,side in enumerate((-.34,.34)):
        box(g,f'Side{j}',(side,0),.92,(.045,.49,1.81),'white',True)
    for j,xbin in enumerate((-.16,.16)):
        box(g,f'Bin{j}',(xbin,-.03),1.47,(.26,.31,.21),('violet','teal')[j])
charging=group(equipment,'AMRCharging')
for i,x in enumerate((5.95,6.93)):
    dock(charging,f'ChargeBay{i}',x,7.43,.76,1.15)
    box(charging,f'Charger{i}',(x,8.13),.205,(.52,.25,.41),'dark',True)
    box(charging,f'ChargeLED{i}',(x,8.0),.30,(.19,.014,.041),'green')
cart(charging,'ChargingAMR_Proxy',5.95,7.44,.30)

for name,cy in zip(('LabC','LabB','LabA'),(1.4,4.2,7.0)):
    lab=group(equipment,name)
    desk(lab,'LabBench',11.94,cy,.79,1.94,.86,'pale')
    box(lab,'Analyzer',(11.94,cy-.50),1.22,(.66,.77,.72),'white',True)
    box(lab,'AnalyzerLid',(11.93,cy-.50),1.58,(.50,.59,.045),'dark')
    monitor(lab,'AnalyzerTerminal',11.82,cy+.54,.86)
    box(lab,'TransferShelf',(10.02,cy+.91),.38,(.74,.44,.76),'teal',True)

mark=group(building,'AMRRouteMarkings')
def dashes(name,x1,y1,x2,y2):
    length=abs(x2-x1)+abs(y2-y1)
    for i in range(int(length/.29)):
        t=(i*.29+.105)/length
        box(mark,f'{name}{i}',(x1+(x2-x1)*t,y1+(y2-y1)*t),.003,
            (.21,.038,.006) if y1==y2 else (.038,.21,.006),'cyan')
for route in [('IntakeOut',2.00,1.4,8.43,1.4),('LabTrunk',8.43,1.4,8.43,7.0),
              ('LabAIn',8.43,7.0,9.92,7.0),('LabBIn',8.43,4.2,9.92,4.2),
              ('LabCIn',8.43,1.4,9.92,1.4),('ChargeOut',5.95,6.76,5.95,4.20),
              ('ChargeLink',5.95,4.20,8.43,4.20)]:
    dashes(*route)

top=UsdGeom.Camera.Define(stage,'/World/Cameras/Top')
top.CreateProjectionAttr('orthographic')
top.CreateHorizontalApertureAttr(140)
top.CreateVerticalApertureAttr(96)
top.CreateClippingRangeAttr((.1,100))
top.AddTranslateOp().Set(Gf.Vec3d(6.3,4.2,20))
dome=UsdLux.DomeLight.Define(stage,'/World/Lighting/Ambient')
dome.CreateIntensityAttr(650)
sun=UsdLux.DistantLight.Define(stage,'/World/Lighting/Key')
sun.CreateIntensityAttr(1350)
sun.CreateAngleAttr(4)
sun.AddRotateXYZOp().Set(Gf.Vec3f(25,-20,-25))

for prim in stage.Traverse():
    if prim.GetPath().HasPrefix(Sdf.Path(intake+'/SampleRack')) and prim.HasAPI(UsdPhysics.RigidBodyAPI):
        assert prim.GetAttribute('physics:rigidBodyEnabled').Get() is not False
stage.Flatten().Export(str(output))
print(output)
