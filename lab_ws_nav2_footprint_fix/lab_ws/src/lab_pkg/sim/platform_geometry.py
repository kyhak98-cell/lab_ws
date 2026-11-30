"""Geometry generator: plain Python, no Isaac dependencies. Units: m, kg."""
from pathlib import Path
import math

DECK_X = 0.450  # fore/aft
DECK_Y = 0.350  # left/right
DECK_Z = 0.750  # TOP of rubber pad, measured from floor
DEFAULT_MOUNT_Z = 0.260  # concept only; measure actual mounting surface
PLATFORM_MASS = 4.323  # engineering estimate, excludes payload
GUIDE_TOP = 0.795


def parts(mount=DEFAULT_MOUNT_Z):
    if not 0.05 <= mount <= 0.64:
        raise ValueError('mount must be 0.05..0.64 m above floor')
    p = []
    def box(n,c,s,mat='Metal',angle=0):
        p.append(dict(name=n,center=c,size=s,mat=mat,kind='Cube',axis='Y',angle=angle,volume=math.prod(s)))
    def cyl(n,c,r,h,axis='Z',mat='Metal'):
        p.append(dict(name=n,center=c,size=(2*r,2*r,h),mat=mat,kind='Cylinder',axis=axis,angle=0,volume=math.pi*r*r*h))
    # pad top is exactly 0.750; solid deck top is 0.745
    box('DeckPlate',(0,0,.735),(DECK_X,DECK_Y,.020))
    box('AntiSlipPad',(0,0,.7475),(DECK_X-.002,DECK_Y-.002,.005),'Rubber')
    # four feet and four uprights; no solid bottom plate blocking sensors
    post_low=mount+.012
    post_high=.725
    for i,x in enumerate((-.155,.155)):
        for j,y in enumerate((-.130,.130)):
            key=f'{i}_{j}'
            box('Foot_'+key,(x,y,mount+.006),(.048,.048,.012),'Dark')
            box('Post_'+key,(x,y,(post_low+post_high)/2),(.026,.026,post_high-post_low))
    # side X braces, thin strips in X/Z plane, slightly offset to avoid overlap
    z0=post_low+.035; z1=post_high-.035
    dx=.310; dz=z1-z0
    for side,y in enumerate((-.130,.130)):
        for k,sgn in enumerate((1,-1)):
            box(f'CrossBrace_{side}_{k}',(0,y+(.008 if k==0 else -.008),(z0+z1)/2),(.014,.010,math.hypot(dx,dz)),angle=sgn*math.degrees(math.atan2(dx,dz)))
    # Four low lips stop rack feet from slipping under the raised rails.
    for i,y in enumerate((-.169,.169)):
        box(f'LongLip_{i}',(0,y,.756),(DECK_X,.012,.012),'Dark')
    for i,x in enumerate((-DECK_X/2+.006,DECK_X/2-.006)):
        box(f'ShortLip_{i}',(x,0,.756),(.012,.326,.012),'Dark')
    # four sides, rail outer edge inside 450x350 footprint
    r=.006; gx=DECK_X/2-r; gy=.169; gz=GUIDE_TOP-r
    for i,y in enumerate((-gy,gy)):
        cyl(f'LongRail_{i}',(0,y,gz),r,2*gx,'X')
    for i,x in enumerate((-gx,gx)):
        cyl(f'ShortRail_{i}',(x,0,gz),r,2*gy,'Y')
    for i,x in enumerate((-gx,gx)):
        for j,y in enumerate((-gy,gy)):
            cyl(f'GuidePost_{i}_{j}',(x,y,(DECK_Z+gz)/2),r,gz-DECK_Z)
    # Distribute estimated mass by volume and relative material density.
    weights=[q['volume']*(1100 if q['mat']=='Rubber' else 2700) for q in p]
    for q,w in zip(p,weights): q['mass']=PLATFORM_MASS*w/sum(weights)
    return p


def vec(v): return '('+', '.join(f'{x:.9g}' for x in v)+')'


def write_asset(path,mount=DEFAULT_MOUNT_Z):
    p=parts(mount)
    s=['#usda 1.0','(', '    defaultPrim = "SpecimenDeck"','    metersPerUnit = 1','    kilogramsPerUnit = 1','    upAxis = "Z"',')','', 'def Xform "SpecimenDeck"','{',f'    custom double deckHeightMeters = {DECK_Z}',f'    custom double mountingHeightMeters = {mount}',f'    custom double nominalMassKg = {PLATFORM_MASS}', '    def Scope "Materials"','    {']
    for n,col,metal,fric in [('Metal',(.55,.61,.67),.75,(.4,.3)),('Dark',(.16,.19,.22),.1,(.5,.4)),('Rubber',(.045,.055,.065),0,(.7,.5))]:
        s += [f'        def Material "{n}" ( prepend apiSchemas = ["PhysicsMaterialAPI"] )','        {',f'            float physics:staticFriction = {fric[0]}',f'            float physics:dynamicFriction = {fric[1]}','            float physics:restitution = 0',f'            token outputs:surface.connect = </SpecimenDeck/Materials/{n}/Shader.outputs:surface>','            def Shader "Shader"','            {','                uniform token info:id = "UsdPreviewSurface"',f'                color3f inputs:diffuseColor = {vec(col)}',f'                float inputs:metallic = {metal}','                float inputs:roughness = 0.48','                token outputs:surface','            }','        }']
    s += ['    }']
    for q in p:
        n,kind=q['name'],q['kind']; mat=q['mat']
        s += [f'    def {kind} "{n}" ( prepend apiSchemas = ["PhysicsCollisionAPI", "PhysicsMassAPI", "MaterialBindingAPI"] )','    {','        bool physics:collisionEnabled = true',f'        float physics:mass = {q["mass"]:.9g}',f'        rel material:binding = </SpecimenDeck/Materials/{mat}>',f'        rel material:binding:physics = </SpecimenDeck/Materials/{mat}> ( bindMaterialAs = "strongerThanDescendants" )',f'        double3 xformOp:translate = {vec(q["center"])}']
        if kind=='Cube':
            s += ['        double size = 1', f'        double3 xformOp:scale = {vec(q["size"])}']
            if q['angle']:
                s += [f'        double xformOp:rotateY = {q["angle"]:.9g}', '        uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:rotateY", "xformOp:scale"]']
            else: s += ['        uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:scale"]']
        else:
            s += [f'        uniform token axis = "{q["axis"]}"',f'        double radius = {q["size"][0]/2:.9g}',f'        double height = {q["size"][2]:.9g}', '        uniform token[] xformOpOrder = ["xformOp:translate"]']
        s += ['    }']
    s += ['}','']
    Path(path).write_text('\n'.join(s),encoding='utf-8')
    return p

if __name__=='__main__':
    write_asset(Path(__file__).with_name('specimen_deck.usda'))
