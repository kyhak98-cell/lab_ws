import math
import numpy as np

N = 16


def ring(center, a, b, rx, ry):
    return [center + a * (rx * math.sin(2*math.pi*i/N)) +
            b * (ry * math.cos(2*math.pi*i/N)) for i in range(N)]


def tube_faces(nrings):
    return [(j*N+i, j*N+(i+1)%N, (j+1)*N+(i+1)%N, (j+1)*N+i)
            for j in range(nrings-1) for i in range(N)]


def unit(v):
    n = np.linalg.norm(v)
    if n < 1e-8:
        raise ValueError('degenerate coat joint direction')
    return v/n


def sleeve(shoulder, elbow, wrist, radius):
    upper, lower = unit(elbow-shoulder), unit(wrist-elbow)
    axis = unit(upper+lower) if np.linalg.norm(upper+lower)>1e-6 else upper
    out = []
    for p, direction, r in [(shoulder-upper*.025, upper, radius),
                             (elbow, axis, radius*.83),
                             (wrist-lower*.018, lower, radius*.67)]:
        ref = np.array([1.,0.,0.]) if abs(direction[0])<.85 else np.array([0.,1.,0.])
        a = unit(np.cross(direction, ref))
        b = unit(np.cross(direction, a))
        out.extend(ring(p,a,b,r,r))
    return out


def coat_geometry(j):
    j = {k:np.asarray(v,dtype=float) for k,v in j.items()}
    if not all(v.shape==(3,) and np.isfinite(v).all() for v in j.values()):
        raise ValueError('invalid coat joint positions')
    shoulders = (j['left_arm']+j['right_arm'])/2
    hips = (j['left_thigh']+j['right_thigh'])/2
    knees = (j['left_shin']+j['right_shin'])/2
    span = np.linalg.norm(j['left_arm']-j['right_arm'])
    torso = shoulders[2]-hips[2]
    if not (.18 < span < .75 and .18 < torso < .85):
        raise ValueError(f'unexpected coat fit: shoulder span={span:.3f}, torso={torso:.3f}m')
    width = max(.245, span/2+.075)
    depth = max(.155, span*.45)
    hem = np.array([hips[0], (hips[1]+knees[1])/2, min(hips[2]-.16,knees[2]+.12)])
    neck = shoulders + np.array([0.,0.,.075])
    top = shoulders + np.array([0.,0.,.025])
    waist = .42*shoulders+.58*hips
    waist[2] += .04
    x,y = np.array([1.,0.,0.]), np.array([0.,1.,0.])
    stations = [(neck,.10,.105),(top,width,depth),(waist,width*.89,depth*.91),
                (hips,width*.96,depth),(hem,width*1.06,depth*1.25)]
    body = [p for c,rx,ry in stations for p in ring(c,x,y,rx,ry)]
    faces = tube_faces(len(stations))
    for side in ('left','right'):
        start=len(body)
        body.extend(sleeve(j[side+'_arm'],j[side+'_forearm'],j[side+'_hand'],max(.075,span*.20)))
        faces.extend(tuple(start+i for i in f) for f in tube_faces(3))
    trim = []
    for c,rx,ry in stations[1:]:
        center=c+np.array([0.,ry+.004,0.])
        trim.extend([center-x*.007,center+x*.007])
    trim_faces=[(2*i,2*i+1,2*i+3,2*i+2) for i in range(3)]
    lapel=[]
    for sign in (-1,1):
        lapel.extend([top+np.array([sign*.12,depth*.90+.010,-.01]),
                      top+np.array([sign*.035,depth+.012,-.015]),
                      waist+np.array([sign*.012,depth*.91+.012,.09])])
    return {'Coat':(body,faces),'FrontSeam':(trim,trim_faces),'Lapels':(lapel,[(0,1,2),(3,4,5)])}


class LabCoat:
    def __init__(self, stage, path):
        from pxr import UsdGeom, UsdShade, Gf, Sdf
        self.stage,self.path=stage,path
        self.meshes={}
        self.topologies={}
        self.Gf=Gf
        UsdGeom.Xform.Define(stage,path)
        for name,color in [('Coat',(.94,.94,.94)),('FrontSeam',(.62,.64,.66)),('Lapels',(.99,.99,.99))]:
            mesh=UsdGeom.Mesh.Define(stage,path.AppendChild(name))
            mesh.CreateSubdivisionSchemeAttr().Set(UsdGeom.Tokens.none)
            mesh.CreateDoubleSidedAttr().Set(True)
            mesh.CreateDisplayColorAttr().Set([Gf.Vec3f(*color)])
            mat=UsdShade.Material.Define(stage,path.AppendChild(name+'Material'))
            shader=UsdShade.Shader.Define(stage,mat.GetPath().AppendChild('PreviewSurface'))
            shader.CreateIdAttr('UsdPreviewSurface')
            shader.CreateInput('diffuseColor',Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color))
            shader.CreateInput('roughness',Sdf.ValueTypeNames.Float).Set(.82)
            mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(),'surface')
            UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(mat)
            self.meshes[name]=mesh

    def update(self, joints):
        data=coat_geometry(joints)
        for name,(points,faces) in data.items():
            mesh=self.meshes[name]
            if name not in self.topologies:
                mesh.CreateFaceVertexCountsAttr().Set([len(f) for f in faces])
                mesh.CreateFaceVertexIndicesAttr().Set([i for f in faces for i in f])
                self.topologies[name]=True
            mesh.GetPointsAttr().Set([self.Gf.Vec3f(*map(float,p)) for p in points])
            lo,hi=np.min(points,axis=0),np.max(points,axis=0)
            mesh.CreateExtentAttr().Set([self.Gf.Vec3f(*map(float,lo)),self.Gf.Vec3f(*map(float,hi))])
