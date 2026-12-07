import math
import re
import os

ASSETS = {
    'Researcher_02': 'M_Medical_01',
    'Researcher_03': 'F_Medical_01',
}


def gait(t, speed, travel, wait):
    phase = max(0., t) % (2*travel + 2*wait)
    if phase < travel:
        u = phase
    elif travel + wait <= phase < 2*travel + wait:
        u = phase - travel - wait
    else:
        return 0., 0.
    stride = .45 + .30*min(speed, 1.)
    fade = min(1., u/.18, (travel-u)/.18)
    return 2*math.pi*u*speed/stride, fade*(.65+.35*min(speed, 1.))


def find_joint(joints, side, kind):
    aliases = {'thigh': ('upleg','upperleg','thigh','hip'),
               'shin': ('leg','lowerleg','shin','calf','knee'),
               'arm': ('upperarm','arm','shoulder'),
               'forearm': ('forearm','lowerarm','elbow'),
               'hand': ('hand','wrist')}
    names = []
    for i, path in enumerate(joints):
        leaf = str(path).split('/')[-1].split(':')[-1].lower()
        name = re.sub(r'[^a-z0-9]', '', leaf)
        for rank, a in enumerate(aliases[kind]):
            for s in (side, side[0]):
                if name.endswith(s+a) or name.endswith(a+s):
                    names.append((i, -rank, len(s)))
    if not names:
        return None
    names.sort(key=lambda n: (n[1], n[2]), reverse=True)
    return names[0][0]


class MedicalCharacter:
    def __init__(self, stage, visual, name):
        from pxr import Gf, Usd, UsdGeom, UsdPhysics, UsdSkel, Vt
        from isaacsim.storage.native import get_assets_root_path
        self.stage, self.visual = stage, visual
        self.old_children = list(visual.GetChildren())
        self.wrapper_path = visual.GetPath().AppendChild('MedicalCharacter')
        self.old_visibility = {}
        self.coat = None
        self.coat_path = visual.GetPath().AppendChild('WhiteLabCoat')
        self.Gf, self.Vt = Gf, Vt
        try:
            root = get_assets_root_path()
            if not root:
                raise RuntimeError('Isaac Sim asset root unavailable')
            model = ASSETS[name]
            default_url = f'{root.rstrip("/")}/Isaac/People/Characters/{model}/{model}.usd'
            url = os.environ.get('HOSPITAL_' + name.upper() + '_USD', default_url)
            source = Usd.Stage.Open(url)
            if not source or not source.GetDefaultPrim():
                raise RuntimeError('medical USD or its default prim not resolved: '+url)
            wrapper = UsdGeom.Xform.Define(stage, self.wrapper_path)
            imported = stage.DefinePrim(self.wrapper_path.AppendChild('Asset'))
            if not imported.GetReferences().AddReference(url):
                raise RuntimeError('character reference failed')
            stage.Load(imported.GetPath())
            for _ in range(8):
                instances = [p for p in Usd.PrimRange(imported) if p.IsInstance()]
                if not instances:
                    break
                for p in instances:
                    p.SetInstanceable(False)
            for p in list(Usd.PrimRange(imported)):
                if not p.IsActive():
                    continue
                for schema in (UsdPhysics.RigidBodyAPI, UsdPhysics.CollisionAPI, UsdPhysics.ArticulationRootAPI):
                    if p.HasAPI(schema):
                        p.RemoveAPI(schema)
                if p.IsA(UsdPhysics.Joint) or 'graph' in p.GetTypeName().lower():
                    p.SetActive(False)
                    continue
                for schema in p.GetAppliedSchemas():
                    if 'animationgraph' in schema.lower() or 'script' in schema.lower():
                        p.RemoveAppliedSchema(schema)
                xf = UsdGeom.Xformable(p)
                if xf and xf.GetResetXformStack():
                    xf.SetResetXformStack(False)
            skeletons = [p for p in Usd.PrimRange(imported) if p.IsA(UsdSkel.Skeleton)]
            if len(skeletons) != 1 or not any(p.IsA(UsdGeom.Mesh) for p in Usd.PrimRange(imported)):
                raise RuntimeError('expected a single skeleton with meshes')
            skel = UsdSkel.Skeleton(skeletons[0])
            self.joints = list(skel.GetJointsAttr().Get() or [])
            self.rest = list(skel.GetRestTransformsAttr().Get() or [])
            if not self.joints or len(self.rest) != len(self.joints):
                raise RuntimeError('missing skeleton rest transforms')
            index = {str(j): i for i,j in enumerate(self.joints)}
            self.parents = [index.get(str(j).rsplit('/',1)[0],-1) if '/' in str(j) else -1 for j in self.joints]
            if any(p >= i for i,p in enumerate(self.parents)):
                raise RuntimeError('invalid joint order')
            self.bones = {(s,k):find_joint(self.joints,s,k) for s in ('left','right') for k in ('thigh','shin','arm','forearm')}
            if any(i is None for i in self.bones.values()) or len(set(self.bones.values())) != 8:
                raise RuntimeError('unrecognized medical skeleton joints: '+str(self.joints))
            bound = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render]).ComputeRelativeBound(imported, wrapper.GetPrim()).ComputeAlignedBox()
            lo, hi = bound.GetMin(), bound.GetMax()
            height = hi[2]-lo[2]
            if bound.IsEmpty() or not math.isfinite(height) or height <= 0:
                raise RuntimeError('invalid character bounds')
            scale = 1.72/height
            common = UsdGeom.XformCommonAPI(wrapper)
            common.SetTranslate(Gf.Vec3d((lo[0]+hi[0])*.5*scale,(lo[1]+hi[1])*.5*scale,-lo[2]*scale))
            common.SetRotate(Gf.Vec3f(0,0,180))
            common.SetScale(Gf.Vec3f(scale,scale,scale))
            cache = UsdGeom.XformCache()
            inv = cache.GetLocalToWorldTransform(skel.GetPrim()).GetInverse()
            wrapper_world = cache.GetLocalToWorldTransform(visual)
            self.xaxis = inv.TransformDir(wrapper_world.TransformDir(Gf.Vec3d(1,0,0))).GetNormalized()
            self.down = inv.TransformDir(wrapper_world.TransformDir(Gf.Vec3d(0,0,-1))).GetNormalized()
            self.animation = UsdSkel.Animation.Define(stage, self.wrapper_path.AppendChild('RouteWalk'))
            self.animation.CreateJointsAttr().Set(Vt.TokenArray(self.joints))
            UsdSkel.BindingAPI.Apply(skel.GetPrim()).CreateAnimationSourceRel().SetTargets([self.animation.GetPath()])
            self.skel_to_visual = cache.GetLocalToWorldTransform(skel.GetPrim()) * wrapper_world.GetInverse()
            self.hand_bones = {side:find_joint(self.joints,side,'hand') for side in ('left','right')}
            self._pose(0.,0.)
            try:
                from researcher_labcoat import LabCoat
                self.coat = LabCoat(stage, self.coat_path)
                self._pose(0.,0.)
                if self.coat is not None:
                    print(f'[labcoat V10] {name}: white joint-following coat ready', flush=True)
            except Exception as exc:
                self._disable_coat(exc)
            for child in self.old_children:
                img = UsdGeom.Imageable(child)
                if img:
                    attr = img.GetVisibilityAttr()
                    self.old_visibility[str(child.GetPath())] = attr.Get()
                    img.MakeInvisible()
            print(f'[character V8] {name}: {url}, height=1.72m, visual-only rig ready', flush=True)
        except Exception:
            self.restore()
            raise

    def restore(self, remove=True):
        from pxr import UsdGeom
        coat = self.stage.GetPrimAtPath(self.coat_path)
        if coat:
            if remove:
                self.stage.RemovePrim(self.coat_path)
            else:
                UsdGeom.Imageable(coat).MakeInvisible()
        self.coat = None
        wrapper = self.stage.GetPrimAtPath(self.wrapper_path)
        if wrapper:
            if remove:
                self.stage.RemovePrim(self.wrapper_path)
            else:
                UsdGeom.Imageable(wrapper).MakeInvisible()
        for path, value in self.old_visibility.items():
            p = self.stage.GetPrimAtPath(path)
            if p:
                UsdGeom.Imageable(p).GetVisibilityAttr().Set(value or UsdGeom.Tokens.inherited)

    def _pose(self, phase, amp):
        Gf, Vt = self.Gf, self.Vt
        bone_by_index = {i:key for key,i in self.bones.items()}
        world, local = [], []
        for i, rest in enumerate(self.rest):
            parent = self.parents[i]
            parent_xf = world[parent] if parent >= 0 else Gf.Matrix4d(1.)
            g = Gf.Matrix4d(rest) * parent_xf
            key = bone_by_index.get(i)
            if key:
                side, kind = key
                sign = 1 if side == 'left' else -1
                swing = math.sin(phase)*sign*amp
                rot = None
                if kind == 'arm':
                    j = self.bones[(side,'forearm')]
                    offset = Gf.Matrix4d(self.rest[j])
                    while self.parents[j] != i and self.parents[j] >= 0:
                        j = self.parents[j]
                        offset = offset * self.rest[j]
                    if self.parents[j] == i:
                        direction = g.TransformDir(offset.ExtractTranslation()).GetNormalized()
                        if direction.GetLength() > .5:
                            rot = Gf.Rotation(direction, self.down)
                    angle = -15*swing
                elif kind == 'thigh':
                    angle = 20*swing
                elif kind == 'shin':
                    angle = 16*max(0.,-swing)
                else:
                    angle = -9*max(0.,swing)
                pivot = g.ExtractTranslation()
                if rot is not None:
                    g = g * Gf.Matrix4d(1.).SetRotate(rot)
                g = g * Gf.Matrix4d(1.).SetRotate(Gf.Rotation(self.xaxis, angle))
                g.SetTranslateOnly(pivot)
            world.append(g)
            local.append(g * parent_xf.GetInverse())
        if not self.animation.SetTransforms(Vt.Matrix4dArray(local)):
            raise RuntimeError('cannot set skeletal pose')

        if self.coat is not None:
            try:
                joints = {}
                for (side,kind), idx in self.bones.items():
                    p = self.skel_to_visual.Transform(world[idx].ExtractTranslation())
                    joints[side+'_'+kind] = tuple(p)
                for side, idx in self.hand_bones.items():
                    if idx is not None:
                        p = self.skel_to_visual.Transform(world[idx].ExtractTranslation())
                        joints[side+'_hand'] = tuple(p)
                    else:
                        import numpy as np
                        elbow = np.array(joints[side+'_forearm'])
                        shoulder = np.array(joints[side+'_arm'])
                        direction = elbow-shoulder
                        joints[side+'_hand'] = elbow+direction*.85
                self.coat.update(joints)
            except Exception as exc:
                self._disable_coat(exc)

    def _disable_coat(self, exc):
        from pxr import UsdGeom
        self.coat = None
        p = self.stage.GetPrimAtPath(self.coat_path)
        if p:
            UsdGeom.Imageable(p).MakeInvisible()
        print(f'[labcoat V10] WARNING: coat disabled; existing character retained: {exc}', flush=True)

    def step(self, t, speed, travel, wait):
        self._pose(*gait(t,speed,travel,wait))
