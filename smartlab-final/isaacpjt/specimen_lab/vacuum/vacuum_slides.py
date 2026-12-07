"""Individually driven PhysX slides for the floor-test suction head."""

from math import cos, sin, tau

from pxr import Gf, UsdGeom, UsdPhysics


class VacuumSlides:
    STROKE = .103
    RETRACT = -.012

    ROD_LENGTH = .175
    GUIDE_HEIGHTS = (.010, .050)
    GUIDE_LENGTH = .012

    def __init__(self, stage, tool, slots, *, guided=False):
        self.drives = {}
        self.bodies = {}
        self.origins = {}
        mount = UsdGeom.XformCache().GetLocalToWorldTransform(stage.GetPrimAtPath(tool))
        for row, col in slots:
            suffix = f"{row}_{col}"
            tip = stage.GetPrimAtPath(f"{tool}/Cup_{suffix}")
            origin = tip.GetAttribute("xformOp:translate").Get()
            self.origins[row, col] = origin
            body = UsdGeom.Xform.Define(stage, f"/World/VacuumSlides/Cup_{suffix}")
            shift = Gf.Matrix4d(1).SetTranslate(origin)
            body.AddTransformOp().Set(shift * mount)
            UsdPhysics.RigidBodyAPI.Apply(body.GetPrim())
            UsdPhysics.MassAPI.Apply(body.GetPrim()).CreateMassAttr(.045)
            for name in ("Stem", "Lip"):
                original = UsdGeom.Cylinder.Get(stage, f"{tool}/{name}_{suffix}")
                part = UsdGeom.Cylinder.Define(stage, body.GetPath().AppendChild(name))
                part.CreateRadiusAttr(original.GetRadiusAttr().Get())
                part.CreateHeightAttr(original.GetHeightAttr().Get())
                part.CreateDisplayColorAttr(original.GetDisplayColorAttr().Get())
                part.AddTranslateOp().Set(original.GetPrim().GetAttribute("xformOp:translate").Get()-origin)
                UsdPhysics.CollisionAPI.Apply(part.GetPrim())
                UsdPhysics.CollisionAPI(original.GetPrim()).CreateCollisionEnabledAttr(False)
                original.MakeInvisible()
            if guided:
                # Hardware envelope for the 2-axis concept. PhysX's slide
                # constrains motion; the annular guide meshes are visual.
                self._ring(stage, body.GetPath().AppendChild("HollowRod"), (0, 0, 0),
                           -.014 - self.ROD_LENGTH, -.014, .003, .004, (.64, .69, .74))
                for index, z in enumerate(self.GUIDE_HEIGHTS):
                    self._ring(stage, f"{tool}/Guide_{suffix}_{index}", (origin[0], origin[1], z),
                               -self.GUIDE_LENGTH/2, self.GUIDE_LENGTH/2,
                               .0042, .008, (.69, .46, .19))
                # External green tag indicates the translating vacuum fitting.
                self._ring(stage, body.GetPath().AppendChild("VacuumFitting"), (0, 0, 0),
                           -.195, -.189, .003, .0055, (.08, .42, .34))
            joint = UsdPhysics.PrismaticJoint.Define(stage, body.GetPath().AppendChild("Slide"))
            joint.CreateBody0Rel().SetTargets([tool])
            joint.CreateBody1Rel().SetTargets([body.GetPath()])
            joint.CreateLocalPos0Attr(Gf.Vec3f(origin))
            joint.CreateAxisAttr("Z")
            joint.CreateLowerLimitAttr(self.RETRACT)
            joint.CreateUpperLimitAttr(self.STROKE)
            joint.CreateExcludeFromArticulationAttr(True)
            joint.CreateCollisionEnabledAttr(False)
            drive = UsdPhysics.DriveAPI.Apply(joint.GetPrim(), "linear")
            drive.CreateTypeAttr("force")
            drive.CreateStiffnessAttr(10000)
            drive.CreateDampingAttr(50)
            drive.CreateMaxForceAttr(35)
            self.drives[row, col] = drive.CreateTargetPositionAttr(0)
            self.bodies[row, col] = body.GetPath()

    @classmethod
    def from_usd(cls, stage, root, slots, *, wire=False):
        """Bind the drives authored in the guided-head asset."""
        controller = cls.__new__(cls)
        controller.bodies, controller.drives, controller.origins = {}, {}, {}
        dimensions = set()
        for row, col in slots:
            slot = (row, col)
            path = root.AppendPath(f"VacuumSlides/Cup_{row}_{col}")
            joint = UsdPhysics.PrismaticJoint.Get(stage, path.AppendChild("Slide"))
            if not joint or not joint.GetUpperLimitAttr().HasAuthoredValueOpinion():
                raise RuntimeError(f"Guided USD is missing the expected slide at {path}")
            rod_length = None
            if not wire:
                rod = UsdGeom.Mesh.Get(stage, path.AppendChild("HollowRod"))
                points = rod.GetPointsAttr().Get()
                rod_length = max(p[2] for p in points)-min(p[2] for p in points)
            dimensions.add((joint.GetUpperLimitAttr().Get(), rod_length))
            controller.bodies[slot] = path
            controller.origins[slot] = Gf.Vec3d(joint.GetLocalPos0Attr().Get())
            controller.drives[slot] = UsdPhysics.DriveAPI(joint.GetPrim(), "linear").GetTargetPositionAttr()
        if len(dimensions) != 1:
            raise RuntimeError("Guided USD slides have inconsistent dimensions")
        controller.STROKE, controller.ROD_LENGTH = dimensions.pop()
        if wire:
            return controller
        tool = stage.GetPrimAtPath(root.AppendPath("M0609/VacuumRackTool"))
        guide_spans = set()
        for row, col in controller.bodies:
            for index in range(2):
                guide = UsdGeom.Mesh(tool.GetChild(f"Guide_{row}_{col}_{index}"))
                points = guide.GetPointsAttr().Get()
                guide_spans.add((min(p[2] for p in points), max(p[2] for p in points)))
        spans = sorted(guide_spans)
        if len(spans) != 2:
            raise RuntimeError("Expected two consistent guide levels in the guided USD")
        controller.GUIDE_HEIGHTS = tuple((lo+hi)/2 for lo, hi in spans)
        controller.GUIDE_LENGTH = max(hi-lo for lo, hi in spans)
        return controller

    def move(self, slot, position):
        self.drives[slot].Set(position)


    @staticmethod
    def _ring(stage, path, center, lower, upper, inner, outer, color):
        mesh = UsdGeom.Mesh.Define(stage, path)
        n = 24
        x, y, z = center
        points = [(x + r*cos(tau*i/n), y + r*sin(tau*i/n), z + h)
                  for r, h in ((outer, lower), (outer, upper), (inner, upper), (inner, lower))
                  for i in range(n)]
        faces = [(j*n+i, j*n+(i+1)%n, ((j+1)%4)*n+(i+1)%n, ((j+1)%4)*n+i)
                 for j in range(4) for i in range(n)]
        mesh.CreatePointsAttr(points)
        mesh.CreateFaceVertexCountsAttr([4]*len(faces))
        mesh.CreateFaceVertexIndicesAttr([index for face in faces for index in face])
        mesh.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
        mesh.CreateDoubleSidedAttr(True)
        mesh.CreateDisplayColorAttr([Gf.Vec3f(*color)])

    def check_guides(self, stage, tool, selected, extended, idle_strokes):
        cache = UsdGeom.XformCache()
        inverse = cache.GetLocalToWorldTransform(stage.GetPrimAtPath(tool)).GetInverse()
        for slot, path in self.bodies.items():
            origin = self.origins[slot]
            tip = inverse.Transform(cache.GetLocalToWorldTransform(stage.GetPrimAtPath(path)).ExtractTranslation())
            stroke = tip[2] - origin[2]
            target = self.STROKE if slot == selected and extended else idle_strokes[slot]
            if abs(stroke - target) > .003:
                raise RuntimeError(f"Cup {slot} stroke {stroke*1000:.1f} mm; expected {target*1000:.1f} mm")
            rod_lower = tip[2] - .014 - self.ROD_LENGTH
            rod_upper = tip[2] - .014
            half = self.GUIDE_LENGTH / 2
            if rod_lower > min(self.GUIDE_HEIGHTS) - half or rod_upper < max(self.GUIDE_HEIGHTS) + half:
                raise RuntimeError(f"Cup {slot} no longer spans both guide bushings")
            print(f"Guide check {slot}: {stroke*1000:.1f} mm, both bushings engaged", flush=True)
