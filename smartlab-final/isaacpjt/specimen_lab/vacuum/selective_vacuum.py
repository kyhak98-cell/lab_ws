"""Selective suction for the 3x4 tool, modeled as a temporary fixed joint."""

from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics


class SelectiveVacuum:
    def __init__(self, stage, tool_path, rack_path):
        self.stage = stage
        self.tool = Sdf.Path(tool_path)
        self.rack = Sdf.Path(rack_path)
        if not stage.GetPrimAtPath(self.tool).HasAPI(UsdPhysics.RigidBodyAPI):
            raise ValueError(f"Vacuum tool rigid body missing: {self.tool}")

    def _slot(self, row, column):
        if row not in range(1, 4) or column not in range(1, 5):
            raise ValueError("Use rows 1–3 and columns 1–4.")
        return f"{row}_{column}"

    def grip(self, row, column, *, cup_row=None, cup_column=None, cup_body=None):
        slot = self._slot(row, column)
        path = self.tool.AppendChild(f"SuctionJoint_{slot}")
        if self.stage.GetPrimAtPath(path):
            return False
        tube = self.rack.AppendChild(f"Tube_{slot}")
        if not self.stage.GetPrimAtPath(tube).HasAPI(UsdPhysics.RigidBodyAPI):
            raise ValueError(f"Tube rigid body missing: {tube}")

        def world(path):
            prim = self.stage.GetPrimAtPath(path)
            if not prim:
                raise ValueError(f"Prim missing: {path}")
            return UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default())

        cap = UsdGeom.Cylinder.Get(self.stage, tube.AppendChild("Cap"))
        if not cap or cap.GetAxisAttr().Get() != "Z":
            raise ValueError(f"Expected a Z-axis cylinder cap under {tube}")
        cap_world = world(cap.GetPath())
        cap_top = cap_world.Transform(Gf.Vec3d(0, 0, cap.GetHeightAttr().Get() / 2))
        cap_up = cap_world.TransformDir(Gf.Vec3d(0, 0, 1)).GetNormalized()
        cup = self._slot(row if cup_row is None else cup_row,
                         column if cup_column is None else cup_column)
        cup_world = world(cup_body if cup_body is not None else self.tool.AppendChild(f"Cup_{cup}"))
        cup_tcp = cup_world.ExtractTranslation()
        cup_forward = cup_world.TransformDir(Gf.Vec3d(0, 0, 1)).GetNormalized()
        delta = cup_tcp - cap_top
        gap = Gf.Dot(delta, cap_up)
        if not (-0.0005 <= gap <= 0.001 and
                (delta - gap * cap_up).GetLength() <= 0.002 and
                Gf.Dot(cup_forward, cap_up) < -0.996):
            return False

        with Usd.EditContext(self.stage, self.stage.GetSessionLayer()):
            joint = UsdPhysics.FixedJoint.Define(self.stage, path)
            for body, rel, position, rotation in (
                (cup_body if cup_body is not None else self.tool, joint.CreateBody0Rel, joint.CreateLocalPos0Attr, joint.CreateLocalRot0Attr),
                (tube, joint.CreateBody1Rel, joint.CreateLocalPos1Attr, joint.CreateLocalRot1Attr),
            ):
                local = cup_world * world(body).GetInverse()
                rel().SetTargets([body])
                position(Gf.Vec3f(local.ExtractTranslation()))
                rotation(Gf.Quatf(local.ExtractRotationQuat()))
            joint.CreateExcludeFromArticulationAttr(True)
            joint.CreateCollisionEnabledAttr(False)
        return True

    def release(self, row, column):
        slot = self._slot(row, column)
        with Usd.EditContext(self.stage, self.stage.GetSessionLayer()):
            return self.stage.RemovePrim(self.tool.AppendChild(f"SuctionJoint_{slot}"))

    def reset(self):
        """Call on Stop/restart to discard session joints; Pause keeps them."""
        for row in range(1, 4):
            for column in range(1, 5):
                self.release(row, column)
