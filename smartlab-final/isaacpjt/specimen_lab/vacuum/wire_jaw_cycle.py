"""Motion helpers for the wire-driven jaw concept and a simulated threaded cap."""

from pxr import Gf, Usd, UsdGeom, UsdPhysics


class WireJawCycle:
    PAYOUT = .025
    SLOT = (1, 1)
    THREAD_TURNS = 2
    THREAD_LEAD = .002  # metres per turn, demonstration assumption

    def __init__(self, stage, slides, *, tool=None):
        self.stage = stage
        self.slides = slides
        self.tool = tool if tool is not None else stage.GetPrimAtPath("/World/M0609/VacuumRackTool")
        self.cables = {
            slot: UsdGeom.BasisCurves(self.tool.GetChild(f"Cable_{path.name}")).GetPointsAttr()
            for slot, path in slides.bodies.items()
        }
        self.rotators = {
            slot: stage.GetPrimAtPath(path.AppendChild("CapRotator"))
            for slot, path in slides.bodies.items()
        }

    def update_cables(self):
        cache = UsdGeom.XformCache()
        inverse = cache.GetLocalToWorldTransform(self.tool).GetInverse()
        for slot, cable in self.cables.items():
            x, y, _ = self.slides.origins[slot]
            body = self.stage.GetPrimAtPath(self.slides.bodies[slot])
            end = cache.GetLocalToWorldTransform(body).Transform(Gf.Vec3d(0, 0, -.029))
            cable.Set([Gf.Vec3f(x, y, -.014), Gf.Vec3f(inverse.Transform(end))])

    def wind(self, start, end, tick):
        for frame in range(1, 241):
            progress = min(frame / 180, 1.)
            for slot in self.slides.bodies:
                self.slides.move(slot, start + (end - start) * progress)
            if not tick(frame):
                return False
        return True

    def jaw(self, slot, fraction):
        gap = .010 - fraction * .0019
        for side, sign in (("Left", -1), ("Right", 1)):
            self.rotators[slot].GetChild(side).GetAttribute("xformOp:translate").Set(
                Gf.Vec3d(sign*gap, 0, 0))

    def reset(self):
        with Usd.EditContext(self.stage, self.stage.GetSessionLayer()):
            if self.stage.RemovePrim("/World/CapRemoval"):
                r, c = self.SLOT
                cap = UsdGeom.Imageable.Get(self.stage, f"/World/FullA/Tube_{r}_{c}/Cap")
                cap.GetVisibilityAttr().Clear()
                UsdPhysics.CollisionAPI(cap.GetPrim()).GetCollisionEnabledAttr().Clear()
        for slot, prim in self.rotators.items():
            self.jaw(slot, 0.)
            prim.GetAttribute("xformOp:rotateZ").Set(0.)

    def decap(self, tick):
        stage = self.stage
        r, c = self.SLOT
        slot = (4-r, c)
        path = f"/World/FullA/Tube_{r}_{c}"
        tube = stage.GetPrimAtPath(path)
        cap = UsdGeom.Cylinder.Get(stage, path + "/Cap")
        cache = UsdGeom.XformCache()
        tube_world = cache.GetLocalToWorldTransform(tube)
        cap_world = cache.GetLocalToWorldTransform(cap.GetPrim())
        start = tube_world.ExtractTranslation()
        body = stage.GetPrimAtPath(self.slides.bodies[slot])
        tip = cache.GetLocalToWorldTransform(body).ExtractTranslation()
        cap_center = cap_world.ExtractTranslation()
        cap_top = cap_center + Gf.Vec3d(0, 0, cap.GetHeightAttr().Get()/2)
        if (tip-cap_top).GetLength() > .004:
            raise RuntimeError("Decapper was not aligned with the cap")
        tool_inverse = cache.GetLocalToWorldTransform(self.tool).GetInverse()
        dock_tip = tool_inverse.Transform(tip)
        x, y, z = self.slides.origins[slot]
        if (dock_tip - Gf.Vec3d(x, y, z)).GetLength() > .003:
            raise RuntimeError("Cap jaw is outside the keyed docking guide")
        with Usd.EditContext(stage, stage.GetSessionLayer()):
            prefix = "/World/CapRemoval"
            fixture = UsdPhysics.FixedJoint.Define(stage, prefix + "/BodyFixture")
            fixture.CreateBody1Rel().SetTargets([tube.GetPath()])
            fixture.CreateLocalPos0Attr(Gf.Vec3f(start))
            fixture.CreateLocalRot0Attr(Gf.Quatf(tube_world.ExtractRotationQuat()))
            fixture.CreateExcludeFromArticulationAttr(True)

            # The rack asset has a rigid, integral cap. Hide its visual in a
            # session override and display a separate cap for the screw motion.
            cap.MakeInvisible()
            UsdPhysics.CollisionAPI(cap.GetPrim()).CreateCollisionEnabledAttr(False)
            extracted = UsdGeom.Cylinder.Define(stage, prefix + "/ExtractedCap")
            extracted.CreateRadiusAttr(cap.GetRadiusAttr().Get())
            extracted.CreateHeightAttr(cap.GetHeightAttr().Get())
            extracted.CreateDisplayColorAttr([Gf.Vec3f(.91, .44, .11)])
            cap_move = extracted.AddTranslateOp()
            cap_turn = extracted.AddRotateZOp()
            cap_move.Set(cap_center)
            cap_turn.Set(0.)
            grip_centre = cache.GetLocalToWorldTransform(self.rotators[slot]).ExtractTranslation()
            offset = cap_center-grip_centre
            rotation = self.rotators[slot].GetAttribute("xformOp:rotateZ")
            # A visible marker on the cap makes rotation apparent.
            marker = UsdGeom.Cube.Define(stage, extracted.GetPath().AppendChild("IndexMark"))
            marker.CreateSizeAttr(1.)
            marker.AddTranslateOp().Set(Gf.Vec3d(.0045,0,.0041))
            marker.AddScaleOp().Set(Gf.Vec3f(.004,.0012,.0002))
            marker.CreateDisplayColorAttr([Gf.Vec3f(.12,.18,.23)])

            self.jaw(slot, 1.)
            for frame in range(1, 361):
                turn = min(frame / 240, 1.)
                withdrawal = max(0., (frame-240)/120)
                rise = turn*self.THREAD_TURNS*self.THREAD_LEAD + .008*withdrawal
                self.slides.move(slot, -min(.012, rise))
                rotation.Set(360 * self.THREAD_TURNS * turn)
                if not tick(frame):
                    return False
                current = UsdGeom.XformCache().GetLocalToWorldTransform(self.rotators[slot]).ExtractTranslation()
                cap_move.Set(current + offset)
                cap_turn.Set(-360 * self.THREAD_TURNS * turn)
            end = UsdGeom.XformCache().GetLocalToWorldTransform(tube).ExtractTranslation()
            if (end-start).GetLength() > .001 or cap_move.Get()[2] - cap_center[2] < .008:
                raise RuntimeError("Cap separation or tube fixture check failed")
            print(f"CAP PASS: slot {r}-{c}, {self.THREAD_TURNS} turns, "
                  f"cap lifted {(cap_move.Get()[2]-cap_center[2])*1000:.1f} mm; tube fixed", flush=True)
        return True
