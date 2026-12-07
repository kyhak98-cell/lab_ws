"""Simulated fixture, lid, and 12-cap screw cycle for TubeInspectionStation."""

import json
import os
from pathlib import Path
import subprocess

from pxr import Gf, Usd, UsdGeom, UsdPhysics


class InspectionStationCycle:
    TRAY_Z = .012
    BROWN = Gf.Vec3f(.36, .17, .07)
    OPEN_ANGLE = -110.
    CAP_LIFT = .012

    def __init__(self, stage, jaws, station, slots, publish_ros):
        self.stage = stage
        self.jaws = jaws
        self.station = station
        self.slots = slots
        self.publish_ros = publish_ros
        self.lid = station.GetChild("Lid").GetAttribute("xformOp:rotateX")
        self.led = stage.GetPrimAtPath(station.GetPath().AppendChild("StatusLED")).GetAttribute(
            "primvars:displayColor")
        self.path = station.GetPath().AppendChild("Fixtures")
        for row, col in self.slots:
            cap = self.tube(row, col).GetChild("Cap")
            UsdPhysics.CollisionAPI(cap).CreateCollisionEnabledAttr(False)

    def tube(self, row, col):
        return self.stage.GetPrimAtPath(f"/World/FullA/Tube_{row}_{col}")

    def reset(self):
        with Usd.EditContext(self.stage, self.stage.GetSessionLayer()):
            self.stage.RemovePrim(self.path)
            for row, col in self.slots:
                tube = self.tube(row, col)
                cap = tube.GetChild("Cap")
                cap.GetAttribute("visibility").Clear()
                tube.GetChild("TubeBody").GetAttribute("primvars:displayColor").Clear()
                self.stage.RemovePrim(self.proxy_path(row, col))
                self.clamp(row, col, False)
        self.lid.Set(0.)
        self.led.Set([Gf.Vec3f(.18, .7, .24)])

    def clamp(self, row, col, engaged):
        attr = self.station.GetChild(f"Clamp_{row}_{col}").GetAttribute("xformOp:translate")
        attr.Set(Gf.Vec3d(-(row - 2) * .025 + (.010 if engaged else .014),
                         (col - 2.5) * .025, .047))

    def door(self, opened, tick):
        start = self.lid.Get()
        end = self.OPEN_ANGLE if opened else 0.
        for frame in range(1, 121):
            alpha = frame / 120
            self.lid.Set(start + (end - start) * alpha * alpha * (3 - 2 * alpha))
            if not tick(frame):
                return False
        print(f"[station] lid {'open' if opened else 'closed'}", flush=True)
        return True

    def lock(self):
        cache = UsdGeom.XformCache()
        with Usd.EditContext(self.stage, self.stage.GetSessionLayer()):
            for row, col in self.slots:
                tube = self.tube(row, col)
                matrix = cache.GetLocalToWorldTransform(tube)
                joint = UsdPhysics.FixedJoint.Define(self.stage, self.path.AppendChild(f"T_{row}_{col}"))
                joint.CreateBody1Rel().SetTargets([tube.GetPath()])
                joint.CreateLocalPos0Attr(Gf.Vec3f(matrix.ExtractTranslation()))
                joint.CreateLocalRot0Attr(Gf.Quatf(matrix.ExtractRotationQuat()))
                joint.CreateExcludeFromArticulationAttr(True)
                self.clamp(row, col, True)
        print(f"[station] {len(self.slots)} tubes locked", flush=True)

    def unlock(self):
        with Usd.EditContext(self.stage, self.stage.GetSessionLayer()):
            self.stage.RemovePrim(self.path)
            for row, col in self.slots:
                self.clamp(row, col, False)

    def proxy_path(self, row, col):
        return self.jaws.rotators[4-row, col].GetPath().AppendChild("HeldCap")

    def caps(self, removing, tick):
        cache = UsdGeom.XformCache()
        with Usd.EditContext(self.stage, self.stage.GetSessionLayer()):
            for row, col in self.slots:
                slot = (4-row, col)
                cap = UsdGeom.Cylinder(self.tube(row, col).GetChild("Cap"))
                cap_world = cache.GetLocalToWorldTransform(cap.GetPrim())
                rotator = self.jaws.rotators[slot]
                rotor_world = cache.GetLocalToWorldTransform(rotator)
                expected = cap_world.Transform(Gf.Vec3d(0, 0, cap.GetHeightAttr().Get()/2))
                tip = rotor_world.ExtractTranslation()
                if not removing:
                    tip += rotor_world.TransformDir(Gf.Vec3d(0, 0, self.CAP_LIFT))
                if (tip - expected).GetLength() > .004:
                    raise RuntimeError(f"Cap alignment failed at {row}-{col}: {tip} vs {expected}")
                if removing:
                    proxy = UsdGeom.Cylinder.Define(self.stage, self.proxy_path(row, col))
                    proxy.CreateRadiusAttr(cap.GetRadiusAttr().Get())
                    proxy.CreateHeightAttr(cap.GetHeightAttr().Get())
                    proxy.CreateDisplayColorAttr(cap.GetDisplayColorAttr().Get())
                    proxy.AddTransformOp().Set(cap_world * rotor_world.GetInverse())
                    index = UsdGeom.Cube.Define(self.stage, proxy.GetPath().AppendChild("Index"))
                    index.CreateSizeAttr(1.)
                    index.AddTranslateOp().Set(Gf.Vec3d(.004, 0., .0041))
                    index.AddScaleOp().Set(Gf.Vec3f(.003, .001, .0002))
                    index.CreateDisplayColorAttr([Gf.Vec3f(.85, .79, .92)])
                    cap.MakeInvisible()
        if removing:
            for slot in self.jaws.rotators:
                self.jaws.jaw(slot, 1.)
        for frame in range(1, 361):
            progress = frame if removing else 360 - frame
            turns = min(progress / 240, 1.) * self.jaws.THREAD_TURNS
            extra = max(0., (progress - 240) / 120) * .008
            depth = -(turns * self.jaws.THREAD_LEAD + extra)
            for slot, rotor in self.jaws.rotators.items():
                self.jaws.slides.move(slot, depth)
                rotor.GetAttribute("xformOp:rotateZ").Set(360 * turns)
            if not tick(frame):
                return False
        with Usd.EditContext(self.stage, self.stage.GetSessionLayer()):
            if not removing:
                for row, col in self.slots:
                    cap = self.tube(row, col).GetChild("Cap")
                    cap.GetAttribute("visibility").Clear()
                    self.stage.RemovePrim(self.proxy_path(row, col))
        if not removing:
            for slot in self.jaws.rotators:
                self.jaws.jaw(slot, 0.)
        print(f"[station] {len(self.slots)} caps {'removed and held' if removing else 'reinstalled'}", flush=True)
        return True

    def require_caps_outside(self):
        cache = UsdGeom.XformCache()
        inverse = cache.GetLocalToWorldTransform(self.station).GetInverse()
        for row, col in self.slots:
            proxy = self.stage.GetPrimAtPath(self.proxy_path(row, col))
            position = inverse.Transform(cache.GetLocalToWorldTransform(proxy).ExtractTranslation())
            if abs(position[0]) <= .068 and abs(position[1]) <= .092:
                raise RuntimeError(f"Cap {row}-{col} has not cleared the station: {position}")

    def inspect(self, frames, tick):
        if self.lid.Get() != 0.:
            raise RuntimeError("Inspection requires the lid to be closed")
        self.led.Set([Gf.Vec3f(.95, .57, .08)])
        for frame in range(frames):
            if not tick(frame):
                return False
        with Usd.EditContext(self.stage, self.stage.GetSessionLayer()):
            for row, col in self.slots:
                self.tube(row, col).GetChild("TubeBody").GetAttribute("primvars:displayColor").Set([self.BROWN])
        self.led.Set([Gf.Vec3f(.18, .7, .24)])
        event = {"status": "complete", "slots": [f"{r}-{c}" for r, c in self.slots]}
        if self.publish_ros:
            subprocess.run(
                ["ros2", "topic", "pub", "--once", "--wait-matching-subscriptions", "0", "--keep-alive", "1",
                 "/specimen/inspection/complete", "std_msgs/msg/String", json.dumps({"data": json.dumps(event)})],
                check=True, timeout=15, env=ros_environment(),
            )
        print(f"[station] inspection complete: {json.dumps(event)}", flush=True)
        return True

    def verify_finished(self):
        for row, col in self.slots:
            tube = self.tube(row, col)
            cap = UsdGeom.Imageable(tube.GetChild("Cap"))
            body_color = tube.GetChild("TubeBody").GetAttribute("primvars:displayColor").Get()
            if (self.stage.GetPrimAtPath(self.proxy_path(row, col))
                    or cap.ComputeVisibility() == UsdGeom.Tokens.invisible
                    or list(body_color) != [self.BROWN]):
                raise RuntimeError(f"Final body/cap state failed at {row}-{col}")
        print(f"[station] verified {len(self.slots)} brown tube bodies with caps installed", flush=True)


def ros_environment():
    """Use the sourced Jazzy environment without Kit's embedded Python."""
    env = os.environ.copy()
    isaac_path = env.get("ISAAC_PATH")
    if isaac_path:
        isaac = Path(isaac_path).resolve()
        for key in ("PYTHONPATH", "LD_LIBRARY_PATH", "LD_PRELOAD"):
            env[key] = os.pathsep.join(
                entry for entry in env.get(key, "").split(os.pathsep)
                if entry and not Path(entry).resolve().is_relative_to(isaac)
            )
    env.pop("PYTHONHOME", None)
    return env
