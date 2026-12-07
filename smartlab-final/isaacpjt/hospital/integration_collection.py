"""Run the collection arm on the same simulation timeline as the AMR."""

import json
import math
import sys

import numpy as np
from isaacsim.core.prims import SingleArticulation
from isaacsim.core.utils.types import ArticulationAction
from pxr import Gf, Usd, UsdGeom, UsdPhysics

from hospital_rack_layout import ROOT, TABLE_RACKS
from test_conveyor_sort import (
    ARM, LAB, PARK, PICK_ENTRY, ROBOT, SAFE_Z, SLOTS, TABLE_Z, ArmIK,
    arm_model, plan_pose, points,
)


class CollectionSort:
    switch_camera = staticmethod(lambda name: None)

    def __init__(self, stage, dt):
        self.stage, self.dt = stage, dt
        self.source = stage.GetPrimAtPath(f"{ROOT}/Conveyor/Rack")
        sys.path.insert(0, str(LAB / "vacuum"))
        from selective_vacuum import SelectiveVacuum
        from vacuum_slides import VacuumSlides

        previous = stage.GetPrimAtPath(ROBOT)
        mount = UsdGeom.Xform.Define(stage, previous.GetParent().GetPath().AppendChild("GuidedSuction"))
        mount.AddTransformOp().Set(UsdGeom.Xformable(previous).GetLocalTransformation())
        previous.SetActive(False)
        if not mount.GetPrim().GetReferences().AddReference(
            str(LAB / "vacuum/M0609_Vacuum_3x4_Guided.usda")
        ):
            raise RuntimeError("Could not reference the guided suction USD")
        self.arm = mount.GetPrim().GetChild("M0609")
        self.tool = self.arm.GetChild("VacuumRackTool")
        self.cups = {(r,c): (3-r,c+1) for r,c in SLOTS}
        self.slides = VacuumSlides.from_usd(stage, mount.GetPath(), self.cups.values())
        self.suction = SelectiveVacuum(stage, self.tool.GetPath(), self.source.GetPath())
        # Raise the retracted tool above the caps before extending the rods.
        self.extension = .075
        if self.extension > self.slides.STROKE:
            raise RuntimeError("Collection suction stroke exceeds the guided USD limit")
        self.extended = {}
        self.occupied = {}
        base = UsdGeom.XformCache().GetLocalToWorldTransform(self.arm.GetChild("base_link"))
        anchor = UsdPhysics.FixedJoint.Get(stage, self.arm.GetPath().AppendChild("root_joint"))
        anchor.CreateLocalPos0Attr(Gf.Vec3f(base.ExtractTranslation()))
        anchor.CreateLocalRot0Attr(Gf.Quatf(base.ExtractRotationQuat()))
        self.inverse = base.GetInverse()
        model = Usd.Stage.Open(str(LAB / "M0609_2FG14_LTip.usd"))
        data = json.loads(model.GetDefaultPrim().GetCustomDataByKey("m0609Kinematics"))
        self.ik = ArmIK.__new__(ArmIK)
        self.ik.chain = [(i, np.array(p), np.array(r), np.array(a)) for i,p,r,a in data["chain"]]
        self.ik.chain[-1][1][2] += self.tool.GetAttribute("guided:tcpExtensionM").Get() - .024
        self.ik.limits = np.array(data["limits"])
        self.robot = SingleArticulation(str(anchor.GetPath()), name="collection_sort_arm")

    def park(self):
        self.robot.initialize()
        self.ids = np.array([self.robot.get_dof_index(name) for name in ARM])
        self.position, self.wrist = np.array(PARK), 0.
        self.q = self.ik.solve(np.array(self.inverse.Transform(Gf.Vec3d(*PARK))),
                               np.zeros(6), restarts=True)
        self.robot.set_joint_positions(self.q, joint_indices=self.ids)
        self.robot.set_joint_velocities(np.zeros(6), joint_indices=self.ids)
        self.robot.apply_action(ArticulationAction(joint_positions=self.q, joint_indices=self.ids))
        self.set_slides(set())

    def reset(self):
        self.suction.reset()
        self.set_slides(set())
        self.occupied.clear()

    def set_slides(self, channels):
        for channel, slot in self.cups.items():
            self.slides.move(slot, self.extension if channel in channels else self.slides.RETRACT)

    def settle(self, seconds):
        for _ in range(math.ceil(seconds / self.dt)):
            yield

    def tip(self, channel, cache):
        body = self.stage.GetPrimAtPath(self.slides.bodies[self.cups[channel]])
        return cache.GetLocalToWorldTransform(body).ExtractTranslation()

    def travel(self, target, wrist=None, *, carrying=False):
        target = np.asarray(target)
        wrist = self.wrist if wrist is None else wrist
        speed_scale = 1.20 if carrying else 2.0
        steps = max(22, math.ceil(np.linalg.norm(target-self.position)/(.16*speed_scale*self.dt)),
                    math.ceil(abs(wrist-self.wrist)/(.75*speed_scale*self.dt)))
        for step in range(1, steps + 19):
            if step <= steps:
                t = step / steps
                xyz = self.position + (target-self.position)*t
                angle = self.wrist + (wrist-self.wrist)*t
                orientation = arm_model.rotation((0., 0., 1.), angle) @ arm_model.ORIENTATION
                self.q = self.ik.solve(np.array(self.inverse.Transform(Gf.Vec3d(*xyz))),
                                       self.q, orientation=orientation)
                self.robot.apply_action(ArticulationAction(joint_positions=self.q, joint_indices=self.ids))
            yield
        self.position, self.wrist = target, wrist

    def free_slots(self, name):
        rack = self.stage.GetPrimAtPath(f"{ROOT}/{name}/Rack")
        for col in range(4):
            for row in range(3):
                path = rack.GetPath().AppendChild(f"Tube_{row+1}_{col+1}")
                if not self.stage.GetPrimAtPath(path) and path not in self.occupied:
                    yield rack, row, col, path

    def sort(self, vision):
        center, yaw = vision["xy"], float(vision["yaw"]) % 180.
        lattice = points(center, yaw)
        measured = plan_pose(vision["slots"], center, yaw)
        labels = {SLOTS[min(range(12), key=lambda i: np.linalg.norm(lattice[i]-xy))]: color
                  for color, xy in measured}
        if sorted(labels.values()) != ["BLUE"]*5 + ["EMPTY"]*2 + ["RED"]*5:
            raise RuntimeError("Expected exactly 5 RED, 5 BLUE and 2 EMPTY")
        available = [tube for tube in self.source.GetChildren() if tube.GetName().startswith("Tube_")]
        routes = {color: list(self.free_slots(color.title())) +
                  list(self.free_slots(f"{color.title()}Overflow")) for color in ("RED", "BLUE")}
        if any(len(slots) < 5 for slots in routes.values()):
            raise RuntimeError("Insufficient receiving slots")
        source_above = (*center, SAFE_Z)
        cross = (2.54, 3.48, SAFE_Z)
        contact_z = TABLE_Z + .083
        working_z = contact_z + self.extension
        channels = {
            color: [(2-r, 3-c) for (r,c), label in labels.items() if label == color]
            for color in ("RED", "BLUE")
        }
        yield from self.travel(PICK_ENTRY)
        yield from self.travel(source_above, wrist=math.radians(yaw-90.))
        yield from self.travel((*center, working_z))
        self.set_slides(set(channels["RED"]) | set(channels["BLUE"]))
        yield from self.settle(.45)

        # Resolve all contacts before enabling suction. Attach the ten tubes in
        # one physics frame, then keep the unplaced channels latched.
        cache = UsdGeom.XformCache()
        held = {}
        for color in ("RED", "BLUE"):
            for channel in channels[color]:
                tip = self.tip(channel, cache)
                tube = min(available, key=lambda p: (cache.GetLocalToWorldTransform(p.GetChild("Cap"))
                                                     .ExtractTranslation()-tip).GetLength())
                rgb = UsdGeom.Gprim(tube.GetChild("Cap")).GetDisplayColorAttr().Get()[0]
                if ("RED" if rgb[0] > rgb[2] else "BLUE") != color:
                    raise RuntimeError(f"{color} cup {channel} aligned with wrong tube")
                src_row, src_col = map(int, str(tube.GetName()).split("_")[1:])
                held[channel] = (src_row, src_col, tube)
                available.remove(tube)

        attached = []
        try:
            for channel, (src_row, src_col, _) in held.items():
                if not self.suction.grip(src_row, src_col, cup_body=self.slides.bodies[self.cups[channel]]):
                    raise RuntimeError(f"Mixed suction contact failed on tube {src_row}-{src_col}")
                attached.append((src_row, src_col))
        except (RuntimeError, ValueError):
            for row, col in attached:
                self.suction.release(row, col)
            raise
        print(f"[sort] mixed pickup: RED={len(channels['RED'])}, BLUE={len(channels['BLUE'])}, "
              f"total={len(held)} attached in one pickup", flush=True)
        self.set_slides(set())
        yield from self.settle(.45)
        yield from self.travel(source_above, carrying=True)
        self.switch_camera("tset1")
        for waypoint in (PICK_ENTRY, cross):
            yield from self.travel(waypoint, carrying=True)

        for color in ("RED", "BLUE"):
            for channel, (rack, row, col, path) in zip(channels[color], routes[color]):
                rack_name = rack.GetParent().GetName()
                xy = points(TABLE_RACKS[rack_name], 0.)[row*4+col]
                cache = UsdGeom.XformCache()
                tool_pose = cache.GetLocalToWorldTransform(self.tool)
                offset = self.tip(channel, cache) - tool_pose.Transform(Gf.Vec3d(0, 0, .083))
                target = xy - np.array(offset[:2])
                yield from self.travel((*target, SAFE_Z), carrying=True)
                yield from self.travel((*target, working_z + .002), carrying=True)
                self.set_slides({channel})
                yield from self.settle(.45)
                src_row, src_col, tube = held[channel]
                cache = UsdGeom.XformCache()
                actual = np.array(cache.GetLocalToWorldTransform(tube).ExtractTranslation())
                if np.linalg.norm(actual[:2]-xy) > .005 or abs(actual[2]-(TABLE_Z+.010)) > .008:
                    raise RuntimeError(f"Dynamic tube is misaligned above {path}: {actual}")
                if not self.suction.release(src_row, src_col):
                    raise RuntimeError(f"Could not release tube {src_row}-{src_col}")
                held.pop(channel)
                self.set_slides(set())
                yield from self.travel((*target, SAFE_Z), carrying=bool(held))
                yield from self.settle(.30)
                actual = np.array(UsdGeom.XformCache().GetLocalToWorldTransform(tube).ExtractTranslation())
                if np.linalg.norm(actual[:2]-xy) > .006 or abs(actual[2]-(TABLE_Z+.008)) > .008:
                    raise RuntimeError(f"Dynamic tube did not settle in {path}: {actual}")
                self.occupied[path] = tube
                print(f"[sort] {color} placed in {rack_name} {row+1}-{col+1}", flush=True)
            print(f"[sort] {color} complete; {len(held)} tubes still attached", flush=True)
        for waypoint in (cross, PICK_ENTRY):
            yield from self.travel(waypoint)
        yield from self.travel(PARK, wrist=0.)
