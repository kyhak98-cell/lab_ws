"""Run the shared Lab A unload motion without navigation or vision."""
import numpy as np
from pxr import Usd, UsdPhysics

from integration_handoff import DockLoad
from hospital_rack_layout import ROOT


class ActionPassed(Exception):
    """The requested simulation checkpoint has completed."""


class LabAExtractTest:
    def __init__(self, lab, stage, chassis, rack_body, tube_paths, dt, robot, *, full_cycle=False, action=None):
        self.lab, self.dt = lab, dt
        self.robot = robot
        self.full_cycle = full_cycle
        self.action = action
        self.passed = False
        self.brakes = []
        self.load = DockLoad(stage, chassis, stage.GetPrimAtPath(rack_body))
        self.tubes = [stage.GetPrimAtPath(path) for path in tube_paths]
        if len(self.tubes) != 12:
            raise RuntimeError("Lab A extraction test requires 12 dynamic tubes")
        self.motion = None
        self.finished = False
        self.tracking = False

    def engage_brake(self):
        stage = self.load.stage
        root = self.load.chassis.GetParent()
        wheels = {"wheel_left", "wheel_right"}
        joints = [prim for prim in Usd.PrimRange(root)
                  if prim.IsA(UsdPhysics.RevoluteJoint)
                  and any(path.name in wheels for path in
                          UsdPhysics.RevoluteJoint(prim).GetBody1Rel().GetTargets())]
        if len(joints) != 2:
            raise RuntimeError(f"Expected two AMR drive wheel joints, found {len(joints)}")
        self.robot.initialize()
        indices = np.array([self.robot.get_dof_index(prim.GetName()) for prim in joints])
        angles = np.degrees(self.robot.get_joint_positions(joint_indices=indices))
        with Usd.EditContext(stage, stage.GetSessionLayer()):
            for prim, angle in zip(joints, angles):
                drive = UsdPhysics.DriveAPI(prim, "angular")
                if not drive:
                    drive = UsdPhysics.DriveAPI.Apply(prim, "angular")
                for attr, value in (
                    (drive.CreateTargetPositionAttr(), float(angle)),
                    (drive.CreateTargetVelocityAttr(), 0.),
                    (drive.CreateStiffnessAttr(), 800.),
                    (drive.CreateDampingAttr(), 80.),
                    (drive.CreateMaxForceAttr(), 40.),
                ):
                    attr.Set(value)
                    self.brakes.append(attr)
        print("[lab-extract] parking brake engaged on both drive wheels", flush=True)

    def run(self):
        self.engage_brake()
        for _ in range(round(.3/self.dt)):
            yield
        yield from self.load.level_deck(self.dt,lock_required=False)
        self.tracking = True
        yield from self.lab.start(self.dt)
        center = self.load.rack_center()
        axis = np.asarray(self.lab.matrix(self.load.rack)[0])[:2]
        yaw = float(np.degrees(np.arctan2(axis[1], axis[0])))
        print(f"[lab-extract] measured rack XY={center[:2]}, yaw={yaw:.2f}°", flush=True)
        joints = yield from self.lab.unload_dock(self.load, {"xy": center[:2], "yaw": yaw},
                                                 self.tubes, lock_amr=False)
        if self.action == "dock_unloaded":
            self.report("dock_unloaded",count=len(joints))
        if self.full_cycle:
            yield from self.lab.inspect_and_store(self.tubes,joints,self.report,
                                                  self.scan_output,lambda: self.output)

    def report(self, state, **fields):
        print(f"[lab-station] {state} {fields}",flush=True)
        if self.action == state:
            if "count" in fields and fields["count"] != 12:
                raise RuntimeError(f"{state} expected 12 tubes, got {fields['count']}")
            raise ActionPassed(state)

    def scan_output(self):
        rack = self.load.stage.GetPrimAtPath(f"{ROOT}/LabA_3/Rack")
        if not rack or any(child.GetName().startswith("Tube_") for child in rack.GetChildren()):
            raise RuntimeError("Lab A north output rack is missing or occupied")
        frame = self.lab.matrix(rack)
        axis = np.asarray(frame[0])[:2]
        self.output = {"rack":"LabA_3", "xy":self.lab.pose(frame)[:2],
                       "yaw":float(np.degrees(np.arctan2(axis[1],axis[0])))}

    def step(self, elapsed):
        if self.tracking:
            self.load.track_level_deck()
        if self.finished or elapsed < .30:
            return
        if self.motion is None:
            self.motion = self.run()
        try:
            next(self.motion)
        except ActionPassed:
            self.finished = self.passed = True
            print(f"[lab-action] PASS {self.action}", flush=True)
        except StopIteration:
            if self.action:
                self.finished = True
                print(f"[lab-action] FAIL missing checkpoint {self.action}", flush=True)
                return
            self.finished = True
            if self.full_cycle:
                print("[lab-station] PASS: all 12 capped tubes stored in north rack LabA_3",flush=True)
            else:
                print("[lab-extract] PASS: all 12 tubes extracted and gantry returned to X home", flush=True)
        except (RuntimeError, ValueError) as exc:
            self.finished = True
            label = f"lab-action {self.action}" if self.action else "lab-extract"
            print(f"[{label}] FAIL: {exc}", flush=True)

    def reset(self):
        self.passed = False
        self.motion = None
        self.finished = False
        self.tracking = False
        self.lab.reset()
        self.load.reset_deck()
        with Usd.EditContext(self.load.stage, self.load.stage.GetSessionLayer()):
            for attr in self.brakes:
                attr.Clear()
        self.brakes.clear()
