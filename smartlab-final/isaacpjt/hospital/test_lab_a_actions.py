"""Lab A action tests using the final USD and in-memory fixtures, without PhysX."""
from pathlib import Path
import sys
import unittest
from unittest.mock import Mock, patch

import numpy as np
from pxr import Gf, Usd, UsdGeom

# Only articulation construction/commands require a running Kit app. These
# tests exercise the production action logic with those boundaries replaced.
with patch.dict(sys.modules, {"isaacsim.core.prims": Mock(), "isaacsim.core.utils.types": Mock()}):
    import integration_lab_a
    from integration_lab_a import LabA, SCANNER, SCANNER_SEAT_Z, SLOTS, STATION


def motion(*args, **kwargs):
    yield from ()


class LabActions(unittest.TestCase):
    def setUp(self):
        scene = Path(__file__).parent / "final_scene/hospital_lobby_shared_reach.usda"
        self.stage = Usd.Stage.Open(str(scene))
        self.stage.SetEditTarget(self.stage.GetSessionLayer())
        self.lab = LabA.__new__(LabA)
        self.lab.stage = self.stage
        self.lab.dt = 1/30
        self.lab.scanner = self.stage.GetPrimAtPath(SCANNER)
        self.lab.scan_rotors = [slot.GetChild("Rotor") for slot in self.lab.scanner.GetChild("Slots").GetChildren()]
        self.assertEqual(len(self.lab.scan_rotors), 12)
        self.events = []
        self.lab.gantry_transfer = Mock(side_effect=motion)
        self.lab.move = Mock(side_effect=motion)
        self.lab.wind_dock = Mock(side_effect=motion)
        self.lab.settle = self.lab.tick = motion

    def tube(self, path, xyz):
        xf = UsdGeom.Xform.Define(self.stage, path)
        xf.AddTranslateOp().Set(Gf.Vec3d(*xyz))
        return xf.GetPrim()

    def scan(self, dx=0., attached=True):
        tubes = []
        for rotor in self.lab.scan_rotors:
            slot = rotor.GetParent().GetName()
            local = Gf.Vec3d(dx if slot == "C4" else 0., 0., SCANNER_SEAT_Z)
            if attached:
                tube = self.tube(rotor.GetPath().AppendChild("TestTube"), local)
            else:
                tube = self.tube("/Test/" + slot, self.lab.matrix(rotor).Transform(local))
            tubes.append(tube)
        self.lab.joint = Mock(side_effect=lambda name, *args: name)
        self.lab.release = Mock()
        self.lab.remove = Mock()
        self.lab.grip = Mock(return_value=(list(range(12)), {}))
        for _ in self.lab.scan_tubes(tubes[::-1], list(range(12)), self.report, {}, {}, .078):
            pass

    def report(self, state, **fields):
        self.events.append((state, fields))

    def test_scanner_seats_all_rotates_and_regrips(self):
        self.scan(dx=.00249)
        self.assertEqual(self.events, [
            ("scanner_loaded", {"count": 12}), ("scanner_rotating", {"count": 12}),
            ("scanner_rotation_complete", {"count": 12, "degrees": 360})])
        self.assertEqual(self.lab.remove.call_count, 12)
        self.lab.grip.assert_called_once()
        self.assertTrue(all(r.GetAttribute("xformOp:rotateZ").Get() == 360 for r in self.lab.scan_rotors))

    def test_scanner_c4_rejects_before_releasing_tubes(self):
        with self.assertRaisesRegex(RuntimeError, "slot C4 seat error: 2.510"):
            self.scan(dx=.00251)
        self.lab.release.assert_not_called()
        self.lab.joint.assert_not_called()
        self.assertEqual(self.events, [])

    def test_scanner_detects_tube_slipping_during_rotation(self):
        with self.assertRaisesRegex(RuntimeError, "rotation did not follow"):
            self.scan(attached=False)
        self.assertNotIn("scanner_rotation_complete", [s for s, fields in self.events])

    def test_bay_and_output_rack_seating(self):
        for holder in (STATION + "/Bay_1/Tray", "/Hospital/StageRacks/LabA_3", "/Hospital/StageRacks/LabA_4"):
            with self.subTest(holder=holder):
                frame = self.lab.matrix(self.stage.GetPrimAtPath(holder + "/Rack"))
                tubes = [self.tube(f"/Test/{holder.split('/')[-1]}/Tube{i}", pos)
                         for i,pos in enumerate(self.lab.slot_points(frame))]
                self.lab.verify_slots(tubes[::-1], frame, tolerance=.0025)
                op = UsdGeom.Xformable(tubes[-1]).GetOrderedXformOps()[0]
                op.Set(op.Get() + Gf.Vec3d(0., 0., .003))
                with self.assertRaisesRegex(RuntimeError, "slot 3-4"):
                    self.lab.verify_slots(tubes, frame, tolerance=.0025)

    def test_lid_open_close_and_blocked_sweep(self):
        self.lab.bay = self.stage.GetPrimAtPath(STATION + "/Bay_1")
        self.lab.depth_test = None
        self.lab.ids = np.arange(6)
        self.lab.arm = Mock()
        self.lab.arm.get_joint_positions.return_value = np.zeros(6)
        angle = self.lab.bay.GetChild("Lid").GetAttribute("xformOp:rotateX")
        with patch.object(integration_lab_a, "LidCollision") as collision:
            sweep = collision.return_value.lid_sweep_interference
            sweep.return_value = None
            list(self.lab.lid(True))
            self.assertEqual(angle.Get(), -90.)
            sweep.return_value = (-85., "arm vs panel")
            with self.assertRaisesRegex(RuntimeError, "sweep blocked"):
                list(self.lab.lid(False))
            self.assertEqual(angle.Get(), -90.)
            sweep.return_value = None
            list(self.lab.lid(False))
            self.assertEqual(angle.Get(), 0.)

    def test_remove_and_refit_twelve_caps(self):
        self.lab.tmp = "/Test/Caps"
        self.lab.changed = []
        self.lab.slides = Mock()
        self.lab.jaws = Mock()
        self.lab.jaws.rotators = {}
        held, proxies = {}, {}
        for r,c in SLOTS:
            tube = self.tube(f"/Test/T{r}_{c}", (r*.025, c*.025, .75))
            cap = UsdGeom.Cylinder.Define(self.stage, tube.GetPath().AppendChild("Cap"))
            cap.CreateDisplayColorAttr([Gf.Vec3f(1,0,0)])
            rotor = UsdGeom.Xform.Define(self.stage, f"/Test/R{r}_{c}")
            rotor.AddRotateZOp().Set(0.)
            self.lab.jaws.rotators[r,c] = rotor.GetPrim()
            held[r,c] = (tube, rotor.GetPrim(), self.lab.matrix(tube))
        list(self.lab.caps(held, proxies, True))
        self.assertEqual(set(proxies), set(SLOTS))
        for tube, _, _ in held.values():
            self.assertEqual(UsdGeom.Imageable(tube.GetChild("Cap")).ComputeVisibility(), "invisible")
        list(self.lab.caps(held, proxies, False))
        for (r,c),(tube,_,_) in held.items():
            self.assertFalse(self.stage.GetPrimAtPath(f"/Test/Caps/Cap_{r}_{c}"))
            self.assertEqual(UsdGeom.Imageable(tube.GetChild("Cap")).ComputeVisibility(), "inherited")

    def test_dock_axial_alignment(self):
        cap = Gf.Matrix4d(1.)
        frame = Gf.Matrix4d(1.).SetRotate(Gf.Rotation(Gf.Vec3d(1,0,0), 180))
        frame.SetTranslateOnly(Gf.Vec3d(.0014,0,.004-.0014))
        axial, lateral, direction = self.lab.cap_alignment(cap, frame)
        np.testing.assert_allclose([axial, lateral, direction], [-.0014,.0014,-1.])


if __name__ == "__main__":
    unittest.main(verbosity=2)
