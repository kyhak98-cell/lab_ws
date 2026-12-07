"""Check downward gripper IK at the Lab A dock across available rail offsets."""

import argparse
import json
from pathlib import Path
import sys

import numpy as np
from pxr import Gf, Usd, UsdGeom

HERE = Path(__file__).resolve().parent
LAB = HERE.parent / "specimen_lab"
PROJECT = HERE.parents[2] / "2026-11-27/https-chatgpt-com-share-6b094871-1198"
SCENE = PROJECT / "outputs/객체탐지/09_새맵_탁자상판_회색/hospital_lobby_shared_reach.usda"
sys.path.insert(0, str(LAB))
from m0609_2fg14_l_tip import ArmIK

ROOM = "/Hospital/Furniture/LabA"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scene", type=Path, default=SCENE)
    parser.add_argument("--deck-center", type=float, nargs=3)
    parser.add_argument("--rail-x", type=float, default=0., help="Cross slide displacement in meters")
    args = parser.parse_args()
    stage = Usd.Stage.Open(str(args.scene))
    cache = UsdGeom.XformCache()
    robot = stage.GetPrimAtPath(f"{ROOM}/Stand/ArmMount/M0609_2FG14")
    base = robot.GetChild("M0609").GetChild("base_link")
    tool = robot.GetChild("M0609").GetChild("VacuumRackTool")
    extension = tool.GetAttribute("guided:tcpExtensionM").Get()
    base_pose = cache.GetLocalToWorldTransform(base)
    stop = cache.GetLocalToWorldTransform(stage.GetPrimAtPath("/Hospital/AMR/Stops/LabA")).ExtractTranslation()
    # Deck alignment must eventually come from the arrived AMR camera and deck frame.
    x, y, z = args.deck_center or (stop[0], stop[1], .75)
    pose = np.array((x, y, z + .083))
    model = Usd.Stage.Open(str(LAB / "M0609_2FG14_LTip.usd"))
    data = json.loads(model.GetDefaultPrim().GetCustomDataByKey("m0609Kinematics"))
    ik = ArmIK.__new__(ArmIK)
    ik.chain = [(i,np.array(p),np.array(r),np.array(a)) for i,p,r,a in data["chain"]]
    ik.chain[-1][1][2] += extension - .024
    ik.limits = np.array(data["limits"])
    rail = stage.GetPrimAtPath(f"{ROOM}/Stand")
    cross = rail.GetAttribute("hospital:railCrossTravelM")
    x_limit = cross.Get() if cross else 0.
    if not -x_limit <= args.rail_x <= 0.:
        parser.error(f"--rail-x must be between {-x_limit:.3f} and 0")
    travel = rail.GetAttribute("hospital:railTravelM").Get()
    offsets = sorted(np.linspace(-travel/2, travel/2, 21), key=abs)
    for offset in offsets:
        frame = Gf.Matrix4d(base_pose)
        frame.SetTranslateOnly(frame.ExtractTranslation()+Gf.Vec3d(args.rail_x,float(offset),0))
        inverse = frame.GetInverse()
        above = pose + np.array([0.,0.,.15])
        try:
            q = ik.solve(np.array(inverse.Transform(Gf.Vec3d(*above))),np.zeros(6),restarts=True)
            for point in np.linspace(above,pose,21):
                q = ik.solve(np.array(inverse.Transform(Gf.Vec3d(*point))),q)
        except RuntimeError:
            continue
        print(f"IK PASS: rail X={args.rail_x:+.3f} Y={offset:+.3f} m; rack center x={x:.3f}, y={y:.3f}; TCP z={pose[2]:.3f}")
        return 0
    print(f"IK FAIL: no approach from above at x={x:.3f}, y={y:.3f} in the sampled rail range")
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
