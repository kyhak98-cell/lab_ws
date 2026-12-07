"""Check vertical approach IK for the inverted Lab A robot."""

import argparse
import json
from pathlib import Path
import sys

import numpy as np
from pxr import Gf, Usd, UsdGeom

HERE = Path(__file__).resolve().parent
LAB = HERE.parent / "specimen_lab"
sys.path.insert(0, str(LAB))
from m0609_2fg14_l_tip import ArmIK

MAP = HERE.parents[2] / (
    "2026-11-27/https-chatgpt-com-share-6b094871-1198/outputs/"
    "객체탐지/09_새맵_탁자상판_회색/hospital_lobby_shared_reach.usda"
)
STAND = "/Hospital/Furniture/LabA/Stand"


def check(height, stage):
    robot_path = f"{STAND}/ArmMount/M0609_2FG14/M0609"
    extension = stage.GetPrimAtPath(robot_path + "/VacuumRackTool").GetAttribute("guided:tcpExtensionM").Get()
    model = Usd.Stage.Open(str(LAB / "M0609_2FG14_LTip.usd"))
    data = json.loads(model.GetDefaultPrim().GetCustomDataByKey("m0609Kinematics"))
    ik = ArmIK.__new__(ArmIK)
    ik.chain = [(i,np.array(p),np.array(r),np.array(a)) for i,p,r,a in data["chain"]]
    ik.chain[-1][1][2] += extension - .024
    ik.limits = np.asarray(data["limits"])

    cache = UsdGeom.XformCache()
    dock = cache.GetLocalToWorldTransform(stage.GetPrimAtPath("/Hospital/AMR/Stops/LabA")).ExtractTranslation()
    bay = cache.GetLocalToWorldTransform(
        stage.GetPrimAtPath("/Hospital/Furniture/LabA/InspectionStation/Bay_1")).ExtractTranslation()
    rack = cache.GetLocalToWorldTransform(stage.GetPrimAtPath("/Hospital/StageRacks/LabA_3")).ExtractTranslation()
    # Bay 1's bottom is raised by the instrument chassis and tray. The output
    # rack origin is its corner, so offset to the center of its 3×4 slots.
    targets = (
        ("AMR", (dock[0], dock[1], .833), -.32),
        ("bay 1", (bay[0], bay[1], bay[2]+.012+.084), 0.),
        ("output rack 1", (rack[0]+.06,rack[1]+.04,.834), 0.),
    )
    # Preserve the mount's yaw of 180° and flip it about local X.
    world_from_base = np.diag([-1.,1.,-1.])
    world_tool = np.diag([1.,-1.,-1.])
    orientation = world_from_base.T @ world_tool
    ok = True
    for name, xyz, slide in targets:
        rail_y = float(np.clip(xyz[1] - 4.5, -.70, .70))
        origin = np.array([12.53+slide,4.5+rail_y,height])
        start = np.asarray(xyz)+[0.,0.,.12]
        previous = np.zeros(6)
        try:
            for i, pose in enumerate(np.linspace(start,np.asarray(xyz),13)):
                previous = ik.solve(world_from_base.T @ (pose-origin), previous,
                                    restarts=i==0, orientation=orientation,
                                    clearance=lambda points: np.min(points[:,2]) > -.02)
        except RuntimeError:
            print(f"IK FAIL: z={height:.3f} {name}",flush=True)
            ok = False
        else:
            print(f"IK PASS: z={height:.3f} {name}, X={slide:+.3f} Y={rail_y:+.3f}",flush=True)
    return ok


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--height",type=float,nargs="+",default=[1.45,1.55,1.65])
    args = parser.parse_args()
    stage = Usd.Stage.Open(str(MAP))
    return int(not any([check(z,stage) for z in args.height]))


if __name__ == "__main__":
    raise SystemExit(main())
