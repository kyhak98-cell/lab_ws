import importlib.util
import math
from pathlib import Path
import pytest

spec = importlib.util.spec_from_file_location('researcher_character', Path(__file__).resolve().parents[1]/'sim/researcher_character.py')
mod = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mod)

@pytest.mark.parametrize('speed', [1., .5, .6, .3])
def test_gait_idle_and_reverse(speed):
    travel=4.6/speed
    wait=3.
    assert mod.gait(0.,speed,travel,wait)[1] == 0.
    assert mod.gait(travel+1,speed,travel,wait)==(0.,0.)
    assert mod.gait(2*travel+wait+1,speed,travel,wait)==(0.,0.)
    assert mod.gait(.3,speed,travel,wait)[1] > 0.
    assert mod.gait(travel+wait+.3,speed,travel,wait)==pytest.approx(mod.gait(.3,speed,travel,wait))
    assert mod.gait(2*(travel+wait)+.3,speed,travel,wait)==pytest.approx(mod.gait(.3,speed,travel,wait))

def test_joint_names():
    joints=['Root/LeftUpLeg','Root/LeftUpLeg/LeftLeg','Root/LeftShoulder','Root/LeftShoulder/LeftArm','Root/LeftShoulder/LeftArm/LeftForeArm','Root/RightUpLeg','Root/RightUpLeg/RightLeg','Root/RightArm','Root/RightArm/RightForeArm']
    assert [mod.find_joint(joints,'left',k) for k in ['thigh','shin','arm','forearm']]==[0,1,3,4]
    assert [mod.find_joint(joints,'right',k) for k in ['thigh','shin','arm','forearm']]==[5,6,7,8]
    assert mod.find_joint(['Root'], 'left','arm') is None
