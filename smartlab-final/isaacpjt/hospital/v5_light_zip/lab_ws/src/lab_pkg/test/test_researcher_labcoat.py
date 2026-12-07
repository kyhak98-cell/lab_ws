import importlib.util
from pathlib import Path
import numpy as np
import pytest

spec = importlib.util.spec_from_file_location('researcher_labcoat', Path(__file__).resolve().parents[1]/'sim/researcher_labcoat.py')
mod = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mod)


def sample(swing=0):
    joints={}
    for side, sign in [('left',-1),('right',1)]:
        joints.update({side+'_arm': [sign*.19,0,1.40], side+'_forearm':[sign*.24,sign*swing,1.15], side+'_hand':[sign*.25,sign*swing*1.5,.94], side+'_thigh':[sign*.10,0,.90], side+'_shin':[sign*.12,-sign*swing,.47]})
    return joints


def test_coat_geometry():
    a,b=mod.coat_geometry(sample()),mod.coat_geometry(sample(.12))
    for name,(points,faces) in a.items():
        assert np.isfinite(points).all()
        assert faces==b[name][1]
        assert all(0<=i<len(points) for face in faces for i in face)
    p=np.asarray(a['Coat'][0])
    assert p[:,2].min()==pytest.approx(.59)
    assert p[:,2].max()==pytest.approx(1.475)
    assert not np.allclose(p,b['Coat'][0])


def test_bad_fit():
    j=sample(); j['right_arm']=j['left_arm']
    with pytest.raises(ValueError): mod.coat_geometry(j)
