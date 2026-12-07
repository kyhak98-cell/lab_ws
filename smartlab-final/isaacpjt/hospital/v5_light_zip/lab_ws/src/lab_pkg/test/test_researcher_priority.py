import importlib.util
import math
from pathlib import Path
import json
import pytest

SIM = Path(__file__).resolve().parents[1] / 'sim'
spec = importlib.util.spec_from_file_location('runtime', SIM/'hospital_environment_runtime.py')
rt = importlib.util.module_from_spec(spec)
spec.loader.exec_module(rt)
ROUTES = json.loads((SIM/'researcher_routes.json').read_text())
BOUNDS = (-.4, -.45, .4, .45)
RADIUS = math.hypot(.15,.12)

@pytest.mark.parametrize('name', list(ROUTES))
def test_researcher_priority_and_pause(name):
    r = ROUTES[name]
    total = math.dist(*r['points'])
    x = r['points'][0][0]
    phase = (total/2)/r['speed']
    phase2, blocked = rt.advance_researcher(r,[total],total,phase,.05,
        (x+.75,3.,0.),BOUNDS,RADIUS)
    assert not blocked and phase2 == pytest.approx(phase+.05)
    phase3, blocked = rt.advance_researcher(r,[total],total,phase,.05,
        (x,3.,0.),BOUNDS,RADIUS)
    assert blocked and phase3 == phase
    for _ in range(100):
        phase3, blocked = rt.advance_researcher(r,[total],total,phase3,.05,
            (x,3.,0.),BOUNDS,RADIUS)
    assert phase3 == phase
    phase4, blocked = rt.advance_researcher(r,[total],total,phase3,.05,
        (x+2.,3.,0.),BOUNDS,RADIUS)
    assert not blocked
    assert math.dist(rt.route_pose(r,[total],total,phase4)[:2],
        rt.route_pose(r,[total],total,phase)[:2]) == pytest.approx(r['speed']*.05)
    assert rt.advance_researcher(r,[total],total,phase,.05,None,BOUNDS,RADIUS) == (phase,True)


def test_swept_collision_and_rotation():
    assert rt.segment_hits_vehicle((-2,0),(2,0),(0,0,0),BOUNDS,RADIUS)
    assert not rt.segment_hits_vehicle((-.8,-1),(-.8,1),(0,0,0),BOUNDS,RADIUS)
    asym = (-.6,-.25,.15,.25)
    assert rt.segment_hits_vehicle((0,-.7),(0,-.65),(0,0,math.pi/2),asym,RADIUS)
    assert not rt.segment_hits_vehicle((0,.7),(0,.65),(0,0,math.pi/2),asym,RADIUS)


def test_motion_padding_and_frame_cap():
    r=ROUTES['Researcher_02']; total=math.dist(*r['points']); phase=total/2/r['speed']; x=r['points'][0][0]
    assert rt.advance_researcher(r,[total],total,phase,.05,(x,1.8,0),BOUNDS,RADIUS,.2)[1]
    new,blocked=rt.advance_researcher(r,[total],total,phase,5,(x+2,3,0),BOUNDS,RADIUS)
    assert not blocked and new-phase == pytest.approx(.1)
