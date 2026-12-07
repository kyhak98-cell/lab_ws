import importlib.util
import json
import math
from pathlib import Path
import pytest

SIM = Path(__file__).resolve().parents[1] / 'sim'
spec = importlib.util.spec_from_file_location('hospital_runtime', SIM / 'hospital_environment_runtime.py')
rt = importlib.util.module_from_spec(spec)
spec.loader.exec_module(rt)
ROUTES = json.loads((SIM / 'researcher_routes.json').read_text())

@pytest.mark.parametrize('name', list(ROUTES))
def test_route_cycle(name):
    r = ROUTES[name]
    lengths = [math.dist(a,b) for a,b in zip(r['points'],r['points'][1:])]
    total = sum(lengths)
    travel = total / r['speed']
    pose = lambda t: rt.route_pose(r, lengths, total, t)
    assert pose(0)[:2] == pytest.approx(r['points'][0])
    assert math.dist(pose(.1)[:2], pose(0)[:2]) == pytest.approx(r['speed'] * .1)
    assert pose(travel + 1)[:2] == pytest.approx(r['points'][-1])
    assert not pose(travel + 1)[3]
    assert pose(travel + 3.1)[3]
    assert math.dist(pose(travel + 3.1)[:2], r['points'][-1]) == pytest.approx(r['speed'] * .1)
    assert pose(2 * travel + 4)[:2] == pytest.approx(r['points'][0])
    assert not pose(2 * travel + 4)[3]
    assert pose(2 * travel + 6.1)[3]

def test_researcher_count_and_start():
    assert list(ROUTES) == ['Researcher_02', 'Researcher_03']
    assert ROUTES['Researcher_02']['points'] == [[6.375, 5.3], [6.375, 0.7]]
    assert ROUTES['Researcher_03']['points'] == [[9.125, 0.7], [9.125, 5.3]]
    assert [r['speed'] for r in ROUTES.values()] == [0.6, 0.3]
    assert all(r['wait'] == 3 for r in ROUTES.values())


def test_asset_matches_route():
    import re
    asset = (SIM.parent / 'assets/hospital_lobby_shared_reach.usda').read_text()
    block = asset.split('def Xform "Researchers"', 1)[1].split('def Xform "Lighting"', 1)[0]
    assert re.findall(r'def Xform "(Researcher_\d+(?:_Collision)?)"', block) == [n for name in ROUTES for n in (name,name+'_Collision')]
    for name, r in ROUTES.items():
        segment = block.split(f'def Xform "{name}"',1)[1].split('def Xform "Researcher_',2)
        visual, collider = segment[:2]
        x,y = r['points'][0]
        for part in (visual, collider):
            assert f'xformOp:translate = ({x}, {y}, 0)' in part
            yaw = 180 if r['points'][1][1]<y else 0
            assert f'float xformOp:rotateZ = {yaw}\n' in part
        assert f'hospital:speedMps = {r["speed"]}' in visual
        assert 'hospital:waitSeconds = 3' in visual
        assert 'physics:kinematicEnabled = 1' in collider
    assert block.count('physics:kinematicEnabled = 1') == 2


@pytest.mark.parametrize('name', list(ROUTES))
def test_corridor_route_clearance(name):
    from PIL import Image
    image = Image.open(SIM.parent / 'maps/hospital_lobby.png').convert('L')
    assert image.size == (290, 140)
    x0 = ROUTES[name]['points'][0][0]
    for ix in range(image.width):
        x = -.5 + (ix + .5) * .05
        if abs(x - x0) > .325:
            continue
        for iy in range(image.height):
            y = -.5 + (image.height - iy - .5) * .05
            if .375 <= y <= 5.625:
                assert image.getpixel((ix, iy)) == 254


@pytest.mark.parametrize('name', list(ROUTES))
def test_timing_and_heading(name):
    r=ROUTES[name]; total=math.dist(*r['points']); travel=total/r['speed']; period=2*travel+6
    assert total == pytest.approx(4.6)
    assert period == pytest.approx((64/3) if name=='Researcher_02' else (110/3))
    yaw = -180 if name=='Researcher_02' else 0
    for time,y,heading,moving in [(0,r['points'][0][1],yaw,True), (travel/2,3,yaw,True), (travel+1,r['points'][1][1],yaw,False), (travel+3+travel/2,3,yaw+180,True), (2*travel+4,r['points'][0][1],yaw+180,False), (period+.1,r['points'][0][1]+(.1*r['speed'] if name=='Researcher_03' else -.1*r['speed']),yaw,True)]:
        pose=rt.route_pose(r,[total],total,time)
        assert pose[:2] == pytest.approx((r['points'][0][0],y))
        assert pose[2] == pytest.approx(heading)
        assert pose[3] is moving


def test_two_lanes_disjoint():
    assert abs(ROUTES['Researcher_02']['points'][0][0]-ROUTES['Researcher_03']['points'][0][0]) == pytest.approx(2.75)
    assert all(r['points'][0][0]==r['points'][1][0] for r in ROUTES.values())


def test_original_visual_restored():
    source = (SIM / 'hospital_environment_runtime.py').read_text()
    assert 'MedicalCharacter' not in source
    assert 'researcher_character' not in source
    asset = (SIM.parent / 'assets/hospital_lobby_shared_reach.usda').read_text()
    block = asset.split('def Xform "Researchers"',1)[1].split('def Xform "Lighting"',1)[0]
    for name in ROUTES:
        visual = block.split(f'def Xform "{name}"',1)[1].split(f'def Xform "{name}_Collision"',1)[0]
        for part in ('Coat', 'Head', 'ArmL', 'ArmR', 'LegL', 'LegR'):
            assert f'"{part}"' in visual
        assert 'token visibility = "invisible"' not in visual
        assert '</Hospital/Materials/Coat>' in visual
