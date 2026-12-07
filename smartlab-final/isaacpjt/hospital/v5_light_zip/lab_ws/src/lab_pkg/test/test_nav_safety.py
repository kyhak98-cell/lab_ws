import copy
import json
from pathlib import Path
import yaml
from lab_pkg.nav_safety import merge_calibration, valid_footprint, nominal_footprint

ROOT = Path(__file__).resolve().parents[1]


def test_runtime_calibration():
    params = yaml.safe_load((ROOT/'config/nav2_params.yaml').read_text())
    points = yaml.safe_load((ROOT/'maps/hospital_lobby_points.yaml').read_text())
    points['send_goal']['ros__parameters']['base_offset_x'] = .223497071
    bad = '[[49.488,50.132],[49.488,-50.132],[-50.512,-50.132],[-50.512,50.132]]'
    for value in (None, bad, json.dumps(nominal_footprint(.223497071))):
        c = copy.deepcopy(points)
        if value is not None:
            for name in ('local_costmap','global_costmap'):
                c[name] = {name:{'ros__parameters':{'footprint':value}}}
        result, warnings = merge_calibration(copy.deepcopy(params), c)
        local = result['local_costmap']['local_costmap']['ros__parameters']
        glob = result['global_costmap']['global_costmap']['ros__parameters']
        assert valid_footprint(local['footprint'])
        assert local['footprint'] == glob['footprint']
        assert local['plugins'] == params['local_costmap']['local_costmap']['ros__parameters']['plugins']
        assert result['amcl']['ros__parameters']['initial_pose'] == c['amcl']['ros__parameters']['initial_pose']
        assert bool(warnings) == (value is None or value == bad)


def test_explicit_width_preserves_longitudinal_bounds_and_other_settings():
    params = yaml.safe_load((ROOT/'config/nav2_params.yaml').read_text())
    points = yaml.safe_load((ROOT/'maps/hospital_lobby_points.yaml').read_text())
    points['send_goal']['ros__parameters']['base_offset_x'] = .223497071
    points['send_goal']['ros__parameters']['base_offset_y'] = 0.0
    wide = [[.14071644881234643,.4478792902210503],[.14071644881234643,-.4478792902210513],[-.595,-.4478792902210513],[-.595,.4478792902210503]]
    for name in ('local_costmap','global_costmap'):
        points[name] = {name:{'ros__parameters':{'footprint':json.dumps(wide)}}}
    auto, _ = merge_calibration(copy.deepcopy(params), points)
    fixed, warnings = merge_calibration(copy.deepcopy(params), points, footprint_width=.5)
    assert json.loads(auto['local_costmap']['local_costmap']['ros__parameters']['footprint']) == wide
    for name in ('local_costmap','global_costmap'):
        got = fixed[name][name]['ros__parameters']
        assert json.loads(got['footprint']) == [[wide[0][0],.25],[wide[0][0],-.25],[-.595,-.25],[-.595,.25]]
        assert got['footprint_padding'] == params[name][name]['ros__parameters']['footprint_padding']
        assert got['plugins'] == params[name][name]['ros__parameters']['plugins']
    assert fixed['controller_server'] == params['controller_server']
    assert fixed['amcl']['ros__parameters']['initial_pose'] == points['amcl']['ros__parameters']['initial_pose']
    assert warnings
    import pytest
    for bad in (.1, 2., float('nan')):
        with pytest.raises(ValueError):
            merge_calibration(copy.deepcopy(params), points, footprint_width=bad)
