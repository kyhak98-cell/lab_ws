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
