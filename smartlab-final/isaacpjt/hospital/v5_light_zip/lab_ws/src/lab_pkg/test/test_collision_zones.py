import json
from pathlib import Path
import pytest
import yaml
from lab_pkg.collision_zones import build_collision_monitor
from lab_pkg.nav_safety import merge_calibration
ROOT = Path(__file__).resolve().parents[1]

def test_geometry_and_direction():
    cfg=yaml.safe_load((ROOT/'config/collision_monitor.yaml').read_text())
    params=yaml.safe_load((ROOT/'config/nav2_params.yaml').read_text())
    points=yaml.safe_load((ROOT/'maps/hospital_lobby_points.yaml').read_text())
    for width in (.5,.9,None):
        merged,_=merge_calibration(params, points, footprint_width=width)
        local=merged['local_costmap']['local_costmap']['ros__parameters']
        c=build_collision_monitor(local['footprint'],local['footprint_padding'],cfg)['collision_monitor']['ros__parameters']
        x,y=zip(*json.loads(local['footprint']))
        g = cfg['zone_geometry']
        for name, v, front, rear, side in [('forward_fast',.3,g['stop_forward'],0,g['stop_side_fast']),('reverse_fast',-.2,0,g['stop_reverse'],g['stop_side_fast']),('forward_low',.05,g['stop_forward_low'],0,g['stop_side']),('reverse_low',-.05,0,g['stop_reverse_low'],g['stop_side']),('fallback',0,0,0,g['stop_side'])]:
            z=c['StopZone']
            for omega in (-.5,0,.5):
                selected=next(k for k in z['velocity_polygons'] if z[k]['linear_min']<=v<=z[k]['linear_max'] and z[k]['theta_min']<=omega<=z[k]['theta_max'])
                assert selected==name
            a,b=zip(*json.loads(z[name]['points']))
            assert max(a)==pytest.approx(max(x)+.02+front)
            assert min(a)==pytest.approx(min(x)-.02-rear)
            assert max(b)==pytest.approx(max(y)+.02+side)
            assert min(b)==pytest.approx(min(y)-.02-side)
        assert c['cmd_vel_in_topic']=='/cmd_vel_smoothed'
        assert c['cmd_vel_out_topic']=='/cmd_vel'
        assert c['scan']['topic']=='/scan'
        assert c['enable_stamped_cmd_vel'] is False
        assert c['source_timeout']>0
        assert c['SlowZone']['slowdown_ratio']==.5
    assert 'points' not in cfg['collision_monitor']['ros__parameters']['FootprintApproach']

def test_bad_footprint_rejected():
    cfg=yaml.safe_load((ROOT/'config/collision_monitor.yaml').read_text())
    with pytest.raises(ValueError):
        build_collision_monitor('[[50,50]]',.02,cfg)
