import numpy as np
import yaml
from pathlib import Path
from lab_pkg.social_cost_math import LaneTrack, candidate_center, free_clearance_mask, social_grid

ROOT = Path(__file__).resolve().parents[1]
X, Y = np.meshgrid(np.arange(-2, 2.01, .05), np.arange(-2, 2.01, .05))
FREE = np.ones(X.shape, dtype=bool)

def at(grid, x, y):
    return grid[np.argmin(abs(Y[:,0]-y)), np.argmin(abs(X[0,:]-x))]

def test_stationary_cost_symmetric_and_nonlethal():
    g = social_grid(X,Y,[(0,0,0)],FREE)
    assert at(g,0,0)==92 and g.max()<100
    assert at(g,0,.5)==at(g,0,-.5)>at(g,0,1.)

def test_motion_direction_and_speed():
    a = social_grid(X,Y,[(0,0,.3)],FREE)
    b = social_grid(X,Y,[(0,0,.6)],FREE)
    c = social_grid(X,Y,[(0,0,-.6)],FREE)
    assert at(b,0,1.)>at(a,0,1.)>at(a,0,-1.)
    assert at(c,0,-1.)==at(b,0,1.)

def test_empty_old_cost_cleared_and_unknown_preserved():
    f=FREE.copy(); f[0,0]=False
    g=social_grid(X,Y,[],f)
    assert g[0,0]==-1 and np.all(g[f]==0)

def test_overlap_max_not_sum():
    a=social_grid(X,Y,[(0,0,.6)],FREE)
    b=social_grid(X,Y,[(.5,.5,0)],FREE)
    c=social_grid(X,Y,[(0,0,.6),(.5,.5,0)],FREE)
    assert np.array_equal(c,np.maximum(a,b))

def test_track_stale_stationary_and_motion():
    t=LaneTrack()
    for i in range(5): t.update(i*.1,0,i*.06)
    assert abs(t.state(.4)[2]-.6)<1e-6 and t.state(1.1) is None
    t=LaneTrack()
    for i in range(5): t.update(i*.1,0,0)
    assert t.state(.4)==(0.,0.,0.)
    t.update(.1,0,0)
    assert t.state(.1) is None

def test_filter_and_cluster():
    d=np.zeros((13,13),dtype=int); d[4,4]=100
    m=free_clearance_mask(d,.05,.12)
    assert not m[4,4] and not m[4,6] and m[4,7]
    pts=np.array([[0,0],[.1,.1],[.05,.05],[0,2],[0,2.1],[.1,2.1]])
    assert np.allclose(candidate_center(pts,np.array([0,2])),[0,2.1])

def test_config_wiring():
    params=yaml.safe_load((ROOT/'config/nav2_params.yaml').read_text())
    local = params['local_costmap']['local_costmap']['ros__parameters']
    assert local['plugins'] == ['static_layer', 'obstacle_layer', 'social_layer', 'inflation_layer']
    assert local['use_maximum'] and not local['trinary_costmap']
    assert local['social_layer']['map_topic'] == '/social_map'
    global_map = params['global_costmap']['global_costmap']['ros__parameters']
    assert global_map['plugins'] == ['static_layer', 'obstacle_layer', 'social_layer', 'inflation_layer']
    assert global_map['social_layer']['map_topic'] == '/global_social_map'
    cm=yaml.safe_load((ROOT/'config/collision_monitor.yaml').read_text())['collision_monitor']['ros__parameters']
    assert cm['observation_sources']==['scan'] and 'predicted' not in cm
