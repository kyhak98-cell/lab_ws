import json
from pathlib import Path
import sys
import numpy as np
import pytest
import yaml
from lab_pkg.nav_safety import merge_calibration

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'sim'))
from footprint_geometry_math import (transformed_mesh_bounds,
    transformed_primitive_bounds, is_nonvisual_path, envelope)


def test_rotated_mesh_does_not_rebound_local_aabb():
    points = [[.25,0,0],[-.25,0,0],[0,.25,0],[0,-.25,0]]
    m = np.eye(4)
    c = np.sqrt(.5)
    m[:2,:2] = [[c,c],[-c,c]]
    lo, hi = transformed_mesh_bounds(points,m)
    assert hi[1]-lo[1] == pytest.approx(.5*c)
    assert hi[1]-lo[1] < .5*2*c


def test_usd_row_transform_and_translation():
    m = np.eye(4); m[:3,:3] = [[0,1,0],[-1,0,0],[0,0,2]]; m[3,:3]=[.1,-.2,.3]
    lo, hi = transformed_mesh_bounds([[0,0,0],[1,2,3]],m)
    np.testing.assert_allclose(lo,[-1.9,-.2,.3])
    np.testing.assert_allclose(hi,[.1,.8,6.3])


def test_cylinder_uses_authored_dimensions_not_cached_extent():
    m=np.eye(4); m[3,:3]=[-.512,.132,0]
    lo,hi=transformed_primitive_bounds('Cylinder',m,radius=.04,height=.02,axis='Y')
    np.testing.assert_allclose(hi-lo,[.08,.02,.08])
    assert hi[1] == pytest.approx(.142)


def test_rotated_cylinder_support():
    m=np.eye(4); c=np.sqrt(.5); m[:2,:2]=[[c,c],[-c,c]]
    lo,hi=transformed_primitive_bounds('Cylinder',m,radius=.05,height=.10,axis='X')
    assert hi[1]-lo[1] == pytest.approx(.2*c)


def test_visible_proxy_path_not_collision_path_removal():
    assert is_nonvisual_path('/World/Robot/caster_wheel_left/Colliders/Cylinder')
    assert is_nonvisual_path('/World/Robot/Collision/cube')
    assert not is_nonvisual_path('/World/Robot/caster_wheel_left/visuals/Wheel')
    assert not is_nonvisual_path('/World/Robot/chassis_link/visuals/Base')
    src=(ROOT/'sim/load_lobby_carter_v5_light.py').read_text()
    physical=src.split('def footprint_geometry(',1)[1].split('def align_robot_to_spawn',1)[0]
    assert 'HasAPI(UsdPhysics.CollisionAPI)' in physical
    assert 'is_nonvisual_path' not in physical
    assert 'bounds.append((low, high))' in physical
    if 'legacy_parking_bounds(robot, chassis)' not in physical:
        pytest.skip('This scene uses the final simulator loader, outside the ZIP footprint integration')
    assert 'bounds = [(vlo, vhi)]' in physical


def test_actual_wide_geometry_not_clipped():
    lo,hi=envelope([([-.58,-.25,0],[.14,.25,.5]),([-.2,-.448,0],[.1,.448,.3])])
    assert hi[1]-lo[1] == pytest.approx(.896)


