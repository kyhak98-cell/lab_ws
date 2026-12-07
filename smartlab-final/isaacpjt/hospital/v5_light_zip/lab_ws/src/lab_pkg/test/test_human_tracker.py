import math
import json
from pathlib import Path
import numpy as np
import pytest
import yaml
from lab_pkg.human_tracker import MultiTracker, cardinal, clusters, rotate
from lab_pkg.social_cost_math import social_grid
from lab_pkg.nav_safety import footprint_inflation_radius

ROOT = Path(__file__).resolve().parents[1]


@pytest.mark.parametrize('velocity,label', [((.6,0),'RIGHT'), ((-.6,0),'LEFT'), ((0,.3),'UP'), ((0,-.3),'DOWN'), ((0,0),'STILL')])
def test_cardinal_motion(velocity,label):
    tracker = MultiTracker()
    for i in range(21):
        t = i*.1
        tracker.update(t, [np.array([7.,3.])+np.array(velocity)*t])
    state = tracker.states(t)[0]
    assert state['direction'] == label
    assert state['speed'] == pytest.approx(np.linalg.norm(velocity), abs=.03)
    assert np.allclose([state['x'],state['y']], np.array([7.,3.])+np.array(velocity)*t, atol=.03)


def test_turn_reverse_stop_restart_two_ids():
    tr = MultiTracker()
    p, q = np.array([6.2,5.3]),np.array([9.3,.7])
    t = 0.
    id1 = None
    for v, n, expected in [((0,-.6),20,'DOWN'), ((.6,0),20,'RIGHT'), ((-.6,0),20,'LEFT'), ((0,0),30,'STILL'), ((0,.6),20,'UP')]:
        for i in range(n):
            t += .1
            p += np.array(v)*.1
            q += np.array([0,.3])*.1
            tr.update(t,[p,q] if i%2 else [q,p])
            if i>=7:
                a,b = sorted(tr.states(t), key=lambda s:s['x'])
                if id1 is None: id1 = a['id']
                assert a['id']==id1 and b['id']!=id1
                assert a['direction']==expected and b['direction']=='UP'


def test_two_clusters_static_extent_rejection():
    a = np.array([[6.4,2.0],[6.5,2.0],[6.6,2.05]])
    b = np.array([[8.4,3.],[8.5,3.],[8.6,3.05]])
    wall = np.column_stack((np.full(20,9.9), np.linspace(0.,2.,20)))
    c = clusters(np.vstack((a,b,wall)))
    assert len(c)==2
    assert np.allclose(c,[[6.5,2.],[8.5,3.]])
    assert clusters(np.empty((0,2))).shape==(0,2)


def test_odom_rotation_and_localization_jump_not_velocity():
    tr = MultiTracker()
    yaw = math.pi/2
    for i in range(20):
        t = i*.1
        pos = rotate(np.array([7.+.3*t,3.]),-yaw)
        tr.update(t,[pos],yaw)
    a = tr.states(t,(0.,0.),yaw)[0]
    b = tr.states(t,(.5,-.3),yaw)[0]
    assert a['direction']==b['direction']=='RIGHT'
    assert a['speed']==b['speed']
    assert b['x']-a['x']==pytest.approx(.5)
    assert b['y']-a['y']==pytest.approx(-.3)


def test_short_occlusion_keeps_id_and_stale_cost_expires():
    tr = MultiTracker()
    for i in range(12): tr.update(i*.1,[[6.2+i*.06,2.]])
    a = tr.states(1.1)[0]
    tr.update(1.45,[])
    b = tr.states(1.45)[0]
    assert a['id']==b['id'] and b['direction']=='UNKNOWN'
    tr.update(1.5,[[7.1,2.]])
    assert tr.states(1.5)[0]['id']==a['id']
    assert tr.states(2.31)==[]
    tr.update(2.4,[[8.,2.]])
    assert tr.states(2.4)==[]


def test_rewind_clears_history_and_duplicate_stamp():
    tr = MultiTracker()
    for i in range(10): tr.update(1.+i*.1,[[7,3+i*.03]])
    n = tr.tracks[0].hits
    tr.update(1.9,[[9,4]])
    assert tr.tracks[0].hits==n
    tr.update(.1,[[6.2,5.3]])
    assert tr.states(.1)==[] and tr.tracks[0].id==1


@pytest.mark.parametrize('vx,vy',[(.6,0),(-.6,0),(0,.6),(0,-.6)])
def test_rotated_compact_cost(vx,vy):
    xs,ys=np.meshgrid(np.arange(-2,2.01,.05),np.arange(-2,2.01,.05))
    free=np.ones(xs.shape,bool)
    cfg=yaml.safe_load((ROOT/'config/social_costmap.yaml').read_text())['social_costmap']['ros__parameters']
    shape={k:cfg[k] for k in ('sigma_side','sigma_front','sigma_rear','sigma_still','speed_gain','min_speed','peak','cutoff')}
    g=social_grid(xs,ys,[(0,0,vx,vy)],free,**shape)
    ux,uy=vx/.6,vy/.6
    def at(x,y): return g[np.argmin(abs(ys[:,0]-y)),np.argmin(abs(xs[0,:]-x))]
    assert at(ux,uy)>at(-ux,-uy)
    assert at(ux*1.6,uy*1.6)==0
    assert g.max()==92 and np.all(g<100)
    assert at(0,0)==92


def test_ambiguous_direction_is_not_diagonal():
    assert cardinal((.3,.3))=='UNKNOWN'
    assert cardinal((.11,0))=='UNKNOWN'
    assert cardinal((.01,.01))=='STILL'


def test_rpp_configuration_and_velocity_gate():
    cfg = yaml.safe_load((ROOT/'config/nav2_params.yaml').read_text())
    c = cfg['controller_server']['ros__parameters']
    assert c['controller_plugins'] == ['FollowPath']
    assert c['FollowPath']['plugin'] == 'nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController'
    assert c['FollowPath']['use_collision_detection']
    assert c['general_goal_checker']['xy_goal_tolerance']==.05 and c['general_goal_checker']['yaw_goal_tolerance']==.05
    assert 'nav2_regulated_pure_pursuit_controller' in (ROOT/'package.xml').read_text()
    assert 'python3-scipy' in (ROOT/'package.xml').read_text()
    assert '/cmd_vel_guard_input' in (ROOT/'launch/nav_lobby.launch.py').read_text()


def test_inflation_covers_asymmetric_padded_footprint():
    fp=[[.127,.25],[.127,-.25],[-.595,-.25],[-.595,.25]]
    radius=footprint_inflation_radius(fp,.02,.05,.6)
    assert radius>=math.hypot(.615,.27)+.05-1e-9
    assert radius==pytest.approx(.75)
    assert footprint_inflation_radius(fp,.02,.05,.9)==.9


def test_seed42_noisy_measurement_sequence():
    import sys
    from scipy.optimize import linear_sum_assignment
    sys.path.insert(0,str(ROOT/'sim'))
    from researcher_random import RandomResearchers
    r = RandomResearchers(json.loads((ROOT/'sim/researcher_routes.json').read_text()),
                          json.loads((ROOT/'sim/researcher_random.json').read_text()))
    tr = MultiTracker()
    rng = np.random.default_rng(42)
    labels={(1,0):'RIGHT',(-1,0):'LEFT',(0,1):'UP',(0,-1):'DOWN'}
    prev=None; errors=[]; correct=total=0; frames=0
    for i in range(1200):
        r.step(.1)
        truth=np.asarray([w.position for w in r.walkers.values()])
        z=truth+rng.normal(0,.012,truth.shape)
        tr.update(i*.1,z[::-1] if i%2 else z)
        states=tr.states(i*.1)
        if len(states)!=2: continue
        frames+=1
        estimates=np.asarray([[s['x'],s['y']] for s in states])
        d=np.linalg.norm(truth[:,None,:]-estimates[None,:,:],axis=2)
        a,b=linear_sum_assignment(d)
        errors.extend(d[a,b])
        ids=tuple(states[j]['id'] for j in b)
        assert prev is None or prev==ids
        prev=ids
        for w,j in zip(r.walkers.values(),b):
            correct += states[j]['direction']==(labels[w.direction] if w.moving else 'STILL')
            total+=1
    assert frames>=1195
    assert np.mean(errors)<.04
    assert correct/total>.85
    print(f'SYNTHETIC seed42: {frames}/1200 two-track frames; mean error {np.mean(errors):.4f} m; state match {correct/total:.1%}; 0 ID switches')


def test_synthetic_scan_real_map_outside_old_lanes():
    from PIL import Image
    from lab_pkg.human_tracker import scan_candidates
    from lab_pkg.social_cost_math import free_clearance_mask
    image=np.array(Image.open(ROOT/'maps/hospital_lobby.png').convert('L'))[::-1]
    mask=free_clearance_mask(np.where(image==254,0,100),.05,.12)
    sensor=np.array([7.7,3.0]); yaw=.35
    centers=np.array([[7.15,4.4],[8.35,1.6],[4.8,3.]])
    angles=-math.pi+np.arange(720)*2*math.pi/720+yaw
    ray=np.column_stack((np.cos(angles),np.sin(angles)))
    ranges=np.full(720,np.inf)
    for p in centers:
        d=p-sensor; proj=ray@d; disc=proj**2-(d@d-.22**2)
        good=(disc>=0)&(proj>0)
        ranges[good]=np.minimum(ranges[good],proj[good]-np.sqrt(disc[good]))
    myaw=.7; mt=np.array([2.,-1.]); odom_sensor=rotate(sensor-mt,-myaw)
    pose=(*odom_sensor,yaw-myaw)
    cs=scan_candidates(ranges,-math.pi,2*math.pi/720,.3,8.,pose,pose,(*mt,myaw),
                       np.array([-.65,-.3]),np.array([.18,.3]),[5.5,0,10,6],
                       [-.5,-.5],.05,mask)
    mapped=rotate(cs,myaw)+mt
    assert len(mapped)==2
    assert all(min(np.linalg.norm(c-p) for c in mapped)<.25 for p in centers[:2])


