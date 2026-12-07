import json
import math
from pathlib import Path
import sys
import pytest

SIM = Path(__file__).resolve().parents[1] / 'sim'
sys.path.insert(0, str(SIM))
from researcher_random import RandomResearchers, DIRECTIONS, point_segment_distance

ROUTES = json.loads((SIM / 'researcher_routes.json').read_text())
CONFIG = json.loads((SIM / 'researcher_random.json').read_text())


def test_sampled_wait():
    system = RandomResearchers(ROUTES, CONFIG, seed=8)
    w = system.walkers['Researcher_02']
    w.move_left = .05
    system.step(.05)
    assert w.paused and 2 <= w.wait_left <= 3
    pos = w.position
    duration = w.wait_left
    for _ in range(int(duration/.05)):
        system.step(.05)
        assert w.position == pos and w.paused
    system.step(w.wait_left)
    assert not w.paused and w.position == pos
    system.step(.05)
    assert math.dist(w.position, pos) == pytest.approx(w.speed*.05)
    assert w.direction in DIRECTIONS


@pytest.mark.parametrize('seed', [1, 2, 3, 4, 5])
def test_shared_corridor_and_spacing(seed):
    system = RandomResearchers(ROUTES, CONFIG, seed=seed)
    directions = {name: set() for name in ROUTES}
    positions = {name: [] for name in ROUTES}
    for _ in range(12000):
        previous_speed = {name: w.speed for name,w in system.walkers.items()}
        previous = {name: w.position for name,w in system.walkers.items()}
        system.step(.05)
        for name,w in system.walkers.items():
            assert system.inside(w.position)
            assert math.dist(previous[name], w.position) <= max(previous_speed[name], w.speed)*.05+1e-8
            assert w.direction in DIRECTIONS
            if w.moving:
                directions[name].add(w.direction)
            positions[name].append(w.position)
        a,b = [w.position for w in system.walkers.values()]
        assert math.dist(a,b) >= CONFIG['min_center_separation']-1e-8
    for name, ds in directions.items():
        assert ds == set(DIRECTIONS)
        xs = [p[0] for p in positions[name]]
        assert min(xs) < 7.5 < max(xs)


def test_head_on_collision_avoidance():
    system = RandomResearchers(ROUTES, CONFIG, seed=9)
    a,b = system.walkers.values()
    a.position, b.position = (7., 3.), (7.75, 3.)
    a.direction,b.direction = (1,0),(-1,0)
    a.choose_direction = b.choose_direction = False
    a.initial_direction_pending = b.initial_direction_pending = False
    system.step(.05)
    assert math.dist(a.position,b.position) >= .75-1e-9
    assert a.direction != (1,0)


def test_amr_safety_veto():
    system = RandomResearchers(ROUTES, CONFIG, seed=10)
    before = [w.position for w in system.walkers.values()]
    system.step(.1, lambda *_: False)
    assert [w.position for w in system.walkers.values()] == before
    assert all(w.blocked for w in system.walkers.values())
    system.step(.1)
    assert all(w.moving for w in system.walkers.values())


def test_swept_segment():
    assert point_segment_distance((1,0), (0,0), (2,0)) == 0
    assert point_segment_distance((1,1), (0,0), (2,0)) == 1


def test_map_clearance():
    from PIL import Image
    im = Image.open(SIM.parent/'maps/hospital_lobby.png').convert('L')
    xmin,ymin,xmax,ymax = CONFIG['bounds']
    for i in range(im.width):
        x = -.5+(i+.5)*.05
        if not xmin-.35 <= x <= xmax+.35:
            continue
        for j in range(im.height):
            y = -.5+(im.height-j-.5)*.05
            if ymin-.35 <= y <= ymax+.35:
                assert im.getpixel((i,j)) == 254


def test_dwell_time_during_catch_up_cap():
    system = RandomResearchers(ROUTES, CONFIG, seed=4)
    w = system.walkers['Researcher_02']
    w.move_left = .05
    system.step(.05)
    before = w.position
    system.elapse_held_time(w.wait_left-.1)
    system.step(.1)
    assert not w.paused and w.position == before


def snapshot(system):
    return tuple((name, w.position, w.direction, w.move_left, w.wait_left,
                  w.walking_time, w.paused, w.moving, w.blocked,
                  w.initial_direction_pending, w.choose_direction)
                 for name, w in system.walkers.items())


def test_default_seed_reproducibility_and_reset():
    assert CONFIG['seed'] == 42
    a = RandomResearchers(ROUTES, CONFIG)
    b = RandomResearchers(ROUTES, CONFIG, seed='42')
    assert a.seed == b.seed == 42
    initial = snapshot(a)
    assert initial == snapshot(b)
    history = []
    for i in range(2400):
        allowed = lambda name, start, end: not (i % 100 < 5 and name == 'Researcher_02')
        a.step(.05, allowed)
        b.step(.05, allowed)
        assert snapshot(a) == snapshot(b)
        history.append(snapshot(a))
    reset = RandomResearchers(ROUTES, CONFIG)
    assert snapshot(reset) == initial
    for i, expected in enumerate(history):
        reset.step(.05, lambda name, start, end: not (i % 100 < 5 and name == 'Researcher_02'))
        assert snapshot(reset) == expected


def test_seed_override_changes_random_sequence():
    a = RandomResearchers(ROUTES, CONFIG)
    b = RandomResearchers(ROUTES, CONFIG, seed='43')
    assert b.seed == 43
    for _ in range(200):
        a.step(.05)
        b.step(.05)
    assert snapshot(a) != snapshot(b)


@pytest.mark.parametrize('seed', ['invalid', '4.2', 4.2, True, ''])
def test_invalid_seed_rejected(seed):
    with pytest.raises(ValueError, match='integer'):
        RandomResearchers(ROUTES, CONFIG, seed=seed)


def test_v5_corner_starts_and_move_durations():
    system = RandomResearchers(ROUTES, CONFIG)
    assert system.walkers['Researcher_02'].position == (6.2, 5.3)
    assert system.walkers['Researcher_03'].position == (9.3, .7)
    assert system.min_move == 5. and system.max_move == 8.
    assert system.seed == 42 and (system.min_wait, system.max_wait) == (2., 3.)
    assert all(5. <= w.move_left <= 8. for w in system.walkers.values())
    assert all(5. <= system.duration() <= 8. for _ in range(1000))
    assert ROUTES['Researcher_02']['points'][0] == [6.375, 5.3]
    assert ROUTES['Researcher_03']['points'][0] == [9.125, .7]


@pytest.mark.parametrize('seed', [1, 42, 43])
def test_initial_direction_fixed_and_reset(seed):
    for _ in range(2):
        system = RandomResearchers(ROUTES, CONFIG, seed=seed)
        a, b = system.walkers.values()
        assert a.direction == (0,-1) and b.direction == (0,1)
        for _ in range(20):
            system.step(.05)
            assert a.direction == (0,-1) and b.direction == (0,1)
        assert a.position == pytest.approx((6.2, 5.3 - a.speed))
        assert b.position == pytest.approx((9.3, .7 + b.speed))


def test_initial_direction_waits_if_unsafe():
    system = RandomResearchers(ROUTES, CONFIG)
    a = system.walkers['Researcher_02']
    system.step(.1, lambda name, start, end: name != 'Researcher_02' or end[1] >= start[1])
    assert a.position == (6.2,5.3) and a.initial_direction_pending and a.blocked
    system.step(.05)
    assert a.direction == (0,-1) and not a.initial_direction_pending
    assert a.position == pytest.approx((6.2, 5.3 - .05 * a.speed))


def test_initial_direction_never_detours_after_prolonged_hold():
    system = RandomResearchers(ROUTES, CONFIG)
    a = system.walkers['Researcher_02']
    allowed = lambda name,start,end: name != 'Researcher_02' or end[1] >= start[1]
    remaining = a.move_left
    for _ in range(600):
        system.step(.05,allowed)
        assert a.position == (6.2,5.3)
        assert a.direction == (0,-1) and a.initial_direction_pending
        assert a.blocked and a.waiting_for_amr and not a.moving
        assert a.move_left == remaining and a.walking_time == 0.
    system.step(.05)
    assert a.position == pytest.approx((6.2, 5.3 - .05 * a.speed))
    assert a.direction == (0,-1) and not a.initial_direction_pending
    assert a.blocked_seconds == 0. and not a.waiting_for_amr
    assert a.move_left == pytest.approx(remaining-.05)


@pytest.mark.parametrize('direction', DIRECTIONS)
def test_amr_conflict_waits_and_resumes_original_heading(direction):
    system=RandomResearchers(ROUTES,CONFIG)
    a,b=system.walkers.values()
    a.position=(7.,3.); a.direction=direction; a.initial_direction_pending=False
    a.choose_direction=False
    b.position=(9.,5.)
    remaining=a.move_left
    def allowed(name,start,end):
        return name!='Researcher_02' or (end[0]-start[0])*direction[0]+(end[1]-start[1])*direction[1] <= 0
    for _ in range(200):
        system.step(.05,allowed)
        assert a.position==(7.,3.) and a.direction==direction
        assert a.blocked and not a.moving and a.move_left==remaining
    system.step(.05)
    assert a.position==pytest.approx((7. + direction[0] * .05 * a.speed, 3. + direction[1] * .05 * a.speed))
    assert a.direction==direction and a.move_left==pytest.approx(remaining-.05)
    assert a.walking_time==pytest.approx(.05) and not a.waiting_for_amr


def test_new_random_heading_is_independent_of_amr():
    a_system=RandomResearchers(ROUTES,CONFIG)
    b_system=RandomResearchers(ROUTES,CONFIG)
    for system in (a_system,b_system):
        a,b=system.walkers.values()
        a.position=(7.,3.); b.position=(9.,5.)
        a.initial_direction_pending=False; a.choose_direction=True
    a_system.step(.05)
    desired=a_system.walkers['Researcher_02'].direction
    a=b_system.walkers['Researcher_02']; remaining=a.move_left
    def veto(name,start,end):
        return name!='Researcher_02' or (end[0]-start[0])*desired[0]+(end[1]-start[1])*desired[1] <= 0
    b_system.step(.05,veto)
    assert a.direction==desired and a.waiting_for_amr and a.position==(7.,3.)
    for _ in range(40):
        b_system.step(.05,veto)
        assert a.direction==desired and a.move_left==remaining
    b_system.step(.05)
    assert a.position==a_system.walkers['Researcher_02'].position


def test_amr_wait_does_not_turn_when_peer_temporarily_blocks():
    system=RandomResearchers(ROUTES,CONFIG)
    a,b=system.walkers.values()
    a.position=(7.,3.); b.position=(9.,5.)
    a.direction=(1,0); a.initial_direction_pending=False; a.choose_direction=False
    system.step(.05,lambda name,*_: name!='Researcher_02')
    b.position=(7.75,3.); b.paused=True; b.wait_left=3.
    system.step(.05)
    assert a.position==(7.,3.) and a.direction==(1,0) and a.waiting_for_amr
    b.position=(9.,5.)
    system.step(.05)
    assert a.position==pytest.approx((7. + .05 * a.speed, 3.)) and not a.waiting_for_amr


def test_boundary_turn_still_allowed_without_amr():
    system=RandomResearchers(ROUTES,CONFIG)
    a=system.walkers['Researcher_02']
    a.position=(9.3,3.); a.direction=(1,0)
    a.initial_direction_pending=False; a.choose_direction=False
    system.step(.05)
    assert a.direction!=(1,0) and a.moving and system.inside(a.position)


@pytest.mark.parametrize('safe_sides', [(-1, 1), (1,), (-1,), ()])
def test_head_on_pass_uses_only_clear_sides(safe_sides):
    seen = set()
    for seed in range(20):
        sim = RandomResearchers({'Researcher_02': ROUTES['Researcher_02']}, CONFIG, seed=seed)
        walker = sim.walkers['Researcher_02']
        walker.position, walker.direction = (7., 3.), (1, 0)
        def allowed(name, start, end):
            return any((end[1]-start[1])*side > 0 for side in safe_sides)
        sim.step(.05, allowed, amr_pose=(8., 3., math.pi))
        if safe_sides:
            assert walker.moving and walker.position[0] == 7.
            seen.add(walker.direction[1])
        else:
            assert walker.position == (7., 3.) and walker.waiting_for_amr
    assert seen == set(safe_sides)


@pytest.mark.parametrize('pose', [(8., 3., math.pi/2), (8., 3., 0), (7., 4., -math.pi/2), None])
def test_non_head_on_conflict_holds_heading(pose):
    sim = RandomResearchers({'Researcher_02': ROUTES['Researcher_02']}, CONFIG)
    walker = sim.walkers['Researcher_02']
    walker.position, walker.direction = (7., 3.), (1, 0)
    sim.step(.05, lambda name, start, end: end[1] != start[1], amr_pose=pose)
    assert walker.position == (7., 3.) and walker.waiting_for_amr


@pytest.mark.parametrize('direction', DIRECTIONS)
def test_head_on_retreat_when_only_back_is_clear(direction):
    sim = RandomResearchers({'Researcher_02': ROUTES['Researcher_02']}, CONFIG)
    walker = sim.walkers['Researcher_02']
    walker.position, walker.direction = (7.5, 3.), direction
    dx, dy = direction
    amr = (7.5 + dx, 3. + dy, math.atan2(-dy, -dx))
    attempts = []

    def allowed(name, start, end):
        step = (end[0]-start[0], end[1]-start[1])
        attempts.append(step)
        return step[0]*dx + step[1]*dy < 0

    sim.step(.05, allowed, amr_pose=amr)
    assert len(attempts) == 4
    assert walker.direction == (-dx, -dy) and walker.moving
    assert walker.position == pytest.approx((7.5-dx*walker.speed*.05, 3.-dy*walker.speed*.05))
