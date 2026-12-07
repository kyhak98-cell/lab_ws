from dataclasses import dataclass
import math
import random
import secrets

DIRECTIONS = ((1, 0), (0, 1), (-1, 0), (0, -1))
EPS = 1e-9


def point_segment_distance(point, start, end):
    dx, dy = end[0]-start[0], end[1]-start[1]
    length2 = dx*dx+dy*dy
    if length2 < EPS*EPS:
        return math.dist(point, start)
    u = ((point[0]-start[0])*dx+(point[1]-start[1])*dy)/length2
    u = min(1., max(0., u))
    return math.dist(point, (start[0]+u*dx, start[1]+u*dy))


def facing_amr(position, direction, pose):
    """Treat an approach as head-on when both bodies face generally toward each other."""
    if pose is None:
        return False
    x, y, yaw = pose
    dx, dy = x-position[0], y-position[1]
    distance = math.hypot(dx, dy)
    threshold = -EPS
    return (distance > EPS and dx*direction[0] + dy*direction[1] >= threshold
            and -dx*math.cos(yaw) - dy*math.sin(yaw) >= threshold)


@dataclass
class Walker:
    position: tuple
    speed: float
    direction: tuple
    move_left: float
    wait_left: float = 0.
    walking_time: float = 0.
    moving: bool = False
    paused: bool = False
    blocked: bool = False
    choose_direction: bool = False
    initial_direction_pending: bool = False
    blocked_seconds: float = 0.
    waiting_for_amr: bool = False

    speed_left: float = math.inf

    def pose(self):
        yaw = math.degrees(math.atan2(self.direction[1], self.direction[0])) - 90.
        return (*self.position, yaw, self.moving)


def resolve_seed(config, override=None):
    value = config.get('seed') if override is None else override
    if value is None:
        return secrets.randbits(32)
    if isinstance(value, bool) or not isinstance(value, (int, str)):
        raise ValueError('Researcher seed must be an integer')
    try:
        return int(value)
    except ValueError as exc:
        raise ValueError('Researcher seed must be an integer') from exc


class RandomResearchers:
    def __init__(self, routes, config, seed=None):
        self.seed = resolve_seed(config, seed)
        self.rng = random.Random(self.seed)
        self.bounds = tuple(map(float, config['bounds']))
        self.min_move = float(config['move_seconds_min'])
        self.max_move = float(config['move_seconds_max'])
        legacy_wait = config.get('wait_seconds', 3.0)
        self.min_wait = float(config.get('wait_seconds_min', legacy_wait))
        self.max_wait = float(config.get('wait_seconds_max', legacy_wait))
        self.wait_rng = {}
        self.separation = float(config['min_center_separation'])
        assert 0 < self.min_move <= self.max_move and 0 < self.min_wait <= self.max_wait
        assert self.separation >= .70
        self.walkers = {}
        self.speed_choices = {}
        self.speed_rng = {}
        speed_step = config.get('speed_step_mps', .01)
        self.speed_interval = config.get('speed_change_seconds', [2., 4.])
        if not 0 < self.speed_interval[0] <= self.speed_interval[1] or speed_step <= 0:
            raise ValueError('Invalid random speed settings')
        self.tick_index = 0
        for name, route in routes.items():
            p, q = route['points'][:2]
            direction = min(DIRECTIONS, key=lambda d: -((q[0]-p[0])*d[0]+(q[1]-p[1])*d[1]))
            start = tuple(map(float, config.get('initial_positions', {}).get(name, p)))
            initial = config.get('initial_directions', {}).get(name)
            if initial is not None:
                direction = tuple(initial)
                if direction not in DIRECTIONS:
                    raise ValueError(f'Invalid initial cardinal direction for {name}')
            w = Walker(start, float(route['speed']), direction, self.duration(),
                       choose_direction=initial is None, initial_direction_pending=initial is not None)
            assert 0 < w.speed <= .6 and self.inside(w.position)
            bounds = config.get('speed_ranges_mps', {}).get(name)
            if bounds is not None:
                low, high = bounds
                steps = round((high-low)/speed_step)
                if low <= 0 or steps < 1 or not math.isclose(low+steps*speed_step, high):
                    raise ValueError(f'Invalid speed range for {name}')
                self.speed_choices[name] = [round(low+i*speed_step, 8) for i in range(steps+1)]
                self.speed_rng[name] = random.Random(f'{self.seed}:{name}:speed')
                w.speed = self.speed_rng[name].choice(self.speed_choices[name])
                w.speed_left = self.speed_rng[name].uniform(*self.speed_interval)
            self.wait_rng[name] = random.Random(f"{self.seed}:{name}:wait")
            self.walkers[name] = w
        positions = [w.position for w in self.walkers.values()]
        assert all(math.dist(a, b) >= self.separation for i,a in enumerate(positions) for b in positions[i+1:])

    def duration(self):
        return self.rng.uniform(self.min_move, self.max_move)

    def inside(self, p):
        xmin, ymin, xmax, ymax = self.bounds
        return xmin-EPS <= p[0] <= xmax+EPS and ymin-EPS <= p[1] <= ymax+EPS

    def _attempt(self, name, w, dt, allowed, amr_pose):
        choices = list(DIRECTIONS)
        self.rng.shuffle(choices)
        locked = w.initial_direction_pending or w.waiting_for_amr
        if locked:
            choices = [w.direction]
        elif not w.choose_direction:
            choices.remove(w.direction)
            choices.insert(0, w.direction)

        def endpoint(d):
            return (w.position[0]+d[0]*w.speed*dt,
                    w.position[1]+d[1]*w.speed*dt)

        def clear_of_peers(end):
            return all(point_segment_distance(other.position, w.position, end) >= self.separation-EPS
                       for n, other in self.walkers.items() if n != name)

        for d in choices:
            end = endpoint(d)
            if not self.inside(end):
                continue
            # Keep a chosen heading while yielding to crossing traffic.
            preferred = d == w.direction and (locked or not w.choose_direction)
            if not preferred and not clear_of_peers(end):
                continue
            if not allowed(name, w.position, end):
                w.direction = d
                w.choose_direction = False
                w.waiting_for_amr = True
                if not facing_amr(w.position, d, amr_pose):
                    return False
                left = (-d[1], d[0])
                sides = [left, (-left[0], -left[1])]
                self.rng.shuffle(sides)
                backward = (-d[0], -d[1])
                for candidate in (*sides, backward):
                    target = endpoint(candidate)
                    if self.inside(target) and clear_of_peers(target) and allowed(name, w.position, target):
                        d, end = candidate, target
                        break
                else:
                    return False
            elif preferred and not clear_of_peers(end):
                continue
            w.direction, w.position = d, end
            w.choose_direction = False
            w.initial_direction_pending = False
            w.waiting_for_amr = False
            return True
        return False

    def _advance(self, name, w, dt, allowed, amr_pose):
        w.moving = w.blocked = False
        while dt > EPS:
            if w.paused:
                part = min(dt, w.wait_left)
                w.wait_left -= part
                dt -= part
                if w.wait_left <= EPS:
                    w.paused = False
                    w.move_left = self.duration()
                    w.choose_direction = True
                continue
            part = min(dt, w.move_left, w.speed_left)
            if not self._attempt(name, w, part, allowed, amr_pose):
                w.blocked = True
                w.blocked_seconds += part
                return
            w.moving = True
            w.blocked_seconds = 0.
            w.walking_time += part
            w.speed_left -= part
            if w.speed_left <= EPS:
                rng = self.speed_rng[name]
                w.speed = rng.choice([s for s in self.speed_choices[name] if s != w.speed])
                w.speed_left = rng.uniform(*self.speed_interval)
            w.move_left -= part
            dt -= part
            if w.move_left <= EPS:
                w.paused = True
                w.wait_left = self.wait_rng[name].uniform(self.min_wait, self.max_wait)
                w.moving = False

    def elapse_held_time(self, dt):
        for w in self.walkers.values():
            if w.paused:
                w.wait_left = max(0., w.wait_left-dt)
                if w.wait_left <= EPS:
                    w.paused = False
                    w.move_left = self.duration()
                    w.choose_direction = True

    def step(self, dt, allowed=None, *, amr_pose=None):
        if not math.isfinite(dt) or dt < 0:
            raise ValueError('Invalid physics time delta')
        if allowed is None:
            allowed = lambda name, start, end: True
        remaining = dt
        while remaining > EPS:
            part = min(.05, remaining)
            names = list(self.walkers)
            if self.tick_index % 2:
                names.reverse()
            for name in names:
                self._advance(name, self.walkers[name], part, allowed, amr_pose)
            self.tick_index += 1
            remaining -= part
