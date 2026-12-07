import math
from collections import deque
import numpy as np


class LaneTrack:
    def __init__(self):
        self.samples = deque()

    def update(self, t, x, y):
        if self.samples:
            lt, lx, ly = self.samples[-1]
            if t < lt or t - lt > .6 or math.hypot(x-lx, y-ly) > .45:
                self.samples.clear()
            elif t == lt:
                return
        self.samples.append((t, x, y))
        while t - self.samples[0][0] > .8:
            self.samples.popleft()

    def state(self, now, timeout=.6):
        if not self.samples or not 0 <= now - self.samples[-1][0] <= timeout:
            return None
        t, x, y = np.asarray(self.samples).T
        if len(t) < 3:
            return None
        vy = 0.
        if t[-1] - t[0] >= .25:
            vy = float(np.clip(np.polyfit(t-t[0], y, 1)[0], -1.2, 1.2))
        return float(np.median(x[-3:])), float(np.median(y[-3:])), vy


def candidate_center(points, previous=None, gap=.30, min_points=3):
    if len(points) < min_points:
        return None
    pts = points[np.argsort(points[:, 1])]
    groups = np.split(pts, np.where(np.diff(pts[:, 1]) > gap)[0]+1)
    candidates = []
    for group in groups:
        if len(group) < min_points or np.ptp(group[:, 1]) > .85 or np.ptp(group[:, 0]) > .8:
            continue
        c = np.median(group, axis=0)
        distance = math.hypot(*(c - previous)) if previous is not None else 0.
        candidates.append((distance, -len(group), c))
    return min(candidates, key=lambda v: (v[0], v[1]))[2] if candidates else None


def free_clearance_mask(data, resolution, clearance):
    free = np.asarray(data) == 0
    result = free.copy()
    n = int(math.ceil(clearance/resolution))
    padded = np.pad(free, n, constant_values=False)
    h, w = free.shape
    for dy in range(-n, n+1):
        for dx in range(-n, n+1):
            if math.hypot(dx, dy)*resolution <= clearance + 1e-9:
                result &= padded[n+dy:n+dy+h, n+dx:n+dx+w]
    return result


def social_grid(xs, ys, states, free, *, sigma_side=.40, sigma_front=.65,
                sigma_rear=.40, sigma_still=.45, speed_gain=.50,
                min_speed=.12, peak=92, cutoff=5):
    values = np.zeros(free.shape, dtype=np.float64)
    for state in states:
        if len(state) == 3:
            x, y, vy = state
            vx = 0.
        else:
            x, y, vx, vy = state
        dx, dy = xs-x, ys-y
        speed = math.hypot(vx, vy)
        if speed < min_speed:
            exponent = (dx*dx + dy*dy)/(sigma_still*sigma_still)
        else:
            ux, uy = vx/speed, vy/speed
            along = dx*ux + dy*uy
            across = -dx*uy + dy*ux
            sigma_y = np.where(along >= 0, sigma_front + speed_gain*speed, sigma_rear)
            exponent = (across/sigma_side)**2 + (along/sigma_y)**2
        cost = peak * np.exp(-.5*exponent)
        values = np.maximum(values, np.where(cost >= cutoff, cost, 0.))
    return np.where(free, np.rint(values), -1).astype(np.int8)
