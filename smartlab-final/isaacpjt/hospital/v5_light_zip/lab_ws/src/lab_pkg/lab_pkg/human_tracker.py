from collections import deque
import math
import numpy as np
from scipy.optimize import linear_sum_assignment
from scipy.spatial import cKDTree

DIRECTIONS = {'RIGHT': (1., 0.), 'LEFT': (-1., 0.),
              'UP': (0., 1.), 'DOWN': (0., -1.)}


def rotate(points, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.asarray(points) @ np.array([[c, s], [-s, c]])


def clusters(points, gap=.20, min_points=3, max_extent=.85):
    pts = np.asarray(points, dtype=float).reshape(-1, 2)
    if len(pts) < min_points:
        return np.empty((0, 2))
    parent = list(range(len(pts)))

    def root(i):
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i

    for i, j in cKDTree(pts).query_pairs(gap):
        a, b = root(i), root(j)
        if a != b:
            parent[b] = a
    groups = {}
    for i in range(len(pts)):
        groups.setdefault(root(i), []).append(i)
    candidates = []
    for indices in groups.values():
        g = pts[indices]
        if len(g) >= min_points and np.linalg.norm(np.ptp(g, axis=0)) <= max_extent:
            candidates.append((len(g), np.median(g, axis=0)))
    result = []
    for _, center in sorted(candidates, key=lambda x: (-x[0], *x[1])):
        if all(np.linalg.norm(center - p) >= .35 for p in result):
            result.append(center)
    return np.asarray(result).reshape(-1, 2)


def scan_candidates(ranges, angle_min, angle_increment, range_min, range_max,
                    sensor_pose, base_pose, map_pose, fp_lo, fp_hi, bounds,
                    origin, resolution, static_mask, gap=.20, min_points=3,
                    max_extent=.85):
    ranges = np.asarray(ranges, dtype=float)
    angles = angle_min + np.arange(ranges.size)*angle_increment + sensor_pose[2]
    good = np.isfinite(ranges) & (ranges >= range_min) & (ranges <= range_max)
    pts = np.column_stack((ranges[good]*np.cos(angles[good]),
                           ranges[good]*np.sin(angles[good]))) + sensor_pose[:2]
    local = rotate(pts-np.asarray(base_pose[:2]), -base_pose[2])
    pts = pts[~np.all((local >= fp_lo) & (local <= fp_hi), axis=1)]
    mapped = rotate(pts, map_pose[2]) + map_pose[:2]
    bounds = np.asarray(bounds)
    roi = np.all((mapped >= bounds[:2]) & (mapped <= bounds[2:]), axis=1)
    ij = np.floor((mapped-np.asarray(origin))/resolution).astype(int)
    i, j = ij[:,0], ij[:,1]
    h, w = static_mask.shape
    good = roi & (i>=0)&(i<w)&(j>=0)&(j<h)
    pts = pts[good][static_mask[j[good],i[good]]]
    return clusters(pts,gap,min_points,max_extent)


def cardinal(v, moving_threshold=.12, still_threshold=.10, axis_ratio=1.35):
    speed = np.linalg.norm(v)
    if speed <= still_threshold:
        return 'STILL'
    if speed < moving_threshold:
        return 'UNKNOWN'
    x, y = v
    if abs(x) >= axis_ratio * abs(y):
        return 'RIGHT' if x > 0 else 'LEFT'
    if abs(y) >= axis_ratio * abs(x):
        return 'UP' if y > 0 else 'DOWN'
    return 'UNKNOWN'


class Track:
    def __init__(self, ident, t, z, measurement_sigma, acceleration_sigma):
        self.id = ident
        self.x = np.array([*z, 0., 0.], dtype=float)
        self.P = np.diag([measurement_sigma**2]*2 + [.5**2]*2)
        self.R = np.eye(2)*measurement_sigma**2
        self.q = acceleration_sigma**2
        self.time = self.last_seen = t
        self.hits = 1
        self.samples = deque([(t, np.array(z, dtype=float))])
        self.label = self.pending = 'UNKNOWN'
        self.count = 0
        self.speed = 0.

    def predict(self, t):
        dt = t-self.time
        if dt <= 0:
            return
        F = np.eye(4)
        F[:2, 2:] = np.eye(2)*dt
        G = np.vstack((np.eye(2)*(.5*dt*dt), np.eye(2)*dt))
        self.x = F @ self.x
        self.P = F @ self.P @ F.T + self.q * G @ G.T
        self.time = t

    def distance(self, z):
        d = z-self.x[:2]
        return float(np.linalg.norm(d)), float(d @ np.linalg.solve(self.P[:2,:2]+self.R, d))

    def update(self, t, z, map_yaw, moving_threshold, still_threshold, confirm, window):
        H = np.eye(4)[:2]
        innovation = z-H @ self.x
        S = H @ self.P @ H.T + self.R
        K = np.linalg.solve(S, H @ self.P).T
        self.x += K @ innovation
        I = np.eye(4)-K @ H
        self.P = I @ self.P @ I.T + K @ self.R @ K.T
        self.last_seen = t
        self.hits += 1
        self.samples.append((t, z.copy()))
        while len(self.samples)>2 and t-self.samples[1][0] >= window:
            self.samples.popleft()
        span = t-self.samples[0][0]
        if len(self.samples)<3 or span < window*.75:
            return
        n = len(self.samples)
        edge = 2 if n >= 5 else 1
        a, b = list(self.samples)[:edge], list(self.samples)[-edge:]
        dt = np.mean([v[0] for v in b])-np.mean([v[0] for v in a])
        raw = (np.mean([v[1] for v in b], axis=0)-np.mean([v[1] for v in a], axis=0))/max(dt, 1e-6)
        raw_map = rotate(raw, map_yaw)
        kf_map = rotate(self.x[2:], map_yaw)
        evidence = cardinal(raw_map, moving_threshold, still_threshold)
        if evidence != self.pending:
            self.pending, self.count = evidence, 1
        else:
            self.count += 1
        if evidence != self.label:
            self.label = 'UNKNOWN'
        if self.count >= confirm and evidence != 'UNKNOWN':
            if evidence != cardinal(kf_map, moving_threshold, still_threshold):
                if evidence == 'STILL':
                    self.x[2:] = 0.
                else:
                    axis = np.array(DIRECTIONS[evidence])
                    self.x[2:] = rotate(axis * np.clip(raw_map @ axis, moving_threshold, 1.2), -map_yaw)
                self.P[2:,2:] += np.eye(2)*.05
            self.label = evidence
        if self.label in DIRECTIONS:
            self.speed = float(np.clip(rotate(self.x[2:], map_yaw) @ DIRECTIONS[self.label], moving_threshold, 1.2))
        else:
            self.speed = 0.


class MultiTracker:
    def __init__(self, max_tracks=2, timeout=.8, match_distance=.55,
                 measurement_sigma=.08, acceleration_sigma=1.2,
                 moving_threshold=.12, still_threshold=.10,
                 confirm=2, window=.45, coast=.25):
        if not (max_tracks>=1 and timeout>coast>0 and match_distance>0 and
                measurement_sigma>0 and acceleration_sigma>0 and
                moving_threshold>still_threshold>=0 and confirm>=1 and window>0):
            raise ValueError('Invalid tracker parameters')
        self.max_tracks, self.timeout, self.match_distance = max_tracks, timeout, match_distance
        self.measurement_sigma, self.acceleration_sigma = measurement_sigma, acceleration_sigma
        self.moving_threshold, self.still_threshold = moving_threshold, still_threshold
        self.confirm, self.window, self.coast = confirm, window, coast
        self.reset()

    def reset(self):
        self.tracks = []
        self.next_id = 1
        self.last_time = None

    def update(self, t, detections, map_yaw=0.):
        if self.last_time is not None:
            if t < self.last_time:
                self.reset()
            elif t == self.last_time:
                return
        self.last_time = t
        zs = np.asarray(detections, dtype=float).reshape(-1, 2)
        zs = zs[np.isfinite(zs).all(axis=1)]
        self.tracks = [tr for tr in self.tracks if t-tr.last_seen <= (self.timeout if tr.hits>=2 else self.coast)]
        for tr in self.tracks:
            tr.predict(t)
        n, m = len(self.tracks), len(zs)
        matched = set()
        if n and m:
            costs = np.full((n, m+n), 1e6)
            costs[:,m:] = 20.
            for i, tr in enumerate(self.tracks):
                for j, z in enumerate(zs):
                    d, mahal = tr.distance(z)
                    if d <= self.match_distance and mahal <= 16.:
                        costs[i,j] = mahal
            rows, cols = linear_sum_assignment(costs)
            for i, j in zip(rows, cols):
                if j<m and costs[i,j]<20.:
                    tr = self.tracks[i]
                    if t-tr.last_seen > self.coast:
                        tr.samples.clear()
                        tr.label = tr.pending = 'UNKNOWN'
                        tr.count = 0
                    tr.update(t,zs[j],map_yaw,self.moving_threshold,self.still_threshold,self.confirm,self.window)
                    matched.add(j)
        for j, z in enumerate(zs):
            if j not in matched and len(self.tracks)<self.max_tracks:
                if any(np.linalg.norm(z-tr.x[:2])<.35 for tr in self.tracks):
                    continue
                self.tracks.append(Track(self.next_id,t,z,self.measurement_sigma,self.acceleration_sigma))
                self.next_id += 1

    def states(self, now, map_translation=(0.,0.), map_yaw=0.):
        result = []
        for tr in self.tracks:
            age = now-tr.last_seen
            if tr.hits<2 or not 0<=age<=self.timeout:
                continue
            dt = np.clip(min(now,tr.last_seen+self.coast)-tr.time,-self.timeout,self.coast)
            pos = rotate(tr.x[:2]+tr.x[2:]*dt,map_yaw)+map_translation
            label = tr.label if age<=self.coast else 'UNKNOWN'
            vx,vy = np.array(DIRECTIONS.get(label,(0.,0.)))*tr.speed
            result.append(dict(id=tr.id,x=float(pos[0]),y=float(pos[1]),vx=float(vx),vy=float(vy),
                               speed=float(math.hypot(vx,vy)),direction=label,age=float(age)))
        return result
