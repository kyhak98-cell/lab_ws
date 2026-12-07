"""Joint-space RRT-Connect for the Lab A inspection-station lid geometry."""

from collections import deque
from itertools import product
from math import ceil

import numpy as np

EDGE_STEP = .015  # rad, maximum displacement of any joint between checks
CORNERS = np.array(list(product((0, 1), repeat=3)))
AXES = np.eye(3)


def edge_free(start, goal, valid):
    count = max(1, ceil(np.max(np.abs(goal - start)) / EDGE_STEP))
    return all(valid(start + (goal - start) * (i / count)) for i in range(1, count + 1))


def rrt_connect(start, goal, limits, valid, guides, *, iterations=1600, seed=42):
    """Grow alternating trees and greedily connect the opposite tree."""
    if not valid(start) or not valid(goal):
        return None
    rng = np.random.default_rng(seed)
    trees = [([start], [-1]), ([goal], [-1])]

    def extend(tree, target):
        points, parents = tree
        distances = np.linalg.norm(np.asarray(points) - target, axis=1)
        nearest = int(np.argmin(distances))
        distance = distances[nearest]
        if distance < 1e-10:
            return nearest, True
        origin = points[nearest]
        new = target if distance <= .16 else origin + (target - origin) * (.16 / distance)
        if not edge_free(origin, new, valid):
            return None, False
        points.append(new)
        parents.append(nearest)
        return len(points) - 1, distance <= .16

    def trace(tree, index):
        points, parents = tree
        path = []
        while index >= 0:
            path.append(points[index])
            index = parents[index]
        return path

    for iteration in range(iterations):
        side = iteration % 2
        first, second = trees[side], trees[1 - side]
        if iteration % 5 == 0:
            sample = second[0][0]
        elif iteration % 5 == 1:
            sample = rng.uniform(*limits)
        else:
            guide = guides[rng.integers(len(guides))]
            sample = np.clip(guide + rng.normal(0., .30, size=start.size), *limits)
        index, _ = extend(first, sample)
        if index is None:
            continue
        while True:
            other, reached = extend(second, first[0][index])
            if other is None or reached:
                break
        if reached:
            halves = [trace(first, index), trace(second, other)]
            if side:
                halves.reverse()
            path = list(reversed(halves[0])) + halves[1][1:]
            # Shortcut only along new edges that pass the same collision test.
            shortened = [path[0]]
            anchor = 0
            while anchor < len(path) - 1:
                next_index = len(path) - 1
                while next_index > anchor + 1 and not edge_free(path[anchor], path[next_index], valid):
                    next_index -= 1
                shortened.append(path[next_index])
                anchor = next_index
            return shortened
    return None


def plan_gantry_transfer(collision, rail, rail_limits, q, xyz, solve, descent, tilt, *, empty_descent=None):
    """Plan in [rail X, rail Y, six arm joints], with a fixed rail for insertion."""
    # 15 mrad in the tree metric corresponds to at most 3 mm of rail travel.
    scale = 5.
    start = np.r_[rail * scale, q]
    limits = np.column_stack((rail_limits * scale, collision.ik.limits))
    origin = collision.base[3, :2].copy()
    tcp = collision.ik.pose(q)[0]
    floor = min((np.r_[tcp, 1.] @ collision.base)[2], xyz[2]) - .008

    payload_floor = None
    if collision.carrying:
        carried = collision.corners[-collision.payload_count:] @ collision.frames(q)[5]
        # Preserve the existing transfer clearance, allowing a lower pickup pose.
        payload_floor = min(.755, carried[..., 2].min() - .004)

    def set_base(xy):
        collision.base[3, :2] = origin + (xy - rail)

    def valid(state):
        xy = state[:2] / scale
        set_base(xy)
        return (np.all(state[:2] >= limits[0, :2] - scale * .001)
                and np.all(state[:2] <= limits[1, :2] + scale * .001)
                and collision.detour_clear(state[2:], floor, tilt_deg=tilt, min_payload_z=payload_floor))

    rng = np.random.default_rng(314)
    try:
        if not valid(start):
            return None
        # Each trial is a possible endpoint of the same world-space TCP task.
        # The rail is free to move throughout both trees, even for equal rail endpoints.
        tcp_world = (np.r_[tcp, 1.] @ collision.base)[:3]
        follow = np.clip(rail + xyz[:2] - tcp_world[:2], *rail_limits)
        for trial in range(48):
            xy = (follow if trial == 0 else rail if trial == 1
                  else rng.uniform(*rail_limits))
            set_base(xy)
            seed = q if trial < 2 or trial % 2 == 0 else rng.uniform(*collision.ik.limits)
            try:
                goal_q = solve(xyz, xy - rail, seed)
                goal = np.r_[xy * scale, goal_q]
                if not valid(goal):
                    continue
                previous = goal_q
                segments = []
                if descent is not None:
                    segments.append((xyz, descent, collision.clear))
                if empty_descent is not None:
                    segments.append((descent, empty_descent, collision.clear_without_payload))
                for begin, end, clear in segments:
                    for point in np.linspace(begin, end, 25)[1:]:
                        next_q = solve(point, xy - rail, previous)
                        if not edge_free(previous, next_q, clear):
                            break
                        previous = next_q
                    else:
                        continue
                    break
                else:
                    path = rrt_connect(start, goal, limits, valid, [start, goal],
                                       iterations=1000, seed=314 + trial)
                    if path is not None:
                        return [np.r_[state[:2] / scale, state[2:]] for state in path]
            except RuntimeError as exc:
                if not str(exc).startswith("No downward TCP pose found"):
                    raise
    finally:
        collision.base[3, :2] = origin
    return None


def plan_rail_path(start, goal, limits, edge_clear):
    """Find an axis-aligned path inside the two rail travel limits."""
    start, goal = tuple(start), tuple(goal)
    axes = [sorted(set(np.clip([start[i], goal[i], *np.linspace(*limits[i], 9)],
                               *limits[i]))) for i in range(2)]
    # Retain measured start and commanded goal, including tiny limit overshoot.
    for i in range(2):
        axes[i] = sorted(set([*axes[i], start[i], goal[i]]))
    pending = deque([start])
    parent = {start: None}
    while pending:
        node = pending.popleft()
        if node == goal:
            path = []
            while parent[node] is not None:
                path.append(node)
                node = parent[node]
            return path[::-1]
        for axis in range(2):
            other = 1-axis
            for coordinate in sorted(axes[axis],key=lambda v: abs(v-goal[axis])):
                candidate = list(node)
                candidate[axis],candidate[other] = coordinate,node[other]
                candidate = tuple(candidate)
                if candidate not in parent and edge_clear(node,candidate):
                    parent[candidate] = node
                    pending.append(candidate)
    return None


class LidCollision:
    """Check oriented USD panel/handle bounds against arm and payload bounds."""

    def __init__(self, lab, measured, payload, *, margin=.004, include_bay_geometry=False):
        from pxr import Usd, UsdGeom, UsdPhysics
        from test_conveyor_sort import ARM, arm_model

        self.ik, self.rotation = lab.ik, arm_model.rotation
        self.base = np.asarray(lab.matrix(lab.base))
        xforms = UsdGeom.XformCache()
        bounds = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_,
                                                          UsdGeom.Tokens.render,
                                                          UsdGeom.Tokens.proxy])

        # Collision meshes can be hidden and authored with guide purpose.
        collider_bounds = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [
            UsdGeom.Tokens.default_, UsdGeom.Tokens.render, UsdGeom.Tokens.proxy,
            UsdGeom.Tokens.guide], False, True)

        def corners(prim):
            cache = collider_bounds if prim.HasAPI(UsdPhysics.CollisionAPI) else bounds
            box = cache.ComputeUntransformedBound(prim).ComputeAlignedRange()
            if box.IsEmpty():
                return None
            low, high = np.array(box.GetMin()), np.array(box.GetMax())
            return np.c_[low + CORNERS * (high - low), np.ones(8)]

        self.lids = []
        self.lid_paths = []
        self.bay_lid_indices = []
        observed = getattr(lab, "depth_obstacles", ())
        for bay in lab.bay.GetParent().GetChildren():
            if bay == lab.bay and observed and not include_bay_geometry:
                continue
            lid = bay.GetChild("Lid")
            if not lid:
                continue
            for name in ("Panel", "Handle"):
                shape = lid.GetChild(name)
                if not shape:
                    raise RuntimeError(f"Missing inspection lid geometry: {lid.GetPath()}/{name}")
                local = corners(shape)
                if local is None:
                    raise RuntimeError(f"Empty inspection lid geometry: {shape.GetPath()}")
                world = np.asarray(xforms.GetLocalToWorldTransform(shape))
                # Expand in world units along the lid's local axes.
                pad = margin / np.linalg.norm(world[:3, :3], axis=1)
                if bay == lab.bay:
                    self.bay_lid_indices.append(len(self.lids))
                    self.hinge_world = np.asarray(xforms.GetLocalToWorldTransform(lid))
                self.lid_paths.append(str(shape.GetPath()))
                self.lids.append((np.linalg.inv(world), local[:, :3].min(0) - pad,
                                  local[:, :3].max(0) + pad))
        if not self.lids:
            raise RuntimeError("No inspection station lids found for collision checking")
        if observed:
            for index, (low, high) in enumerate(observed):
                self.lid_paths.append(f"depth obstacle {index + 1} (/lab_a/depth_obstacles)")
                self.lids.append((np.eye(4), low - margin, high + margin))
        self.lid_inverse, self.low, self.high = map(np.asarray, zip(*self.lids))

        seed_frames = self.frames(measured)
        bodies = {}
        for prim in Usd.PrimRange(lab.root):
            if prim.GetName() in ARM and prim.IsA(UsdPhysics.RevoluteJoint):
                targets = UsdPhysics.RevoluteJoint(prim).GetBody1Rel().GetTargets()
                if len(targets) == 1:
                    bodies[ARM.index(prim.GetName())] = lab.stage.GetPrimAtPath(targets[0])
        if set(bodies) != set(range(6)):
            raise RuntimeError("Missing M0609 joint bodies for lid collision checking")
        geometry = []
        for index, body in bodies.items():
            # Bound each authored collider separately so the empty space
            # between two shapes does not become part of the robot.
            colliders = [
                part for part in Usd.PrimRange(body, Usd.TraverseInstanceProxies())
                if part.HasAPI(UsdPhysics.CollisionAPI)
                and UsdPhysics.CollisionAPI(part).GetCollisionEnabledAttr().Get()
                and corners(part) is not None
            ]
            geometry.extend((index, part) for part in (colliders or [body]))
        geometry += [(5, prim) for prim in (
            lab.tool, *(lab.stage.GetPrimAtPath(path) for path in lab.slides.bodies.values()),
            *payload,
        )]
        self.indices, self.corners, self.part_paths = [], [], []
        self.live_geometry = []
        for index, prim in geometry:
            local = corners(prim)
            if local is None:
                raise RuntimeError(f"Empty robot or carried geometry: {prim.GetPath()}")
            world = np.asarray(xforms.GetLocalToWorldTransform(prim))
            self.live_geometry.append((prim, local))
            self.indices.append(index)
            self.part_paths.append(str(prim.GetPath()))
            self.corners.append(local @ world @ np.linalg.inv(seed_frames[index]))
        self.corners = np.asarray(self.corners)
        self.payload_count = len(payload)
        self.carrying = bool(payload)

    def frames(self, q):
        frames = np.empty((6, 4, 4))
        point, rotation = np.zeros(3), np.eye(3)
        for index, offset, fixed, axis in self.ik.chain:
            point, rotation = point + rotation @ offset, rotation @ fixed
            if index is not None:
                rotation = rotation @ self.rotation(axis, q[index])
                frame = np.eye(4)
                frame[:3, :3], frame[3, :3] = rotation.T, point
                frames[index] = frame @ self.base
        return frames

    def clear_without_payload(self, q):
        return self.clear(q, include_payload=False)

    def clear(self, q, *, include_payload=True):
        if not np.all(np.isfinite(q)) or np.any(q < self.ik.limits[0] - 1e-4) or np.any(q > self.ik.limits[1] + 1e-4):
            return False
        return self.interference(q, include_payload=include_payload) is None

    def interference(self, q, *, include_payload=True):
        count = len(self.indices) if include_payload else len(self.indices) - self.payload_count
        world = self.corners[:count] @ self.frames(q)[self.indices[:count]]
        return self._overlap(world, self.lid_inverse)

    def live_interference(self):
        """Test the current USD link and load transforms independently of IK."""
        from pxr import UsdGeom
        cache = UsdGeom.XformCache()
        world = np.asarray([local @ np.asarray(cache.GetLocalToWorldTransform(prim))
                            for prim, local in self.live_geometry])
        return self._overlap(world, self.lid_inverse)

    def rail_interference(self, q, stop, *, start=None):
        """Check the arm at a fixed joint pose while its base translates."""
        measured = self.base[3,:3].copy()
        start = measured if start is None else start
        count = max(1,ceil(np.linalg.norm(stop-start)/.004))
        try:
            for xyz in np.linspace(start,stop,count+1):
                self.base[3,:3] = xyz
                if not self.clear(q):
                    return xyz, self.interference(q) or "invalid arm configuration"
        finally:
            self.base[3,:3] = measured
        return None

    def lid_sweep_interference(self, q, start_deg, end_deg):
        """Check the moving bay lid with the arm held in its current posture."""
        if not self.bay_lid_indices:
            raise RuntimeError("No moving inspection bay lid geometry")
        world = self.corners @ self.frames(q)[self.indices]
        inverse = self.lid_inverse.copy()
        hinge_inverse = np.linalg.inv(self.hinge_world)
        count = max(1, ceil(abs(end_deg - start_deg)))
        for delta in np.linspace(0., end_deg - start_deg, count + 1):
            # USD matrices act on row vectors. Invert the change at the hinge.
            turn = np.eye(4)
            turn[:3, :3] = self.rotation((1., 0., 0.), np.deg2rad(delta))
            indices = self.bay_lid_indices
            inverse[indices] = hinge_inverse @ turn @ self.hinge_world @ self.lid_inverse[indices]
            hit = self._overlap(world, inverse)
            if hit:
                return start_deg + delta, hit
        return None

    def _overlap(self, world, inverse):
        points = (world[None] @ inverse[:, None])[..., :3]
        overlap = (points.max(axis=2) >= self.low[:, None]) & (points.min(axis=2) <= self.high[:, None])
        for lid, part in np.argwhere(np.all(overlap, axis=2)):
            box = points[lid, part]
            edges = box[[4, 2, 1]] - box[0]
            faces = np.cross(edges, np.roll(edges, -1, axis=0))
            cross_axes = np.cross(edges[:, None], AXES).reshape(-1, 3)
            axes = np.vstack((faces, cross_axes))
            lid_center = (self.high[lid] + self.low[lid]) * .5
            lid_half = (self.high[lid] - self.low[lid]) * .5
            gap = np.abs(axes @ (box.mean(0) - lid_center))
            radius = np.abs(axes @ edges.T).sum(axis=1) * .5 + np.abs(axes) @ lid_half
            if not np.any(gap > radius + 1e-10):
                return f"{self.part_paths[part]} vs {self.lid_paths[lid]}"
        return None

    def detour_clear(self, q, min_tcp_z, *, tilt_deg=20., min_payload_z=None):
        if not self.clear(q):
            return False
        p, r, _, origins = self.ik.pose(q)
        if np.min(origins[:, 2]) <= -.02 or (np.r_[p, 1.] @ self.base)[2] < min_tcp_z:
            return False
        if min_payload_z is not None and self.carrying:
            carried = self.corners[-self.payload_count:] @ self.frames(q)[5]
            if carried[..., 2].min() < min_payload_z:
                return False
        # Limit loaded-tool tilt during free-space detours.
        return not self.carrying or (r[:, 2] @ self.base[:3, :3])[2] <= -np.cos(np.deg2rad(tilt_deg))
