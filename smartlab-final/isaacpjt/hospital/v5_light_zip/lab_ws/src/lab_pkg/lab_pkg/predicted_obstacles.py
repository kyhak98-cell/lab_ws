"""Track walkers on known corridor lanes in /scan and publish where they will be.

/predicted_map       OccupancyGrid for the costmaps (rewritten each time, so old cells vanish)
/predicted_obstacles PointCloud2 for the Collision Monitor
Only the lane positions are given in advance; no simulator actor data is used.
"""
import math
from collections import deque

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from tf2_ros import Buffer, TransformException, TransformListener


class LaneTrack:
    """Position and velocity of one walker along a lane that runs in Y."""

    def __init__(self):
        self.samples = deque()  # (t, x, y)

    def update(self, t, x, y):
        if self.samples:
            last_t, _, last_y = self.samples[-1]
            if t < last_t or t - last_t > 0.5 or abs(y - last_y) > 0.4:
                self.samples.clear()
        self.samples.append((t, x, y))
        while t - self.samples[0][0] > 0.8:
            self.samples.popleft()

    def state(self, now):
        """Return (x, y, vy), or None while there is not enough fresh data."""
        if len(self.samples) < 4 or now - self.samples[-1][0] > 0.5:
            return None
        t, x, y = (np.array(v) for v in zip(*self.samples))
        if t[-1] - t[0] < 0.3:
            return None
        vy = float(np.polyfit(t - t[0], y, 1)[0])
        return float(x[-1]), float(y[-1]), vy


def largest_cluster(points, gap=0.35, min_points=3):
    """Group points sorted by Y and return the centre of the biggest group."""
    if len(points) < min_points:
        return None
    points = points[np.argsort(points[:, 1])]
    groups = np.split(points, np.where(np.diff(points[:, 1]) > gap)[0] + 1)
    best = max(groups, key=len)
    return best.mean(axis=0) if len(best) >= min_points else None


def predict_points(x, y, vy, horizon, y_min, y_max, half_width=0.2,
                   body=0.35, step=0.05, min_speed=0.1):
    """Points covering the area ahead of a moving walker (nothing if standing)."""
    if abs(vy) < min_speed:
        return np.empty((0, 2))
    sign = math.copysign(1.0, vy)
    start = y + sign * body
    end = y + sign * (body + min(abs(vy), 1.2) * horizon)
    end = min(end, y_max) if sign > 0 else max(end, y_min)
    length = (end - start) * sign
    if length <= 0:
        return np.empty((0, 2))
    ys = start + sign * np.arange(0.0, length + 1e-9, step)
    xs = x + np.arange(-half_width, half_width + 1e-9, step)
    gx, gy = np.meshgrid(xs, ys)
    return np.column_stack([gx.ravel(), gy.ravel()])


class PredictedObstacles(Node):
    def __init__(self):
        super().__init__("predicted_obstacles")
        p = lambda name, default: self.declare_parameter(name, default).value
        self.enabled = p("enabled", True)
        self.lanes = list(p("lane_x", [6.375, 9.125]))
        self.lane_half_width = p("lane_half_width", 0.45)
        self.y_min = p("route_y_min", 0.7)
        self.y_max = p("route_y_max", 5.3)
        self.horizon = p("horizon", 2.0)
        # Never paint on top of the robot, so it can still leave a lane.
        self.keepout = p("robot_exclusion_radius", 0.7)
        self.center_offset = p("chassis_offset_x", -0.234)
        self.tracks = [LaneTrack() for _ in self.lanes]
        self.map_info = None
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.grid_pub = self.create_publisher(OccupancyGrid, "/predicted_map", latched)
        self.cloud_pub = self.create_publisher(PointCloud2, "/predicted_obstacles", 10)
        self.create_subscription(OccupancyGrid, "/map", self.on_map, latched)
        self.create_subscription(LaserScan, "/scan", self.on_scan, qos_profile_sensor_data)
        self.create_timer(0.1, self.publish)

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_map(self, msg):
        self.map_info = msg.info
        self.publish()

    def lookup(self, frame, stamp):
        """2D pose (x, y, yaw) of frame in map."""
        tf = self.tf_buffer.lookup_transform("map", frame, stamp, timeout=Duration(seconds=0.0)).transform
        q = tf.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return tf.translation.x, tf.translation.y, yaw

    def on_scan(self, msg):
        try:
            try:
                x, y, yaw = self.lookup(msg.header.frame_id, Time.from_msg(msg.header.stamp))
            except TransformException:
                x, y, yaw = self.lookup(msg.header.frame_id, Time())
        except TransformException as error:
            self.get_logger().warn(f"No map transform: {error}", throttle_duration_sec=5.0)
            return
        r = np.asarray(msg.ranges, dtype=float)
        a = msg.angle_min + np.arange(r.size) * msg.angle_increment + yaw
        ok = np.isfinite(r) & (r >= msg.range_min) & (r <= msg.range_max)
        pts = np.column_stack([x + r[ok] * np.cos(a[ok]), y + r[ok] * np.sin(a[ok])])
        t = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9
        for lane, track in zip(self.lanes, self.tracks):
            near = ((np.abs(pts[:, 0] - lane) < self.lane_half_width)
                    & (pts[:, 1] > self.y_min - 0.3) & (pts[:, 1] < self.y_max + 0.3))
            center = largest_cluster(pts[near])
            if center is not None:
                track.update(t, float(center[0]), float(center[1]))

    def predictions(self):
        if not self.enabled:
            return np.empty((0, 2))
        try:
            x, y, yaw = self.lookup("base_link", Time())
        except TransformException:
            return np.empty((0, 2))
        now = self.now_s()
        found = [np.empty((0, 2))]
        for track in self.tracks:
            state = track.state(now)
            if state:
                found.append(predict_points(*state, self.horizon, self.y_min, self.y_max))
        pts = np.vstack(found)
        cx = x + self.center_offset * math.cos(yaw)
        cy = y + self.center_offset * math.sin(yaw)
        return pts[np.hypot(pts[:, 0] - cx, pts[:, 1] - cy) > self.keepout]

    def publish(self):
        pts = self.predictions()
        header = Header(frame_id="map", stamp=self.get_clock().now().to_msg())
        cloud = np.column_stack([pts, np.full(len(pts), 0.3)]).astype(np.float32)
        self.cloud_pub.publish(point_cloud2.create_cloud_xyz32(header, cloud))
        if self.map_info is None:
            return
        info = self.map_info
        grid = np.full((info.height, info.width), -1, dtype=np.int8)
        col = np.floor((pts[:, 0] - info.origin.position.x) / info.resolution).astype(int)
        row = np.floor((pts[:, 1] - info.origin.position.y) / info.resolution).astype(int)
        inside = (col >= 0) & (col < info.width) & (row >= 0) & (row < info.height)
        grid[row[inside], col[inside]] = 100
        msg = OccupancyGrid(header=header, info=info)
        msg.data = grid.ravel().tolist()
        self.grid_pub.publish(msg)


def main():
    rclpy.init()
    node = None
    try:
        node = PredictedObstacles()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
