from collections import deque
import json
import math
import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Header, String, Float64MultiArray
from tf2_ros import Buffer, TransformException, TransformListener
from lab_pkg.social_cost_math import free_clearance_mask, social_grid
from lab_pkg.human_tracker import MultiTracker, scan_candidates
from lab_pkg.route_clearance import route_grid, odom_packet, geometry_profile


class SocialCostmap(Node):
    def __init__(self):
        super().__init__('social_costmap')
        p = lambda name, default: self.declare_parameter(name, default).value
        self.enabled = p('enabled', True)
        self.route_enabled = p('route_clearance_enabled', False)
        self.route_padding = p('route_padding', .02)
        self.route_radius = p('route_human_radius', .35)
        self.route_margin = p('route_human_margin', .10)
        self.doorway_width = p('route_doorway_width', 1.5)
        self.route_release_time = p('route_release_time', .50)
        self.bounds = np.asarray(p('corridor_bounds', [5.5, 0., 10., 6.]), dtype=float)
        self.cluster_gap = p('cluster_gap', .20)
        self.cluster_min_points = p('cluster_min_points', 3)
        self.cluster_max_extent = p('cluster_max_extent', .85)
        self.range = p('detection_range', 8.)
        self.timeout = p('track_timeout', .8)
        self.clearance = p('static_clearance', .12)
        self.shape = {key: p(key, default) for key, default in dict(
            sigma_side=.30, sigma_front=.45, sigma_rear=.30, sigma_still=.35,
            speed_gain=.30, min_speed=.12, peak=92, cutoff=5).items()}
        if not (self.timeout > 0 and self.range > 0 and self.clearance >= 0 and
                all(self.shape[k] > 0 for k in ('sigma_side','sigma_front','sigma_rear','sigma_still','min_speed')) and
                self.shape['speed_gain'] >= 0 and 0 < self.shape['cutoff'] < self.shape['peak'] < 100):
            raise ValueError('Invalid social costmap parameters')
        fp = np.asarray(json.loads(p('footprint', '[[0.127,0.25],[0.127,-0.25],[-0.595,-0.25],[-0.595,0.25]]')))
        self.fp_lo, self.fp_hi = fp.min(axis=0)-.05, fp.max(axis=0)+.05
        self.half_width = max(abs(fp[:,1]))
        if (self.bounds.shape != (4,) or not np.isfinite(self.bounds).all() or
                not np.all(self.bounds[:2] < self.bounds[2:]) or self.cluster_gap <= 0 or
                self.cluster_min_points < 2 or self.cluster_max_extent <= 0):
            raise ValueError('Invalid corridor/cluster parameters')
        self.tracker = MultiTracker(max_tracks=p('max_tracks', 2), timeout=self.timeout,
            match_distance=p('match_distance', .55), measurement_sigma=p('measurement_sigma', .08),
            acceleration_sigma=p('acceleration_sigma', 1.2), moving_threshold=self.shape['min_speed'],
            still_threshold=p('still_speed', .10), confirm=p('direction_confirm', 2),
            window=p('direction_window', .45), coast=p('coast_time', .25))
        self.last_tick = None
        self.info = self.free = self.mask = self.xs = self.ys = None
        self.last_scan = None
        self.pending = deque(maxlen=12)
        self.tf_buffer = Buffer(node=self)
        self.tf_listener = TransformListener(self.tf_buffer, self)
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(OccupancyGrid, '/social_map', qos)
        self.global_pub = self.create_publisher(OccupancyGrid, "/global_social_map", qos)
        self.global_scale = p("global_social_scale", 0.90)
        if not 0 < self.global_scale < 1:
            raise ValueError("global_social_scale must be between zero and one")
        self.track_pub = self.create_publisher(String, '/social_tracks', 10)
        self.odom_pub = self.create_publisher(Float64MultiArray, '/social_tracks_odom', 1)
        self.route_pub = self.create_publisher(OccupancyGrid, '/social_route_map', qos) if self.route_enabled else None
        self.create_subscription(OccupancyGrid, '/map', self.on_map, qos)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_timer(.1, self.tick)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_map(self, msg):
        info = msg.info
        q = info.origin.orientation
        if msg.header.frame_id != 'map' or abs(q.x)+abs(q.y)+abs(q.z) > 1e-6 or abs(abs(q.w)-1.) > 1e-6 or info.resolution <= 0:
            self.get_logger().error('Social map requires axis-aligned /map in map frame')
            return
        self.info = info
        self.get_logger().info("Active local Gaussian: " + json.dumps(self.shape,sort_keys=True))
        if self.route_enabled:
            profile = geometry_profile(self.half_width,self.route_padding,self.route_radius,
                self.route_margin,info.resolution,self.doorway_width,
                self.shape['peak'],self.shape['cutoff'],self.route_release_time)
            self.shape.update({k:profile[k] for k in ('sigma_side','sigma_rear','sigma_still','sigma_front','speed_gain')})
            self.get_logger().info('Geometry social profile: '+json.dumps(profile,sort_keys=True))
        data = np.asarray(msg.data).reshape(info.height, info.width)
        self.free = data == 0
        self.mask = free_clearance_mask(data, info.resolution, self.clearance)
        self.xs = info.origin.position.x + (np.arange(info.width)[None,:]+.5)*info.resolution
        self.ys = info.origin.position.y + (np.arange(info.height)[:,None]+.5)*info.resolution
        self.tracker.reset()
        self.last_scan = None
        self.pending.clear()
        self.publish()

    def pose(self, target, source, stamp):
        tf = self.tf_buffer.lookup_transform(target, source, stamp).transform
        q = tf.rotation
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        return tf.translation.x, tf.translation.y, yaw

    def on_scan(self, msg):
        if self.enabled and self.info is not None:
            self.pending.append(msg)

    def tick(self):
        now = self.now()
        if self.last_tick is not None and now < self.last_tick:
            self.tracker.reset()
            self.last_scan = None
            self.pending.clear()
        self.last_tick = now
        while self.pending:
            if not self.process_scan(self.pending[0]):
                break
            self.pending.popleft()
        self.publish()

    def process_scan(self, msg):
        stamp = Time.from_msg(msg.header.stamp)
        t = stamp.nanoseconds * 1e-9
        age = self.now()-t
        if age > self.timeout or age < -.5:
            return True
        if age < 0:
            return False
        if self.last_scan is not None and t <= self.last_scan:
            return True
        try:
            x, y, yaw = self.pose('odom', msg.header.frame_id, stamp)
            bx, by, byaw = self.pose('odom', 'base_link', stamp)
            mx, my, myaw = self.pose('map', 'odom', stamp)
        except TransformException as exc:
            if age > .25:
                self.get_logger().warn(f'Social scan skipped (timestamp TF): {exc}', throttle_duration_sec=5.)
                return True
            return False
        self.last_scan = t
        candidates = scan_candidates(
            msg.ranges, msg.angle_min, msg.angle_increment, msg.range_min,
            min(msg.range_max, self.range), (x,y,yaw), (bx,by,byaw), (mx,my,myaw),
            self.fp_lo, self.fp_hi, self.bounds,
            (self.info.origin.position.x,self.info.origin.position.y),
            self.info.resolution, self.mask, self.cluster_gap,
            self.cluster_min_points, self.cluster_max_extent)
        self.tracker.update(t, candidates, myaw)
        return True

    def publish(self):
        if self.info is None:
            return
        now = self.now()
        states = []
        tracking_valid = False
        map_pose = (0.,0.,0.)
        if self.enabled and self.last_scan is not None and 0 <= now-self.last_scan <= self.timeout:
            try:
                x, y, yaw = self.pose('map', 'odom', Time())
                states = self.tracker.states(now, (x,y), yaw)
                map_pose = (x,y,yaw)
                tracking_valid = True
            except TransformException as exc:
                self.get_logger().warn(f'Social map TF unavailable: {exc}', throttle_duration_sec=5.)
        self.track_pub.publish(String(data=json.dumps({'stamp': now, 'frame_id': 'map', 'scan_stamp': self.last_scan, 'tracking_valid': tracking_valid, 'tracks': states})))
        self.odom_pub.publish(Float64MultiArray(data=odom_packet(now, self.last_scan, tracking_valid, states, map_pose)))
        positions = [(s['x'], s['y'], s['vx'], s['vy']) for s in states]
        grid = social_grid(self.xs, self.ys, positions, self.free, **self.shape)
        msg = OccupancyGrid(header=Header(frame_id='map', stamp=self.get_clock().now().to_msg()), info=self.info)
        msg.data = grid.ravel().tolist()
        self.pub.publish(msg)
        global_shape = self.shape.copy()
        for key in ('sigma_side', 'sigma_front', 'sigma_rear', 'sigma_still', 'speed_gain'):
            global_shape[key] *= self.global_scale
        global_grid = social_grid(self.xs, self.ys, positions, self.free, **global_shape)
        self.global_pub.publish(OccupancyGrid(header=msg.header, info=self.info,
                                              data=global_grid.ravel().tolist()))
        if self.route_pub is not None:
            route = route_grid(self.xs,self.ys,states,self.free,grid,self.half_width,
                               self.route_padding,self.route_radius,self.route_margin,
                               self.info.resolution,self.doorway_width,self.shape['peak'],
                               self.shape['cutoff'],self.route_release_time)
            self.route_pub.publish(OccupancyGrid(header=msg.header,info=msg.info,data=route.ravel().tolist()))


def main():
    rclpy.init()
    node = None
    try:
        node = SocialCostmap()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
