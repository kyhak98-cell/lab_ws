from collections import deque

import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener

from lab_pkg.scan_sanitizer_math import sanitize


def yaw_of(q):
    return float(np.arctan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))


class ScanSanitizer(Node):
    def __init__(self):
        super().__init__('scan_sanitizer')
        p = lambda name, default: self.declare_parameter(name, default).value
        self.confirm_dist = float(p('confirm_dist', 0.2))
        self.min_inf_run = int(p('min_inf_run', 30))
        self.history = deque(maxlen=int(p('history', 2)))
        self.odom_frame = str(p('odom_frame', 'odom'))
        self.tf_buffer = Buffer(node=self)
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.pub = self.create_publisher(LaserScan, '/scan_clean', qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.counts = dict(scans=0, missing=0, unconfirmed=0, raw=0)
        self.create_timer(10.0, self.report)
        self.get_logger().info(
            f'/scan -> /scan_clean: inf runs >= {self.min_inf_run} beams -> NaN, '
            f'returns must repeat within {self.confirm_dist:.2f} m over last {self.history.maxlen} scans')

    def on_scan(self, msg):
        try:
            tf = self.tf_buffer.lookup_transform(self.odom_frame, msg.header.frame_id,
                                                 Time.from_msg(msg.header.stamp), Duration(seconds=0.05))
        except TransformException as exc:
            self.get_logger().warn(f'No {self.odom_frame} pose for scan ({exc}); passing it raw',
                                   throttle_duration_sec=5.0)
            self.counts['raw'] += 1
            self.pub.publish(msg)
            return
        t = tf.transform
        pose = (t.translation.x, t.translation.y, yaw_of(t.rotation))
        prev = np.vstack(list(self.history)) if self.history else None
        clean, pts, st = sanitize(msg.ranges, msg.angle_min, msg.angle_increment, msg.range_min,
                                  msg.range_max, pose, prev, self.confirm_dist, self.min_inf_run)
        self.history.append(pts)
        msg.ranges = clean.astype(np.float32).tolist()
        self.pub.publish(msg)
        self.counts['scans'] += 1
        self.counts['missing'] += st['missing']
        self.counts['unconfirmed'] += st['unconfirmed']

    def report(self):
        c = self.counts
        if c['scans'] or c['raw']:
            self.get_logger().info(
                f"last 10 s: {c['scans']} scans cleaned, {c['missing']} missing-sector beams kept from clearing, "
                f"{c['unconfirmed']} one-off returns removed, {c['raw']} passed raw (no TF)")
        self.counts = dict(scans=0, missing=0, unconfirmed=0, raw=0)


def main():
    rclpy.init()
    node = ScanSanitizer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
