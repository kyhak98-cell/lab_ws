"""Read-only ROS 2 subscriptions for the Smart Lab map."""
import argparse
import base64
from io import BytesIO
from PIL import Image
import json
import math
from pathlib import Path
import time

import rclpy
from nav_msgs.msg import OccupancyGrid, Path as NavPath
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

DEFAULT_OUTPUT = Path(__file__).resolve().parent / "instance" / "amr-telemetry.json"


def yaw(rotation):
    return math.atan2(
        2 * (rotation.w * rotation.z + rotation.x * rotation.y),
        1 - 2 * (rotation.y * rotation.y + rotation.z * rotation.z),
    )


class Monitor(Node):
    def __init__(self, output, path_topic, map_topic, base_frame):
        super().__init__("smart_lab_map_monitor")
        self.output = output
        self.base_frame = base_frame
        self.grid = None
        self.path = []
        self.path_at = 0.0
        self.transform_stamp = None
        self.transform_at = 0.0
        self.last_pose = None
        self.last_pose_at = None
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self, spin_thread=False)
        self.create_subscription(
            OccupancyGrid, map_topic, self.on_map,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.create_subscription(
            NavPath, path_topic, self.on_path,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT),
        )
        self.create_timer(.1, self.write_snapshot)

    def on_map(self, message):
        previous_grid = self.grid
        info = message.info
        origin = info.origin
        self.grid = {
            "frame": message.header.frame_id, "width": info.width, "height": info.height,
            "resolution": info.resolution, "origin": [origin.position.x, origin.position.y, yaw(origin.orientation)],
        }
        # ROS OccupancyGrid rows run bottom-to-top; flip for browser pixels.
        raster = Image.frombytes('L', (info.width, info.height), bytes(205 if v < 0 else round(254 * (1 - min(v,100)/100)) for v in message.data)).transpose(Image.Transpose.FLIP_TOP_BOTTOM)
        buf = BytesIO(); raster.save(buf, format='PNG')
        self.grid['image'] = 'data:image/png;base64,' + base64.b64encode(buf.getvalue()).decode('ascii')
        # Repeated identical /map publications do not erase a valid plan.
        if previous_grid is not None and previous_grid != self.grid:
            self.path = []
            self.path_at = 0.0
            self.last_pose = None
            self.last_pose_at = None

    def on_path(self, message):
        self.path = (
            [[pose.pose.position.x, pose.pose.position.y] for pose in message.poses]
            if message.header.frame_id == "map" else []
        )
        self.path_at = time.monotonic()

    def robot_pose(self):
        try:
            transform = self.buffer.lookup_transform("map", self.base_frame, Time())
        except TransformException:
            return None
        stamp = transform.header.stamp.sec, transform.header.stamp.nanosec
        now = time.monotonic()
        if stamp != self.transform_stamp:
            self.transform_stamp, self.transform_at = stamp, now
        if now - self.transform_at >= 3:
            return None
        position = transform.transform.translation
        return [position.x, position.y, yaw(transform.transform.rotation)]

    def write_snapshot(self):
        pose = self.robot_pose()
        if pose is not None:
            self.last_pose = pose
            self.last_pose_at = time.time()
        path = self.path if time.monotonic() - self.path_at < 4 else []
        if pose and path and math.dist(pose[:2], path[-1]) < .2:
            path = []
        payload = {"updated_at": time.time(), "grid": self.grid, "pose": pose, "path": path,
                   "last_pose": self.last_pose, "last_pose_at": self.last_pose_at}
        temp = self.output.with_suffix(".tmp")
        temp.write_text(json.dumps(payload), encoding="utf-8")
        temp.replace(self.output)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--path-topic", default="/plan")
    parser.add_argument("--map-topic", default="/map")
    parser.add_argument("--base-frame", default="base_link")
    parser.add_argument("--output", type=Path, default=DEFAULT_OUTPUT)
    args = parser.parse_args()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = Monitor(args.output, args.path_topic, args.map_topic, args.base_frame)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
