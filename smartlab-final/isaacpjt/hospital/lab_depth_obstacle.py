"""Observe the inspection lid opening with a fixed depth camera."""

import json

import numpy as np

TOPIC = "/lab_a/depth_obstacles"
FRAME = "hospital_world"
RESOLUTION = (640, 480)
CAMERA_PATH = "/Presentation/tset3"


def detect_bounds(reference, depth, unproject, roi, *, stats=None):
    """Bound the newly visible surfaces inside the inspection bay region."""
    if reference.shape != depth.shape:
        raise ValueError("Depth frame size changed")
    current_valid = np.isfinite(depth) & (depth > 0)
    reference_valid = np.isfinite(reference) & (reference > 0)
    delta = np.zeros_like(depth)
    np.subtract(reference, depth, out=delta, where=current_valid & reference_valid)
    y, x = np.nonzero(current_valid & (~reference_valid | (delta > .008)))
    if stats is not None:
        stats["changed_pixels"] = int(x.size)
        stats["roi_pixels"] = 0
        stats["max_closer_mm"] = round(float(delta.max())*1000, 1)
        stats["max_farther_mm"] = round(float(-delta.min())*1000, 1)
    if not x.size:
        return None
    pixels = np.column_stack((x, y)).astype(float)
    observed = np.asarray(unproject(pixels, depth[y, x]), dtype=float)
    inside = np.all((observed >= roi[0]) & (observed <= roi[1]), axis=1)
    if stats is not None:
        stats["roi_pixels"] = int(np.count_nonzero(inside))
    if np.count_nonzero(inside) < 16:
        return None
    points = observed[inside]
    # A depth camera can see just one side of the thin panel.
    return points.min(axis=0) - .004, points.max(axis=0) + .004


def decode_snapshot(data):
    message = json.loads(data)
    if message["frame_id"] != FRAME or not isinstance(message["capture_id"], int):
        raise ValueError("Invalid depth obstacle frame or capture ID")
    bounds = []
    for obstacle in message["obstacles"]:
        low, high = (np.asarray(obstacle[key], dtype=float) for key in ("min_m", "max_m"))
        if low.shape != (3,) or high.shape != (3,) or not np.all(np.isfinite([low, high])) or np.any(low >= high):
            raise ValueError("Invalid depth obstacle bounds")
        bounds.append((low, high))
    return message["capture_id"], tuple(bounds)


class LabDepthObstacleTest:
    def __init__(self, lab):
        from isaacsim.sensors.camera import Camera
        from pxr import UsdGeom
        import rclpy
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import DurabilityPolicy, QoSProfile
        from std_msgs.msg import String

        self.lab = lab
        self.context = Context()
        rclpy.init(context=self.context)
        self.node = rclpy.create_node("lab_a_depth_obstacle_test", context=self.context)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self.message = String
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.publisher = self.node.create_publisher(String, TOPIC, qos)
        self.subscription = self.node.create_subscription(String, TOPIC, self.receive, qos)
        self.capture_id = 0
        prim = lab.stage.GetPrimAtPath(CAMERA_PATH)
        if not prim or not prim.IsA(UsdGeom.Camera):
            raise RuntimeError(f"Lab A depth test camera is missing: {CAMERA_PATH}")
        self.camera = Camera(prim_path=CAMERA_PATH, resolution=RESOLUTION)
        center = np.asarray(lab.matrix(lab.bay).ExtractTranslation())
        self.camera.initialize(attach_rgb_annotator=False)
        self.camera.add_distance_to_image_plane_to_frame()
        print(f"[lab-depth] depth camera: {CAMERA_PATH}", flush=True)

        # Bounds delimit the search volume. The lid shape and pose come from depth.
        self.roi = center + np.array([[-.10, .025, .115], [.10, .175, .345]])
        self.reset()

    def reset(self):
        self.reference = None
        self.sent = False
        self.lab.depth_obstacles = ()
        self.ready = False

    def depth_frame(self):
        raw = self.camera.get_depth(device="cpu")
        if raw is None:
            return None
        depth = np.asarray(raw, dtype=np.float32).squeeze()
        if depth.shape == RESOLUTION[::-1] and np.count_nonzero(np.isfinite(depth) & (depth > 0)) >= depth.size // 2:
            return depth
        return None

    def capture_closed(self):
        self.reset()
        self.capture_id += 1
        for frame in range(240):
            yield from self.lab.tick()
            if frame < 11:
                continue
            depth = self.depth_frame()
            if depth is not None:
                self.reference = depth.copy()
                print(f"[lab-depth] captured closed lid; capture_id={self.capture_id}", flush=True)
                return
        raise RuntimeError("Lab A depth test: closed-lid reference frame unavailable")

    def receive(self, msg):
        try:
            capture, bounds = decode_snapshot(msg.data)
        except (ValueError, TypeError, KeyError) as exc:
            self.node.get_logger().warning(f"Invalid obstacle snapshot: {exc}")
            return
        if capture == self.capture_id and self.sent and bounds and not self.ready:
            self.lab.depth_obstacles = bounds
            self.ready = True
            print(f"[lab-depth] received {TOPIC}; loaded {len(bounds)} obstacle(s) into Lab A",
                  flush=True)

    def capture_open(self):
        stats = {"valid_depth_frames": 0}
        for frame in range(360):
            yield from self.lab.tick()
            self.executor.spin_once(timeout_sec=0.)
            if self.ready:
                return
            if frame < 11 or self.sent:
                continue
            depth = self.depth_frame()
            if depth is None:
                continue
            stats["valid_depth_frames"] += 1
            bounds = detect_bounds(self.reference, depth, self.camera.get_world_points_from_image_coords,
                                   self.roi, stats=stats)
            if frame in (11, 59):
                render_frame = self.camera.get_current_frame().get("rendering_frame")
                lid_angle = self.lab.bay.GetChild("Lid").GetAttribute("xformOp:rotateX").Get()
                print(f"[lab-depth] opened lid depth: {stats}; render_frame={render_frame}; "
                      f"lid_deg={lid_angle}; roi_m={self.roi.round(3).tolist()}", flush=True)
            if bounds is None:
                continue
            low, high = bounds
            low, high = np.floor(1000*low)/1000, np.ceil(1000*high)/1000
            snapshot = {"capture_id": self.capture_id, "frame_id": FRAME,
                        "event": "bay_1_lid_opened",
                        "obstacles": [{"id": "bay_1_lid", "min_m": low.tolist(), "max_m": high.tolist(),
                                       "center_m": ((low+high)/2).round(4).tolist(),
                                       "size_m": (high-low).round(3).tolist()}]}
            self.sent = True
            self.publisher.publish(self.message(data=json.dumps(snapshot)))
            print(f"[lab-depth] published {TOPIC}: {snapshot['obstacles']}", flush=True)
        if self.sent:
            raise RuntimeError(f"Lab A depth test: published bounds but received no reply on {TOPIC}")
        raise RuntimeError(f"Lab A depth test: no opened-lid surface detected; {stats}")

    def close(self):
        self.executor.shutdown()
        self.node.destroy_node()
        self.context.shutdown()
