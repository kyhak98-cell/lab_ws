"""Inspect the first CCTV image received after a ROS2 inspection request."""

import json
from pathlib import Path
import sys
from tempfile import mkdtemp
import time

import cv2
import numpy as np
# ROS Jazzy uses Ubuntu-packaged dependencies such as PyYAML.
# Append their location so the inference venv keeps precedence.
sys.path.append("/usr/lib/python3/dist-packages")

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from specimen_interfaces.msg import SpecimenResult
from std_msgs.msg import String

from publish_specimen_result import make_message

sys.path.insert(0, str(Path(__file__).resolve().parent / "ai/specimen_detection/scripts"))
from ultralytics import YOLO
from demo_slot_inspection import RACK_WEIGHT, TUBE_WEIGHT, inspect_image


def decode_image(message):
    channels = message.width * 3
    if message.encoding not in ("rgb8", "bgr8"):
        raise ValueError(f"Unsupported camera encoding: {message.encoding}")
    if message.step < channels or len(message.data) != message.height * message.step:
        raise ValueError("Image data length or row stride is invalid")
    rows = np.frombuffer(message.data, dtype=np.uint8).reshape(message.height, message.step)
    image = rows[:, :channels].reshape(message.height, message.width, 3)
    if message.encoding == "rgb8":
        return cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
    return np.ascontiguousarray(image)


class LiveInspection(Node):
    def __init__(self):
        super().__init__("specimen_live_inspection")
        camera_topic = self.declare_parameter("camera_topic", "/hospital/cctv/image_raw").value
        device = self.declare_parameter("device", "cuda:0").value
        debug_dir = self.declare_parameter("debug_dir", "").value
        self.debug_dir = Path(debug_dir).expanduser() if debug_dir else None
        self.image_scale = self.declare_parameter("image_scale", 1.0).value
        if not np.isfinite(self.image_scale) or self.image_scale <= 0:
            raise ValueError("image_scale must be finite and positive")
        self.camera_topic = camera_topic
        self.device = device
        self.pending = None
        rack_weights = Path(self.declare_parameter("rack_weights", str(RACK_WEIGHT)).value).expanduser()
        tube_weights = Path(self.declare_parameter("tube_weights", str(TUBE_WEIGHT)).value).expanduser()
        self.rack_model = YOLO(str(rack_weights))
        self.tube_model = YOLO(str(tube_weights))
        self.results = self.create_publisher(SpecimenResult, "/inspection/result", 10)
        self.status = self.create_publisher(String, "/inspection/status", 10)
        self.create_subscription(String, "/inspection/request", self.on_request, 10)
        self.camera_subscription = None
        self.create_timer(0.2, self.check_timeout)
        self.get_logger().info(f"Ready. Camera={camera_topic}, inference device={device}, image scale={self.image_scale}")

    def report(self, inspection_id, state, **fields):
        payload = {"inspection_id": inspection_id, "state": state, **fields}
        self.status.publish(String(data=json.dumps(payload, ensure_ascii=False)))
        self.get_logger().info(str(payload))

    def on_request(self, message):
        inspection_id = message.data.strip()
        if not inspection_id:
            self.report("", "REJECTED", reason="EMPTY_INSPECTION_ID")
            return
        if self.pending is not None:
            self.report(inspection_id, "REJECTED", reason="WAITING_FOR_CAMERA")
            return
        # Replace the camera subscription to discard frames queued before this request.
        if self.camera_subscription is not None:
            self.destroy_subscription(self.camera_subscription)
        self.camera_subscription = self.create_subscription(
            Image, self.camera_topic, self.on_image, qos_profile_sensor_data
        )
        self.pending = (inspection_id, time.monotonic() + 5.0)
        self.report(inspection_id, "WAITING_FOR_FRAME")

    def check_timeout(self):
        if self.pending is None or time.monotonic() < self.pending[1]:
            return
        inspection_id, _ = self.pending
        self.pending = None
        self.report(inspection_id, "ERROR", reason="CAMERA_TIMEOUT")

    def save_debug(self, image, preview, frame, inspection_id):
        self.debug_dir.mkdir(parents=True, exist_ok=True)
        folder = Path(mkdtemp(prefix="inspection-", dir=self.debug_dir))
        for name, pixels in (("input.png", image), ("overlay.png", preview)):
            if not cv2.imwrite(str(folder / name), pixels):
                raise OSError(f"Could not write {folder / name}")
        (folder / "details.json").write_text(
            json.dumps({"inspection_id": inspection_id, **frame}, indent=2),
            encoding="utf-8",
        )
        return folder

    def on_image(self, message):
        if self.pending is None:
            return
        self.check_timeout()
        if self.pending is None:
            return
        inspection_id, _ = self.pending
        self.pending = None
        self.report(inspection_id, "PROCESSING")
        try:
            image = decode_image(message)
            inspection_image = image
            if self.image_scale != 1.0:
                height, width = image.shape[:2]
                transform = cv2.getRotationMatrix2D(
                    (width / 2, height / 2), 0, self.image_scale
                )
                inspection_image = cv2.warpAffine(
                    image, transform, (width, height), borderMode=cv2.BORDER_REPLICATE
                )
            preview, frame = inspect_image(inspection_image, self.rack_model, self.tube_model, self.device)
            results = [
                make_message(frame, rack, inspection_id, message.header.stamp)
                for rack in frame["racks"]
            ]
            for result in results:
                self.results.publish(result)
            debug_path = None
            if self.debug_dir is not None:
                try:
                    debug_path = str(self.save_debug(image, preview, frame, inspection_id))
                except (OSError, cv2.error) as error:
                    self.get_logger().warning(f"Could not save inspection debug files: {error}")
            self.report(inspection_id, "DONE", rack_count=len(results), debug_path=debug_path)
        except Exception as error:
            self.report(inspection_id, "ERROR", reason=str(error))


def main():
    rclpy.init()
    node = None
    try:
        node = LiveInspection()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
