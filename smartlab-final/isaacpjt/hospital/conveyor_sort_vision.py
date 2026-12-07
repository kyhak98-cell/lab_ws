"""ROS 2 image worker for the conveyor sorting demonstration."""

import argparse
import json
from pathlib import Path
import time
import sys

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import String
from ultralytics import YOLO

from conveyor_sort_camera import (HEIGHT, LAB_A_OUTPUT_CENTER, LAB_A_OUTPUT_SPAN,
                                  LAB_A_OUTPUT_RACKS, LAB_A_OUTPUT_TOPIC, PICKUP_Y_MAX, PICKUP_Y_MIN,
                                  SPAN, TABLE_CENTER, WIDTH, world)

HERE = Path(__file__).resolve().parent
WEIGHTS = HERE.parents[1] / "models"
sys.path.insert(0, str(HERE / "vision_helpers"))
from demo_slot_inspection import inspect_image

RAW = "/hospital/cctv/conveyor_pickup/image_raw"
OVERLAY = "/hospital/cctv/conveyor_pickup/annotated"
PHOTO_TOPIC = "/smart_lab/specimen/image/compressed"
MAX_PHOTO_BYTES = 8 * 1024 * 1024
REQUEST = "/conveyor_sort/vision/request"
STOP = "/conveyor_sort/belt/stop"
RESULT = "/conveyor_sort/vision/result"
# The shared estimator uses pixel dimensions to select the rack contour.
import estimate_rack_yaw as yaw_estimator


def configure_rack_scale(span):
    meters_per_pixel = span / WIDTH
    yaw_estimator.M_PER_PIXEL_U = meters_per_pixel
    yaw_estimator.M_PER_PIXEL_V = meters_per_pixel
    yaw_estimator.EXPECTED_LONG_PX = yaw_estimator.RACK_LENGTH / meters_per_pixel
    yaw_estimator.EXPECTED_SHORT_PX = yaw_estimator.RACK_WIDTH / meters_per_pixel


def normalize_output_image(image):
    """Keep the close-up camera but present the rack at the normal detector scale."""
    ratio = LAB_A_OUTPUT_SPAN / SPAN
    width, height = round(WIDTH * ratio), round(HEIGHT * ratio)
    x, y = (WIDTH-width)//2, (HEIGHT-height)//2
    small = cv2.resize(image, (width,height), interpolation=cv2.INTER_AREA)
    normalized = cv2.copyMakeBorder(
        small, y, HEIGHT-height-y, x, WIDTH-width-x, cv2.BORDER_REPLICATE
    )
    return normalized, (x,y,width,height)


DECK_CENTER = (3.815,3.00)
DECK_SPAN = 1.40


def detect_deck_markers(image):
    hsv = cv2.cvtColor(image,cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv,(137,85,100),(175,255,255))
    count,_,stats,centroids = cv2.connectedComponentsWithStats(mask)
    pixels = [centroids[i] for i in range(1,count)
              if 55 <= stats[i, cv2.CC_STAT_AREA] <= 950
              and abs(centroids[i][0]-WIDTH/2) < 220
              and abs(centroids[i][1]-HEIGHT/2) < 220]
    if len(pixels) != 4:
        return None
    points = np.array([world(p,DECK_CENTER,DECK_SPAN) for p in pixels])
    pairs = [(np.linalg.norm(points[j]-points[i]), points[j]-points[i])
             for i in range(4) for j in range(i+1,4)]
    pairs.sort(key=lambda pair: pair[0])
    diagonal = .28**2+.20**2
    expected = [.20,.20,.28,.28,diagonal**.5,diagonal**.5]
    if np.max(np.abs(np.array([length for length,_ in pairs])-expected)) > .022:
        return None
    axis = pairs[2][1]
    yaw = (float(np.degrees(np.arctan2(axis[1],axis[0])))+90.)%180.-90.
    center = np.mean(points,axis=0)
    return center,yaw,pixels


def resolve_slot(image, slot):
    """Handle exposure differences on the new belt while retaining ambiguity checks."""
    if slot["state"] != "UNKNOWN":
        return slot["state"]
    u, v = np.rint(slot["pixel_center"]).astype(int)
    patch = image[v-8:v+9, u-8:u+9]
    if patch.shape != (17, 17, 3):
        return "UNKNOWN"
    hsv = cv2.cvtColor(patch, cv2.COLOR_BGR2HSV)
    yy, xx = np.ogrid[-8:9, -8:9]
    radius2 = xx**2 + yy**2
    hue, saturation, value = hsv[radius2 <= 16].T
    rim_value = np.median(hsv[(radius2 >= 36) & (radius2 <= 64), 2])
    vivid = (saturation >= 75) & (value >= 55)
    red = np.mean(vivid & ((hue <= 13) | (hue >= 165)))
    blue = np.mean(vivid & (hue >= 93) & (hue <= 137))
    detections = slot["yolo_states"]
    for label, fraction, opposite in (("RED", red, blue), ("BLUE", blue, red)):
        if fraction >= .68 and opposite < .10 and all(item == label for item in detections):
            return label
    if not detections and max(red, blue) <= .05 and rim_value >= 45:
        if rim_value - np.median(value) >= max(9., rim_value * .12):
            return "EMPTY"
    return "UNKNOWN"


from recognition_snapshot import TOPIC as RECOGNITION_TOPIC, encode_snapshot
from vision_recording import VisionRecording


class Vision(Node):
    def __init__(self, weights, device):
        super().__init__("conveyor_sort_vision")
        self.device = device
        self.rack = YOLO(str(weights / "rack_all_angles.pt"))
        self.tube = YOLO(str(weights / "tube_all_angles.pt"))
        self.rack.predict(np.zeros((HEIGHT, WIDTH, 3), dtype=np.uint8), imgsz=1280,
                          device=device, verbose=False)
        self.tube.predict(np.zeros((120, 120, 3), dtype=np.uint8), imgsz=320,
                          device=device, verbose=False)
        self.recording = VisionRecording(Path(__file__).resolve().parent / "recordings", self.get_logger())
        self.pending = None
        self.skip_frames = 0
        self.last_attempt = 0.
        self.previous_result = None
        self.create_timer(1., self.recording.finish_if_idle)
        self.create_subscription(String, REQUEST, self.request, 10)
        self.create_subscription(Image, RAW, self.frame, QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.create_subscription(Image, "/hospital/cctv/sort_table/image_raw",
                                 lambda msg: self.frame(msg, table=True),
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.create_subscription(Image, "/hospital/cctv/lab_a_dock/image_raw",
                                 lambda msg: self.frame(msg, dock=True),
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.create_subscription(Image, f"{LAB_A_OUTPUT_TOPIC}/image_raw",
                                 lambda msg: self.frame(msg, output=True),
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.create_subscription(Image, "/hospital/cctv/collection_amr_deck/image_raw",
                                 self.deck_frame,
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.deck_overlay = self.create_publisher(Image, "/hospital/cctv/collection_amr_deck/annotated",
                                                  qos_profile_sensor_data)
        self.output_overlay = self.create_publisher(Image, f"{LAB_A_OUTPUT_TOPIC}/annotated", qos_profile_sensor_data)
        self.dock_overlay = self.create_publisher(Image, "/hospital/cctv/lab_a_dock/annotated", qos_profile_sensor_data)
        self.table_overlay = self.create_publisher(Image, "/hospital/cctv/sort_table/annotated", qos_profile_sensor_data)
        self.last_moving_log = 0.
        self.announced = None
        self.conveyor_frame_seen = False
        self.stop = self.create_publisher(String, STOP, 10)
        self.result = self.create_publisher(String, RESULT, 10)
        self.web_snapshot = self.create_publisher(String, RECOGNITION_TOPIC, 1)
        self.overlay = self.create_publisher(Image, OVERLAY, qos_profile_sensor_data)
        self.photo_pub = self.create_publisher(
            CompressedImage, PHOTO_TOPIC, QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.get_logger().info("READY: waiting for conveyor test request")

    def publish_specimen_photo(self, header, preview):
        try:
            ok, encoded = cv2.imencode(".jpg", preview, [cv2.IMWRITE_JPEG_QUALITY, 85])
            if not ok or not 0 < encoded.nbytes <= MAX_PHOTO_BYTES:
                raise ValueError("JPEG encoding failed or exceeded 8 MiB")
            photo = CompressedImage(header=header, format="jpeg", data=encoded.tobytes())
            self.photo_pub.publish(photo)
        except (ValueError, cv2.error) as exc:
            self.get_logger().warning(f"Specimen photo skipped: {exc}")

    def request(self, msg):
        self.pending = json.loads(msg.data)
        self.recording.start(self.pending)
        self.skip_frames = 2 if self.pending["phase"] != "moving" else 0
        self.previous_result = None
        self.get_logger().info(f"{self.pending['id']}: {self.pending['phase']} request received")

    def read_frame(self, msg):
        pixels = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
        pixels = pixels[:, :msg.width * 3].reshape(msg.height, msg.width, 3)
        image = cv2.cvtColor(pixels, cv2.COLOR_RGB2BGR) if msg.encoding == "rgb8" else pixels.copy()
        self.recording.note_frame()
        return image

    def deck_frame(self, msg):
        if (self.pending is None or self.pending["phase"] != "collection_deck"
                or msg.encoding not in ("rgb8","bgr8")
                or (msg.width,msg.height) != (WIDTH,HEIGHT)):
            return
        image = self.read_frame(msg)
        if self.skip_frames:
            self.skip_frames -= 1
            return
        detected = detect_deck_markers(image)
        if detected is not None:
            center,yaw,markers = detected
            for marker in markers:
                cv2.circle(image,tuple(np.rint(marker).astype(int)),14,(0,255,255),2)
            uv = tuple(np.rint(np.mean(markers,axis=0)).astype(int))
            cv2.drawMarker(image,uv,(0,255,0))
        self.deck_overlay.publish(Image(header=msg.header,height=HEIGHT,width=WIDTH,
                                        encoding="bgr8",step=WIDTH*3,data=image.tobytes()))
        if detected is None:
            self.previous_result = None
            return
        if self.previous_result is None or np.linalg.norm(center-self.previous_result) > .003:
            self.previous_result = center
            return
        result = {"id":self.pending["id"],"kind":"collection_deck",
                  "xy":center.tolist(),"yaw":yaw}
        self.result.publish(String(data=json.dumps(result)))
        self.recording.finish(image, result=result)
        self.get_logger().info(f"{result['id']}: deck center XY={result['xy']}, yaw={yaw:.2f}")
        self.pending = None

    def frame(self, msg, table=False, dock=False, output=False):
        if not (table or dock or output) and not self.conveyor_frame_seen:
            self.conveyor_frame_seen = True
            self.get_logger().info(f"First conveyor image: {msg.width}x{msg.height}, encoding={msg.encoding}")
        if self.pending is None or msg.encoding not in ("rgb8", "bgr8"):
            return
        if (self.pending["phase"] == "collection_deck"
                or table != self.pending["phase"].startswith("table_")
                or dock != (self.pending["phase"] == "lab_a_dock")
                or output != (self.pending["phase"] == "lab_a_output")):
            return
        if (msg.width, msg.height) != (WIDTH, HEIGHT):
            return
        image = self.read_frame(msg)
        if self.skip_frames:
            self.skip_frames -= 1
            return
        if self.pending["phase"] != "moving":
            now = time.monotonic()
            if now - self.last_attempt < .45:
                return
            self.last_attempt = now
        if self.pending["phase"] == "moving":
            token = self.pending["id"]
            if self.announced != token:
                self.get_logger().info(f"{token}: conveyor RGB frames received")
                self.announced = token
            out = self.rack.predict(image, imgsz=1280, conf=.35, device=self.device, verbose=False)[0]
            boxes = [b.xyxy[0].tolist() for b in out.boxes]
            visible = [bb for bb in boxes if 16 < bb[0] < bb[2] < WIDTH - 16
                       and 16 < bb[1] < bb[3] < HEIGHT - 16
                       and PICKUP_Y_MIN <= world(((bb[0]+bb[2])/2, (bb[1]+bb[3])/2))[1] <= PICKUP_Y_MAX]
            now = time.monotonic()
            log_frame = now-self.last_moving_log >= 2.
            if log_frame:
                self.last_moving_log = now
                self.get_logger().info(f"{token}: moving rack candidates={len(boxes)}, in pickup window={len(visible)}")
            if len(visible) != 1:
                return
            x1, y1, x2, y2 = map(int, visible[0])
            crop = image[y1:y2, x1:x2]
            if not crop.size:
                return
            caps = self.tube.predict(crop, imgsz=320, conf=.35, device=self.device, verbose=False)[0].boxes
            if any(str(self.tube.names[int(cap.cls.item())]).upper() in ("RED", "BLUE") for cap in caps):
                self.stop.publish(String(data=self.pending["id"]))
                cv2.rectangle(image, (x1, y1), (x2, y2), (0, 220, 0), 3)
                cv2.putText(image, "Occupied rack - STOP", (x1, max(25, y1 - 8)),
                            cv2.FONT_HERSHEY_SIMPLEX, .75, (0, 220, 0), 2)
                self.recording.finish(image, result={"action": "stop_requested", "bbox": [x1, y1, x2, y2]})
                self.pending = None
                self.get_logger().info("Occupied rack detected: stop requested")
            return
        if output:
            image, output_crop = normalize_output_image(image)
        span = SPAN
        configure_rack_scale(span)
        preview, report = inspect_image(image, self.rack, self.tube, self.device)
        eligible = [r for r in report["racks"] if r["yaw_valid"] and len(r["slot_details"]) == 12]
        color = self.pending["phase"].removeprefix("table_").upper() if table else None
        full_red = color == "FULL_RED" or dock
        camera_center = (11.715, 4.50) if dock else TABLE_CENTER if table else None
        if output:
            camera_center = LAB_A_OUTPUT_CENTER
        if table:
            def is_target(rack):
                x1,y1,x2,y2 = rack["bbox"]
                x, y = world(((x1+x2)/2,(y1+y2)/2), camera_center)
                if full_red:
                    return np.linalg.norm(np.array([x, y]) - [2.57, 3.17]) < .075
                return (y > TABLE_CENTER[1]) == (color == "RED")
            eligible = [rack for rack in eligible if is_target(rack)]
        if output:
            output_name = None
            for name, expected in LAB_A_OUTPUT_RACKS.items():
                matches = []
                for candidate in eligible:
                    pixels = [slot["pixel_center"] for slot in candidate["slot_details"]]
                    xy = world(np.mean(pixels, axis=0), camera_center, span)
                    if np.linalg.norm(np.asarray(xy) - expected) < .035:
                        matches.append(candidate)
                if len(matches) != 1 or matches[0]["ambiguous_tube_match"]:
                    continue
                if all(resolve_slot(image, slot) == "EMPTY" for slot in matches[0]["slot_details"]):
                    output_name = name
                    eligible = matches
                    break
            else:
                eligible = []
                diagnostics = []
                for candidate in report["racks"]:
                    details = candidate["slot_details"]
                    pixels = [slot["pixel_center"] for slot in details]
                    xy = (tuple(round(value, 3) for value in world(
                        np.mean(pixels, axis=0), camera_center, span)) if pixels else None)
                    diagnostics.append({
                        "xy": xy, "yaw_valid": candidate["yaw_valid"], "slots": len(details),
                        "ambiguous": candidate["ambiguous_tube_match"],
                        "empty": sum(resolve_slot(image, slot) == "EMPTY" for slot in details),
                    })
                self.get_logger().info(f"Lab A output rack candidates: {diagnostics}")
        if dock:
            eligible = [rack for rack in eligible if not rack["ambiguous_tube_match"]]
        slots = []
        if len(eligible) == 1:
            rack = eligible[0]
            slots = [{"state": resolve_slot(image, item) if not rack["ambiguous_tube_match"] else item["state"],
                      "xy": list(world(item["pixel_center"], camera_center,span) if table or dock or output else world(item["pixel_center"]))} for item in rack["slot_details"]]
            palette = {"UNKNOWN": (20, 190, 255), "RED": (0, 0, 255),
                       "BLUE": (255, 80, 10), "EMPTY": (210, 210, 210)}
            for slot, detail in zip(slots, rack["slot_details"]):
                u, v = np.rint(detail["pixel_center"]).astype(int)
                cv2.circle(preview, (u, v), 8, palette[slot["state"]], 2)
        if output:
            x,y,width,height = output_crop
            preview = cv2.resize(preview[y:y+height,x:x+width], (WIDTH,HEIGHT))
        publisher = self.output_overlay if output else self.dock_overlay if dock else self.table_overlay if table else self.overlay
        publisher.publish(Image(header=msg.header, height=HEIGHT, width=WIDTH,
                                   encoding="bgr8", step=WIDTH * 3, data=preview.tobytes()))
        states = [slot["state"] for slot in slots]
        self.get_logger().info(f"{self.pending['id']}: stopped frame racks={len(report['racks'])}, "
                               f"valid poses={len(eligible)}, R/B/E/?="
                               f"{[states.count(c) for c in ('RED', 'BLUE', 'EMPTY', 'UNKNOWN')]}")
        valid = states == ["EMPTY"] * 12 if output else states == ["RED"] * 12 if full_red else (
            set(states) == ({"RED", "BLUE", "EMPTY"} if not table else {color, "EMPTY"})
        )
        if not valid:
            self.previous_result = None
            return
        center = np.mean([slot["xy"] for slot in slots], axis=0).tolist()
        if self.previous_result is None or self.previous_result[0] != states or np.linalg.norm(
                np.asarray(self.previous_result[1]) - center) > .003:
            self.previous_result = (states, center)
            return
        result = {"id": self.pending["id"], "xy": center, "yaw": rack["yaw_deg"], "slots": slots}
        if output:
            result["rack"] = output_name
        self.result.publish(String(data=json.dumps(result)))
        if self.pending["phase"] == "stopped":
            try:
                self.web_snapshot.publish(String(data=encode_snapshot(result, preview)))
            except Exception as exc:
                self.get_logger().warning(f"Web snapshot failed: {exc}")
        self.recording.finish(preview, result=result)
        if any(state in ("RED", "BLUE") for state in states):
            self.publish_specimen_photo(msg.header, preview)
        self.get_logger().info(f"{self.pending['id']}: published XY={center}, yaw={rack['yaw_deg']}")
        self.pending = None


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--weights", type=Path, default=WEIGHTS)
    parser.add_argument("--device", default="0")
    args = parser.parse_args()
    rclpy.init()
    node = Vision(args.weights, args.device)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.recording.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
