"""Detect a rack in the pickup zone and request a belt stop once."""
import numpy as np
import cv2
import rclpy
from sensor_msgs.msg import Image
from std_msgs.msg import String
from rclpy.qos import qos_profile_sensor_data
from ultralytics import YOLO
import argparse
import time
from uuid import uuid4


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("rack_weight")
    args = ap.parse_args()
    model = YOLO(args.rack_weight)
    rclpy.init()
    node = rclpy.create_node("conveyor_pickup_watch")
    publisher = node.create_publisher(String, "/conveyor/stop_request", 10)
    run_id = uuid4().hex[:12]
    hits = 0
    sent = False
    acknowledged = False
    last = 0.0

    def ack(msg):
        nonlocal acknowledged
        if msg.data == run_id:
            acknowledged = True
            print(f"BELT_STOP_ACK {run_id}", flush=True)

    def inspect(msg):
        nonlocal hits, sent, last
        now = time.monotonic()
        if sent or not publisher.get_subscription_count() or now - last < .15:
            return
        if msg.encoding not in ("rgb8", "bgr8") or msg.step < msg.width * 3:
            return
        last = now
        rows = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)
        img = rows[:, :msg.width*3].reshape(msg.height, msg.width, 3)
        if msg.encoding == "rgb8":
            img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
        boxes = model.predict(img, imgsz=1280, conf=.5, device="cpu", verbose=False)[0].boxes
        pickup = []
        for box in boxes:
            x1, y1, x2, y2 = box.xyxy[0].tolist()
            if .25*msg.width <= (x1+x2)/2 <= .75*msg.width and .28*msg.height <= (y1+y2)/2 <= .72*msg.height:
                pickup.append((round((x1+x2)/2, 1), round((y1+y2)/2, 1)))
        hits = hits + 1 if len(pickup) == 1 else 0
        if hits >= 2:
            sent = True
            print(f"RACK_DETECTED {run_id} pixel={pickup[0]}", flush=True)
            publisher.publish(String(data=run_id))
            print(f"BELT_STOP_REQUEST {run_id}", flush=True)

    try:
        node.create_subscription(String, "/conveyor/stop_applied", ack, 10)
        node.create_subscription(Image, "/hospital/cctv/conveyor_pickup/image_raw", inspect,
                                 qos_profile_sensor_data)
        print("BELT_WATCH_READY", flush=True)
        while rclpy.ok() and not acknowledged:
            rclpy.spin_once(node, timeout_sec=.2)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
