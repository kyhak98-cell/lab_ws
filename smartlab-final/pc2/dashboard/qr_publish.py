"""Publish three-field QR JSON from an image or synthetic sample on a test domain."""
import argparse
import json
import time
from integration_store import QR_TOPIC, validate_scan
from qr_demo_data import demo_prefix, qr_demo_snapshot


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    inputs = parser.add_mutually_exclusive_group()
    inputs.add_argument('--image', help='Decode a QR image using OpenCV')
    inputs.add_argument('--json', help='Read the exact QR JSON from a file')
    inputs.add_argument('--cycle', action='store_true', help='Repeat synthetic QR registrations only')
    parser.add_argument('--interval', type=float, default=5.0)
    parser.add_argument('--topic', default=QR_TOPIC)
    args = parser.parse_args()
    if not 0.1 <= args.interval <= 3600:
        parser.error('--interval must be 0.1–3600 seconds')
    prefix = demo_prefix()
    data = qr_demo_snapshot(0, prefix)
    if args.image:
        try:
            import cv2
        except ImportError:
            raise SystemExit('OpenCV required: install python3-opencv or opencv-python')
        img = cv2.imread(args.image)
        if img is None:
            raise SystemExit('QR image not found')
        raw, _, _ = cv2.QRCodeDetector().detectAndDecode(img)
        if not raw:
            raise SystemExit('No readable QR')
        data = json.loads(raw)
    elif args.json:
        from pathlib import Path
        data = json.loads(Path(args.json).read_text(encoding='utf-8'))
    data = validate_scan(data)
    import rclpy
    from rclpy.node import Node
    from std_msgs.msg import String
    rclpy.init()
    node = Node('smart_lab_qr_test_publisher')
    pub = node.create_publisher(String, args.topic, 10)
    try:
        end = time.monotonic()+5
        while not pub.get_subscription_count() and time.monotonic()<end:
            rclpy.spin_once(node, timeout_sec=.1)
        if not pub.get_subscription_count():
            raise SystemExit('QR subscriber not connected')
        index = 0
        while rclpy.ok():
            if args.cycle:
                data = validate_scan(qr_demo_snapshot(index, prefix))
            if pub.get_subscription_count():
                pub.publish(String(data=json.dumps(data, ensure_ascii=False)))
                print('Published:', data, flush=True)
                index += 1
            if not args.cycle:
                rclpy.spin_once(node, timeout_sec=.5)
                break
            end = time.monotonic()+args.interval
            while rclpy.ok() and time.monotonic()<end:
                rclpy.spin_once(node, timeout_sec=min(.1, max(0, end-time.monotonic())))
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

if __name__=='__main__':
    main()
