"""Wait for a live conveyor image, request inspection, and print matching results."""

import json
from pathlib import Path
from time import monotonic
from collections import deque
from uuid import uuid4

from run_conveyor_live import main


def run(inspection_class, before_request=None):
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rosidl_runtime_py.convert import message_to_ordereddict
    from sensor_msgs.msg import Image
    from specimen_interfaces.msg import SpecimenResult
    from std_msgs.msg import String

    camera = "/hospital/cctv/conveyor_pickup/image_raw"
    debug = Path(__file__).resolve().parent / "live_debug"
    inspection_id = f"color-live-{uuid4().hex[:8]}"
    results = []
    status = {}
    frame_received = False
    gate_done = False
    frames = deque(maxlen=1)

    def on_frame(frame):
        nonlocal frame_received
        frame_received = True
        if before_request is not None and not gate_done:
            frames.append(frame)

    def on_result(msg):
        if msg.inspection_id == inspection_id:
            results.append(message_to_ordereddict(msg))

    def on_status(msg):
        update = json.loads(msg.data)
        if update.get("inspection_id") == inspection_id:
            status.update(update)

    rclpy.init(args=[
        "--ros-args", "-p", f"camera_topic:={camera}", "-p", "device:=cuda:0",
        "-p", f"debug_dir:={debug}",
    ])
    executor = SingleThreadedExecutor()
    nodes = []
    try:
        inspection = inspection_class()
        nodes.append(inspection)
        client = Node("conveyor_inspection_once", use_global_arguments=False)
        nodes.append(client)
        for node in nodes:
            executor.add_node(node)

        request = client.create_publisher(String, "/inspection/request", 10)
        client.create_subscription(SpecimenResult, "/inspection/result", on_result, 10)
        client.create_subscription(String, "/inspection/status", on_status, 10)
        probe = client.create_subscription(Image, camera, on_frame, qos_profile_sensor_data)

        print(f"Waiting for camera: {camera}", flush=True)
        deadline = monotonic() + 20
        while monotonic() < deadline:
            executor.spin_once(timeout_sec=0.2)
            if frame_received and request.get_subscription_count():
                break
        else:
            reason = "REQUEST_SUBSCRIBER_TIMEOUT" if frame_received else "CAMERA_NOT_STREAMING"
            raise SystemExit(reason)

        if before_request is not None:
            if before_request(executor, inspection, frames, inspection_id) is False:
                return
            gate_done = True
        client.destroy_subscription(probe)
        print(f"Requesting: {inspection_id}", flush=True)
        request.publish(String(data=inspection_id))

        deadline = monotonic() + 60
        while monotonic() < deadline:
            executor.spin_once(timeout_sec=0.2)
            if status.get("state") in ("ERROR", "REJECTED"):
                raise SystemExit(json.dumps(status, ensure_ascii=False))
            if status.get("state") == "DONE" and len(results) >= status["rack_count"]:
                print(json.dumps({"status": status, "results": results}, ensure_ascii=False, indent=2))
                break
        else:
            raise SystemExit(f"RESULT_TIMEOUT: {status}, received={len(results)}")
    except KeyboardInterrupt:
        raise SystemExit(130)
    finally:
        executor.shutdown()
        for node in reversed(nodes):
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main(run)
