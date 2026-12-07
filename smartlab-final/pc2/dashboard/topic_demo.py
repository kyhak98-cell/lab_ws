"""ROS 2 dummy transport. This module uses only the /smart_lab_demo namespace."""
from contextlib import contextmanager
import json
import sqlite3
from threading import Event, Lock, Thread
import time
from uuid import uuid4

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import String

from demo_controls import DemoControls
from demo_data import STAGES
from qr_demo_data import DEMO_QR_TOPIC, DEMO_RESULT_TOPIC, QR_INTERVAL, qr_demo_snapshot, result_demo_snapshot, demo_prefix
from integration_store import DEFAULT_DB, initialize, save_scan, save_result

REQUEST = "/smart_lab_demo/amr/request"
STATUS = "/smart_lab_demo/amr/status"
TIMEOUT = 2.0
ACTIONS = ("stop", "resume", "call")


def publish(publisher, data):
    publisher.publish(String(data=json.dumps(data, ensure_ascii=False)))


def load(message):
    try:
        payload = json.loads(message.data)
    except ValueError:
        return {}
    return payload if isinstance(payload, dict) else {}


def waiting():
    return None, [], {
        "status": "ROS 2 더미 상태 수신 대기", "controls": None,
        "robot": None, "path": [], "destination": None,
    }


class DummyAmr(Node):
    def __init__(self):
        super().__init__("smart_lab_dummy_amr")
        self.scenario = DemoControls(STAGES, time.monotonic())
        self.status_publisher = self.create_publisher(String, STATUS, 10)
        self.create_subscription(String, REQUEST, self.on_request, 10)
        self.create_timer(.25, self.on_tick)
        self.qr_publisher = self.create_publisher(String, DEMO_QR_TOPIC, 10)
        self.result_publisher = self.create_publisher(String, DEMO_RESULT_TOPIC, 10)
        self.qr_prefix = demo_prefix()
        self.active_index = None
        self.registration = None
        self.last_qr = float('-inf')
        self.last_result = float('-inf')
        self.first_qr = None

    def send_status(self, state, reply=None):
        run, events, amr = state
        publish(self.status_publisher, {"run": run, "events": events, "amr": amr, "reply": reply})

    def on_tick(self):
        now = time.monotonic()
        state = self.scenario.snapshot(now)
        self.send_status(state)
        self.sync_specimen(state, now)

    def sync_specimen(self, state, now):
        run, _, amr = state
        index = run['id'] - 1
        # A recalled run never generates a new inspection result.
        if self.scenario.return_route is not None:
            return
        if self.active_index != index:
            self.active_index = index
            self.registration = qr_demo_snapshot(index, self.qr_prefix)
            self.last_qr = self.last_result = float('-inf')
            self.first_qr = None
        # Periodic re-send supports late subscribers; SQLite de-duplicates it.
        if self.qr_publisher.get_subscription_count() and now - self.last_qr >= QR_INTERVAL:
            publish(self.qr_publisher, self.registration)
            self.last_qr = now
            if self.first_qr is None:
                self.first_qr = now
        # Stage 4 is reached only after inspection ends at 36 s of active time.
        # Leave time between first QR and result; repeated results tolerate DDS ordering.
        if (run['stage'] >= 4 and amr['controls'] != 'stopped'
                and self.result_publisher.get_subscription_count()
                and self.first_qr is not None and now > self.first_qr
                and now - self.last_result >= 1.0):
            publish(self.result_publisher, result_demo_snapshot(index, self.registration))
            self.last_result = now

    def on_request(self, message):
        request = load(message)
        request_id = request.get("request_id")
        expires = request.get("expires_at")
        if not isinstance(request_id, str) or not isinstance(expires, (int, float)):
            return
        action = request.get("action")
        now = time.monotonic()
        state = None
        if action in ACTIONS and time.time() <= expires:
            state = self.scenario.command(action, now)
        self.send_status(
            state if state is not None else self.scenario.snapshot(now),
            {"request_id": request_id, "accepted": state is not None},
        )


class WebBridge(Node):
    def __init__(self, db=DEFAULT_DB):
        super().__init__("smart_lab_web_bridge")
        self.request_publisher = self.create_publisher(String, REQUEST, 10)
        self.create_subscription(String, STATUS, self.on_status, 10)
        self.lock = Lock()
        self.command_lock = Lock()
        self.ready = Event()
        self.latest = waiting()
        self.last_received = float("-inf")
        self.pending = None
        self.reply = None
        self.db = db
        initialize(db)
        self.create_subscription(String, DEMO_QR_TOPIC, self.on_qr, 10)
        self.create_subscription(String, DEMO_RESULT_TOPIC, self.on_result, 10)

    def on_qr(self, message):
        try:
            save_scan(load(message), self.db, source="demo_qr")
        except (ValueError, TypeError, sqlite3.Error) as exc:
            self.get_logger().warning(f"Demo QR rejected: {exc}")

    def on_result(self, message):
        try:
            save_result(load(message), self.db, source="demo_qr")
        except (ValueError, TypeError, sqlite3.Error) as exc:
            self.get_logger().warning(f"Demo result rejected: {exc}")

    def on_status(self, message):
        report = load(message)
        amr = report.get("amr")
        events = report.get("events")
        if not isinstance(amr, dict) or not isinstance(events, list) or not isinstance(report.get("run"), dict):
            return
        reply = report.get("reply")
        with self.lock:
            self.latest = report["run"], events, amr
            self.last_received = time.monotonic()
            if self.pending is not None and isinstance(reply, dict) and reply.get("request_id") == self.pending:
                self.reply = reply.get("accepted") is True
                self.ready.set()

    def snapshot(self):
        with self.lock:
            if time.monotonic() - self.last_received >= 2:
                return waiting()
            return self.latest

    def command(self, action):
        if not self.command_lock.acquire(blocking=False):
            return 409, "이전 요청의 응답 대기 중입니다.", None
        try:
            return self._command(action)
        finally:
            self.command_lock.release()

    def _command(self, action):
        request_id = uuid4().hex
        with self.lock:
            if time.monotonic() - self.last_received >= 2 or not self.request_publisher.get_subscription_count():
                return 503, "ROS 2 더미 노드 연결 대기 중입니다.", None
            self.ready.clear()
            self.pending = request_id
            self.reply = None
        try:
            publish(self.request_publisher, {
                "request_id": request_id, "action": action, "expires_at": time.time() + TIMEOUT,
            })
            if not self.ready.wait(TIMEOUT):
                return 504, "ROS 2 더미 노드의 응답을 받지 못했습니다.", None
            with self.lock:
                if not self.reply:
                    return 409, "현재 AMR 상태에서 선택할 수 없습니다.", None
                return 200, None, self.latest
        finally:
            with self.lock:
                self.pending = None


@contextmanager
def web_bridge():
    rclpy.init(args=[])
    node = WebBridge()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    worker = Thread(target=executor.spin, daemon=True)
    worker.start()
    try:
        yield node
    finally:
        executor.shutdown()
        worker.join()
        node.destroy_node()
        rclpy.try_shutdown()


def main():
    rclpy.init()
    node = DummyAmr()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
