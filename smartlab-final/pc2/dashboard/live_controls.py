"""Web bridge for the uploaded lab_pkg/sign_goal_listener.py contract.
No cmd_vel publisher, Nav2 action client, or automatic command retry.
"""
from contextlib import contextmanager
import json
from threading import Lock, Thread
import time

import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from std_msgs.msg import Bool, Int32
from std_srvs.srv import SetBool, Trigger
from integration_store import database, initialize, log_event, DEFAULT_DB

RESULT_LABELS = {
    'emergency_stop': ('긴급정지 확인', '긴급정지 미확인 (AMR 속도 차단 유지)'),
    'emergency_resume': ('정지 해제 처리 성공 (실제 이동/도착과 별개)', '정지 해제 실패'),
    'call_room': ('채혈실 호출 접수 (도착과 별개)', '채혈실 호출 거절'),
    'call_room_arrival': ('채혈실 도착 성공', '채혈실 이동 실패'),
}
COMMAND_LABELS = {'stop':'긴급정지', 'resume':'정지 해제', 'call':'채혈실 호출',
                  'lab_a':'검사실 A 이동', 'lab_b':'검사실 B 이동'}
RESULT_KIND = {'stop':'emergency_stop', 'resume':'emergency_resume', 'call':'call_room'}
NAV_LABELS = {'IDLE':'대기', 'PENDING':'목표 대기', 'NAVIGATING':'주행 목표 처리 중',
              'ARRIVED':'목표 도착', 'FAILED':'이동 실패', 'FAULT':'오류 / 상태 불확실',
              'EMERGENCY_STOPPING':'긴급정지 확인 중', 'EMERGENCY_STOPPED':'긴급정지 상태',
              'RESUME_PENDING':'재개 대기', 'RESUMING':'재개 처리 중', 'SWITCHING_TO_ROOM':'채혈실로 목표 변경 중'}

class LiveControls(Node):
    def __init__(self, db_path=DEFAULT_DB):
        super().__init__('smart_lab_live_controls')
        self.db_path = db_path
        self._lock = Lock()
        self._stop_pub = self.create_publisher(Bool, '/amr/emergency_stop', 10)
        self._call_pub = self.create_publisher(Bool, '/call_room', 10)
        self._lab_pub = self.create_publisher(Int32, '/lab_id', 10)
        self._status_client = self.create_client(Trigger, '/amr/web_status')
        self._result_servers = [self.create_service(SetBool, f'/web/amr/{kind}_result', self._callback(kind)) for kind in RESULT_LABELS]
        self._remote = None
        self._received = float('-inf')
        self._query = None
        self._query_at = 0.0
        self._pending = None
        self._note = ''
        self._uncertain_command = False
        self.create_timer(0.25, self._poll_status)

    def _callback(self, kind):
        def receive(request, response):
            # data = AMR outcome; success = web receipt, even if outcome false.
            message = RESULT_LABELS[kind][0 if request.data else 1]
            try:
                with database(self.db_path) as db:
                    log_event(db, kind, 'amr_result', message)
                response.success = True
                response.message = 'received and stored'
            except Exception as exc:
                self.get_logger().error(f'Result storage failed: {exc}')
                response.success = False
                response.message = 'storage failed'
            return response
        return receive

    def _poll_status(self):
        now = time.monotonic()
        with self._lock:
            if self._query is not None:
                if self._query.done():
                    try:
                        result = self._query.result()
                        state = json.loads(result.message)
                        if not result.success or not isinstance(state, dict) or any(type(state.get(k)) is not bool for k in ('emergency_stop','stop_confirmed','resume_pending','uncertain_goal')) or not isinstance(state.get('results'),dict):
                            raise ValueError('Invalid AMR status')
                        self._remote, self._received = state, now
                        self._observe_pending(state, self._query_at)
                    except Exception:
                        self._received = float('-inf')
                    self._query = None
                elif now - self._query_at > 2:
                    self._query.cancel()
                    self._query = None
                    self._received = float('-inf')
            if self._pending and now >= self._pending['deadline']:
                self._note = COMMAND_LABELS[self._pending['action']] + ' · 결과 미확인 (자동 재전송 없음)'
                self._pending = None
                self._uncertain_command = True
            if self._query is None and self._status_client.service_is_ready():
                try:
                    self._query_at = now
                    self._query = self._status_client.call_async(Trigger.Request())
                except Exception:
                    self._received = float('-inf')

    def _observe_pending(self, state, query_at):
        p = self._pending
        if not p or query_at < p['sent']:
            return
        action = p['action']
        kind = RESULT_KIND.get(action)
        event = state['results'].get(kind) if kind else None
        if isinstance(event, dict) and type(event.get('sequence')) is int and type(event.get('success')) is bool and event['sequence'] > p['baseline']:
            self._note = RESULT_LABELS[kind][0 if event['success'] else 1]
        elif action == 'stop' and state['emergency_stop'] and state['stop_confirmed'] and not state['resume_pending']:
            self._note = 'AMR 상태 조회: 정지 확인'
        elif action in ('lab_a','lab_b') and ('LabA' if action == 'lab_a' else 'LabB') in (state.get('active_stop'), state.get('pending_stop')):
            self._note = 'AMR 상태 조회: 검사실 목표 확인 (도착과 별개)'
        else:
            return
        if action == 'stop' and state['emergency_stop'] and state['stop_confirmed'] and not state['resume_pending']:
            self._uncertain_command = False
        self._pending = None

    def _status_locked(self):
        fresh = self._remote is not None and time.monotonic() - self._received < 2.5
        state = self._remote if fresh else {}
        p = self._pending['action'] if self._pending else None
        uncertain = not fresh or state.get('uncertain_goal', True) or self._uncertain_command
        stopped = state.get('emergency_stop', False)
        enabled = fresh and not uncertain and not p and not state.get('resume_pending')
        busy = any(state.get(k) for k in ('active_stop','pending_stop','paused_stop'))
        # STOP remains available during other pending requests or stale status.
        stop_ready = self._stop_pub.get_subscription_count() > 0
        reset_ready = enabled and stopped and state.get('stop_confirmed') and stop_ready
        call_ready = enabled and self._call_pub.get_subscription_count() > 0
        lab_ready = enabled and not stopped and not busy and self._lab_pub.get_subscription_count() > 0
        destination = state.get('pending_stop') or state.get('active_stop') or state.get('paused_stop')
        parts = [NAV_LABELS.get(state.get('navigation_state'), 'AMR 상태 조회 대기') if fresh else 'AMR 상태 서비스 연결 지연']
        if stopped:
            parts.append('정지 확인' if state.get('stop_confirmed') else '정지 미확인')
        if destination: parts.append('목표: ' + str(destination))
        if p: parts.append(COMMAND_LABELS[p]+' 결과 대기')
        elif self._note: parts.append('최근 처리: ' + self._note)
        if self._uncertain_command: parts.append('명령 결과 불명 · 정지 확인 후 재개 가능')
        return dict(stop_ready=bool(stop_ready), reset_ready=bool(reset_ready), call_ready=bool(call_ready), lab_ready=bool(lab_ready), uncertain=bool(uncertain), message=' · '.join(parts), connected=fresh, remote=state, pending=p)

    def status(self):
        with self._lock:
            return self._status_locked()

    def command(self, action):
        if action not in COMMAND_LABELS: return 400, '지원하지 않는 요청', None
        with self._lock:
            state = self._status_locked()
            key = {'stop':'stop_ready','resume':'reset_ready','call':'call_ready','lab_a':'lab_ready','lab_b':'lab_ready'}[action]
            if not state[key]: return 409, 'AMR 연결 또는 현재 상태에서 해당 명령을 보낼 수 없습니다.', None
            if action == 'stop' and self._pending and self._pending['action']=='stop':
                return 409, '긴급정지 결과 확인 중입니다.', None
            kind = RESULT_KIND.get(action)
            # Baseline is the last observed sequence, not a request ID (Bool contract).
            event = (self._remote or {}).get('results',{}).get(kind,{})
            baseline = event.get('sequence',0) if isinstance(event,dict) else 0
            if type(baseline) is not int: baseline = 0
            try:
                if action in ('stop','resume'): self._stop_pub.publish(Bool(data=action=='stop'))
                elif action=='call': self._call_pub.publish(Bool(data=True))
                else: self._lab_pub.publish(Int32(data=1 if action=='lab_a' else 2))
            except Exception:
                self._uncertain_command = True
                return 502, '토픽 발행 오류 · AMR 상태 확인 필요', None
            sent = time.monotonic()
            self._pending = dict(action=action, baseline=baseline, sent=sent, deadline=sent+(20 if action=='resume' else 10))
            self._note = ''
            return 202, None, COMMAND_LABELS[action]+' 토픽 발행 · AMR 처리 결과 대기'

@contextmanager
def live_bridge(db_path=DEFAULT_DB):
    initialize(db_path)
    rclpy.init(args=[])
    node = LiveControls(db_path)
    executor = SingleThreadedExecutor(); executor.add_node(node)
    worker = Thread(target=executor.spin, daemon=True); worker.start()
    try: yield node
    finally:
        executor.shutdown(); worker.join(); node.destroy_node(); rclpy.try_shutdown()
