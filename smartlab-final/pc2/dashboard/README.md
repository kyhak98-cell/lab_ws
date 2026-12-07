## 검사실 1 회전 스캐너 연동

외부 PC에서 ROS 2 Jazzy를 source하고 각 터미널에서 `export ROS_DOMAIN_ID=152`를 설정합니다. 아래 실제 AMR 연동 절차의 세 프로세스를 시뮬레이션보다 먼저 시작합니다. 같은 DDS 네트워크에서 외부 PC 브라우저로 http://127.0.0.1:5003 에 접속합니다.

일반 및 live 화면에는 가상 환자 24명의 기존 기록이 표시됩니다. 회전 스캔 후 `/smart_lab/specimen/scanned` (std_msgs/msg/String JSON)에서 검체별 ID, name, slot, scanner_slot, exam_result, exam_type, date_hour_min_sec, job을 한 건으로 받습니다. 작업별로 같은 슬롯의 동일 메시지는 한 번만 저장합니다. 기존 QR 등록 및 결과 토픽도 지원합니다. 이 데이터는 시연용이며 실제 환자 정보가 아닙니다.

# Smart Lab — 검체 이송·검사 관제

ROS2 Jazzy + Flask + SQLite. Isaac Sim/Nav2 위치를 읽는 일반 모드, 실제 AMR 토픽 및 결과 서비스 연동 모드, 기존 더미 모드를 분리했습니다. 오른쪽 검체 정보 DB는 QR 초기 정보 3개와 검사실 결과를 분리 수신하여 표시합니다. 환자 개인정보는 수집하지 않습니다. 웹 서버는 localhost 전용이며 운영용 안전 시스템이나 의료 데이터 시스템이 아닙니다.

## 설치

압축을 푼 `08-ros-topic-demo` 폴더에서 실행합니다. ROS2 Jazzy의 Python(rclpy가 import 가능한 환경)을 사용하세요.

```bash
source /opt/ros/jazzy/setup.bash
python3 -m pip install -r requirements.txt
```

Ubuntu 시스템 Python이 externally-managed이면 ROS2와 호환되는 기존 가상환경 또는 `python3 -m venv --system-site-packages .venv`를 사용하세요. 모든 터미널은 동일한 환경과 ROS_DOMAIN_ID/RMW_IMPLEMENTATION을 사용해야 합니다. 실제 AMR 워크스페이스는 필요하면 추가 source 합니다.

## A. 실제 AMR 연동 (사용자 제공 lab_ws 기준)

**[README_AMR_LINK_KO.md](README_AMR_LINK_KO.md)** 참조. 실제 AMR에서는 긴급정지/재개가 `/amr/emergency_stop` Bool 토픽이며, 웹은 `/web/amr/*_result` SetBool 결과 서버 4개를 제공하고 `/amr/web_status` Trigger 상태 서비스를 조회합니다. 이전 Trigger 긴급정지/해제 클라이언트는 대체했습니다.

Isaac Sim, Nav2, sign_goal_listener 실행 후 같은 ROS 환경에서 터미널별로:

```bash
python3 ros_monitor.py
python3 qr_receiver.py
python3 app.py --live --port 5003
```

각 명령은 별도 터미널에서 실행합니다. 웹은 http://127.0.0.1:5003 입니다. 더미 데이터와 실제 AMR 제어는 혼합하지 않습니다. 실제 AMR 측 `tools/web_result_receiver.py`는 동시에 실행하지 마세요. 읽기 전용은 `python3 app.py --port 5003`.

## B. ROS2 더미 공정 및 QR DB 시연

테스트 전용 도메인(예: 77), 모든 터미널의 환경 동일:

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=77
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
```

터미널 1: `python3 topic_demo.py`  
터미널 2: `python3 app.py --demo --port 5003`

웹: http://127.0.0.1:5003. 기존 48초 AMR 공정과 검사 결과를 동기화합니다. 공정 1회에 대표 검체 1개의 실험을 시연합니다. 최초 QR 등록 → 6초 적재 → 12초 운반 → 28초 검사실 도착 및 검사 → 36초 검사 완료 결과 → 42초 배치 완료. 48초에 다음 실험 시작. A-1/A-2/A-3/B-1/B-2/B-3 순환; B 타입은 검사실 B로 향하는 모의 경로를 사용합니다. 시간은 정상 진행 기준이며 긴급정지 중에는 진행이 멈춥니다. 검사 완료 전 채혈실 복귀를 요청하면 해당 실험은 검사 대기 상태로 남고 다음 공정은 새 ID를 사용합니다.

- `/smart_lab_demo/specimen/qr`: 초기 3개 필드. 같은 실험의 등록 정보를 5초마다 재전송(중복 저장 없음).
- `/smart_lab_demo/specimen/result`: 검사 완료 단계 이후에만 ID와 검사 결과 발행. 같은 결과는 재전송하더라도 DB와 이벤트 중복 없음.
- WebBridge가 수신 후 `source=demo_qr`로 저장, 실제 QR 기록과 분리 조회. 화면은 검사 결과가 NULL이면 검사 대기, 결과 수신 시 결과 문자열을 표시합니다.

확인:
```bash
ros2 topic echo /smart_lab_demo/specimen/qr std_msgs/msg/String
ros2 topic echo /smart_lab_demo/specimen/result std_msgs/msg/String
```

## C. 실제 QR 데이터 계약 및 테스트

두 토픽 모두 `std_msgs/msg/String` (JSON 문자열), reliable/volatile, depth 10.

1. `/smart_lab/specimen/qr`: QR 인식 직후 3개 필드로 등록.
   - `ID`: 실험별 고유 문자열, 최대 128자.
   - `date_hour_min_sec`: 수집 시간, `YYYY-MM-DD HH:MM:SS` (한국 시간 KST, 24시간제).
   - `exam_type`: A 또는 B.

```json
{"ID":"EXP-001","date_hour_min_sec":"2026-12-03 14:30:00","exam_type":"A"}
```

2. `/smart_lab/specimen/result`: 검사실에서 실제 검사가 완료된 후 발행. 해당 검체의 ID를 반드시 유지하세요.

```json
{"ID":"EXP-001","exam_result":"A-2"}
```

A 결과는 A-1/A-2/A-3, B 결과는 B-1/B-2/B-3만 허용합니다. 등록 전 결과, 타입 불일치, 잘못된 시간·JSON·필드는 거부합니다. 동일한 등록/결과 재전송은 무시하며, 기존 수집 시간/검사 타입 및 확정 결과를 덮어쓰지 않습니다. 초기 등록이 수신된 후 결과를 보내야 합니다. 결과 발행 노드가 실제 검사 완료 시점과 ID 매칭을 책임집니다. 웹은 실제 검사 수행이나 AMR 도착을 독립적으로 검증하지 않으며 결과 토픽만으로 AMR을 제어하지 않습니다. 분류 전후 각 검체의 ID 추적과 실제 검사 결과 발행은 Vision/검사 팀 연동이 필요합니다.

SQLite 파일: `instance/smart-lab.sqlite3`, 테이블 `qr_experiments`. 검사 결과는 초기 NULL, 결과 수신 시 동일 행 UPDATE. 기존 NOT NULL 스키마는 최초 실행 시 트랜잭션으로 이전하며 기존 레코드/이벤트를 보존합니다. 실제 사용 중인 DB는 교체 전 백업하세요. 웹은 최근 50건을 내부 행 번호 최신순으로 표시합니다. 선택한 기록의 결과가 갱신되면 화면에도 반영됩니다.

실제 수신 경로 시험: 테스트 전용 도메인 및 별도 폴더에서 각각 실행:
```bash
python3 qr_receiver.py
python3 app.py --port 5003
```
별도 터미널에서 초기 등록 후 웹의 검사 대기를 확인하고 결과를 발행:
```bash
python3 qr_publish.py --json samples/qr_sample.json
ros2 topic pub --once -w 1 /smart_lab/specimen/result std_msgs/msg/String '{data: "{\"ID\":\"EXP-001\",\"exam_result\":\"A-2\"}"}'
```
`python3 qr_publish.py --image samples/dummy_specimen_qr.png`도 같은 초기 데이터를 발행합니다(OpenCV 설치 필요). `--cycle --interval 5`는 초기 QR 등록만 반복하는 테스트입니다. 기존 실제 QR/결과 토픽에 발행하는 테스트는 반드시 운영 DB/실제 장비와 분리하세요.

## D. 공정 및 이벤트

`qr_receiver.py`는 기존 `/smart_lab/events` (String JSON)도 구독합니다. `event_id` 고유 ID, `message` 표시 문구, 선택적 `stage` 정수 0~5. 예: `{"event_id":"event-001","stage":2,"message":"AMR 출발"}`. QR 초기 저장 및 검사 결과 갱신 성공은 오른쪽 검체 정보 이벤트에 각각 기록됩니다. 왼쪽 AMR 토픽(이벤트)은 AMR 적재·출발·도착 및 제어 결과를, 오른쪽은 QR 저장·분류·검사·배치 공정을 표시합니다. 각 목록은 최근 10건을 독립적으로 표시하며 최신 한 건만 빨간색입니다. 기존 공정 이벤트는 `stage` 1~3이면 AMR, 그 외 또는 stage 미지정이면 검체/공정으로 분류합니다. 발행 측에서 `event_group`을 `amr` 또는 `specimen`으로 지정하면 해당 분류가 우선합니다. 기존 DB의 구분 정보 없는 공정 이벤트는 검체/공정으로 표시합니다. 기존 `/api/state`의 `recent_events`와 `/api/events`의 `events`는 유지하고 `amr_events`, `specimen_events`를 추가합니다. QR 결과가 AMR 이동 명령을 자동 발행하지 않습니다.

## 검증 범위

Python/JavaScript 문법, QR 데이터 검증 및 DB 저장, ROS 모의 수신 및 기존 AMR 모의 테스트. 실제 ROS2/Isaac Sim 및 브라우저 통합 실행은 별도 확인이 필요합니다.

## 최종 대리석 타일 미니맵

새 연구실 USDA와 텍스처를 반영한 1450×700 미니맵을 포함합니다. 기본 미니맵은 기존 USD 투영 도식에 최종 재질과 실제 바닥 텍스처를 적용한 것으로 Isaac Sim RGB 캡처가 아닙니다. 실제 렌더가 필요한 경우 Isaac Sim을 종료한 상태에서 `~/isaacsim/python.sh tools/capture_hospital_topview.py` 실행 후 웹 서버를 재시작합니다. 새 파일명은 `static/maps/hospital_marble_tiles_topview.png`입니다. 기존 지도 해상도, 원점, TF/경로 변환, 분류 및 AMR 제어는 유지합니다. 실시간 /map 내용이나 좌표가 다르면 기존 안전 로직대로 실시간 흑백 지도로 전환합니다.
