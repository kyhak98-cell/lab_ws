# Smart Lab 웹 — lab_ws_social_random_researchers(1) 연동

기준: smart_lab_dashboard_integrated_selection.zip + 사용자 제공 AMR ZIP.
AMR 소스, Nav2, Social Costmap, 충돌 회피, Footprint, 도킹, 연구원 이동은 변경하지 않음. AMR 측 sign_goal_listener.py가 이미 명령 구독 및 결과 서비스 클라이언트, 상태 서버를 구현함. 웹의 live_controls.py, app.py, templates/index.html만 교체. 랙 분류/SQLite 저장 및 더미 모드를 사용. 원본 지도 PNG/YAML/points 파일은 양쪽 ZIP에서 바이트 단위로 동일함을 확인.

## 실행
기존 웹 DB를 유지하려면 패치 ZIP을 기존 `08-ros-topic-demo` 폴더에 풀어 덮어쓰기. 기존 웹 서버를 먼저 종료. AMR 및 웹의 모든 ROS 터미널은 현재 실제 AMR과 같은 ROS_DOMAIN_ID 및 RMW_IMPLEMENTATION 사용 (더미 77을 임의로 설정하지 않음).

AMR: 기존 Isaac Sim, Nav2, sign_goal_listener 실행 절차 유지. AMR 측 예제 `tools/web_result_receiver.py`는 실제 웹 서버와 동시에 실행하지 말 것 (동일 서비스명).

웹 프로젝트 폴더의 각 터미널에서:
```
source /opt/ros/jazzy/setup.bash
# 기존 AMR 터미널과 같은 ROS 환경/워크스페이스 설정 적용
```
터미널 1: `python3 ros_monitor.py`
터미널 2: `python3 qr_receiver.py`
터미널 3: `python3 app.py --live --port 5003`
접속: http://127.0.0.1:5003
`LAB_POINTS_FILE`은 AMR Nav2 실행에 사용하는 보정 좌표 파일과 동일하게 설정. 기존 --stop-service 및 --reset-service 옵션은 제거 (실제 인터페이스가 Bool 토픽이므로).

## ROS 인터페이스 (원본 AMR 소스 기준)
- Web publisher → AMR subscriber: `/amr/emergency_stop` std_msgs/msg/Bool true=STOP, false=RESUME; `/call_room` Bool true=Room; `/lab_id` Int32 1=LabA, 2=LabB.
- AMR client → Web server: `/web/amr/emergency_stop_result`, `/web/amr/emergency_resume_result`, `/web/amr/call_room_result`, `/web/amr/call_room_arrival_result`, 모두 std_srvs/srv/SetBool. request.data = AMR 처리 결과. response.success = 웹의 결과 저장 성공 여부 (AMR 결과와 별개). 이벤트 기록은 integration_events에 저장.
- Web client → AMR server: `/amr/web_status` std_srvs/srv/Trigger, response.message JSON. 0.25초 타이머에서 비동기 조회, 2.5초 이상 갱신 없으면 이동 명령 차단. STOP은 토픽 구독자가 연결되어 있으면 상태 조회 지연 시에도 요청 가능.
- `/map`, `/tf`, `/tf_static`, `/plan`: 기존 ros_monitor.py 유지. map→base_link 조회. `/amcl_pose` 직접 구독 대신 AMCL 기반 TF 사용.
- `/smart_lab/specimen/qr`, `/smart_lab/events`: String JSON 수신 (QR 실험 결과는 README.md의 계약 참고). AMR 파일에서 이 공정 토픽을 직접 발행하지 않으므로 전체 6단계는 통합 공정 노드에서 발행해야 함. AMR 목표/정지 결과를 검체 검사 완료로 해석하지 않음.

## 명령 처리
- POST /api/live/amr JSON action: stop, resume, call, lab_a, lab_b. HTTP 202는 발행만 의미하고 실제 완료가 아님. 결과 서비스 수신은 DB 저장 및 이벤트 표시. 현재 상태와 버튼 활성화는 AMR의 Trigger 상태 응답으로 판단. 정지 확인 후 재개 가능, 검사실 이동은 AMR이 idle 상태이고 목표가 없을 때 가능. 정지 중 Room 호출은 목표를 저장하며 자동 재개하지 않음. 호출 접수/도착은 별개. 검사실 이동은 별도 수락/도착 결과 서비스가 없으므로 상태 조회에 나타난 목표만 확인하며, 확인되지 않으면 결과 미확인으로 표시.
- 자동 명령 재전송 없음. 명령 결과 미확인 타임아웃 후 이동 명령 차단, 다시 명시적으로 STOP을 보내고 정지 상태 확인 후 해제. 원본 Bool/Int32 명령에 요청 ID가 없으므로 동시 외부 발행/노드 재시작 시 결과를 특정 요청과 확정적으로 연결할 수 없음. 동일 명령은 한 웹에서만 발행할 것. AMR 상태/결과를 현장에서 확인.
- Web은 /cmd_vel을 발행하거나 Nav2 goal을 직접 취소하지 않음. 본 기능은 시뮬레이션용 소프트웨어 제어이며 하드웨어 안전 인증 E-stop이 아님.

## 연결 진단
```
ros2 node list
ros2 topic info /amr/emergency_stop -v
ros2 topic info /call_room -v
ros2 topic info /lab_id -v
ros2 service type /amr/web_status
ros2 service call /amr/web_status std_srvs/srv/Trigger '{}'
ros2 service list -t | grep /web/amr/
ros2 run tf2_ros tf2_echo map base_link
```
실제 움직이는 명령을 테스트하기 전 Isaac Sim 내 주변 상태를 확인. 웹 버튼으로 한 번에 하나씩 테스트. 기존 더미는 실제 AMR과 분리된 도메인에서 `python3 topic_demo.py` 및 `python3 app.py --demo --port 5003`.

## 검증 범위
Python 문법, JS 문법, 모의 ROS publisher/service 상태 및 SQLite 결과 저장 테스트. 이 환경에는 ROS2/Isaac Sim/Flask 런타임이 없어 실제 DDS 통신, 브라우저 렌더링 및 주행은 미검증. 기존 화면에 실시간 제어 버튼 3개를 추가했으므로 실제 화면 크기에서 배치 확인 필요.
