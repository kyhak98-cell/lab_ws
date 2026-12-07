# V5 탑뷰 + 실제 AMR 위치 연동
기존 smart_lab_dashboard_amr_link 기반 웹 프로젝트에 적용. 이전 V5 탑뷰 패치가 없어도 포함된 파일로 적용할 수 있다. app.py, live_controls.py, DB, AMR 워크스페이스는 변경하지 않는다. 실제 촬영 PNG가 이미 있으면 덮어쓰지 않는다.

1. 웹 서버와 기존 ros_monitor.py 종료. app.py가 있는 폴더에서 ZIP 풀기.
2. 실제 촬영 이미지가 없다면 (Isaac Sim 종료 상태에서) `~/isaacsim/python.sh tools/capture_hospital_topview.py` 실행. 촬영 후 `static/maps/hospital_marble_tiles_topview.png` 생성 확인. 촬영 전에는 USD 도식을 사용한다.
3. 최종 V5 Isaac Sim + Nav2 실행. AMR과 웹 터미널의 ROS_DOMAIN_ID, RMW_IMPLEMENTATION 일치 확인. 기존 sign_goal_listener를 중복 실행하지 않는다.
4. 웹 폴더에서 터미널별 실행 (각각 ROS 환경 source):
   - `python3 ros_monitor.py` (map -> base_link TF, /map, /plan)
   - `python3 qr_receiver.py` (필요 시)
   - `python3 app.py --live --port 5003`
5. http://127.0.0.1:5003, Ctrl+F5.

TF를 0.1초마다 읽고 웹은 응답 후 0.25초마다 갱신. 현재 위치와 방향은 실제 TF 값이며, 로봇 정차 중에도 표시. 유효 위치 수신 전에는 임의 위치를 표시하지 않는다. 연결 지연 시 최대 30초간 회색 마지막 수신 위치(실시간 아님) 표시. 경로는 유효한 /plan을 수신하면 표시하며, 원래의 4초 만료 및 목표 근접 삭제 조건 유지. 지도 내용 또는 좌표 불일치 시 흑백 실시간 /map으로 복귀한다. 기존 ROS 제어 및 검체 선택 기능 유지.

확인: `ros2 run tf2_ros tf2_echo map base_link`, `ros2 topic echo /plan --once` (목표 발행 후), `ros2 topic info /map -v`. 웹 API: `curl -s http://127.0.0.1:5003/api/state`.
검증: Python/JS 구문, V5 지도 픽셀/좌표 일치, 테스트 telemetry 기반 움직임·회전·연결 지연·지도 불일치 테스트. 실제 ROS2/Isaac Sim/브라우저 실행은 이 환경에서 미검증.
