# 검체 사진 및 실제 Vision 수량
PC1도 새 버전의 Vision 파일을 사용해야 한다. PC2만 교체하면 기존 PC1에서는 새 사진 토픽이 발행되지 않는다.

PC2 폴더에서 최초 `bash run.sh setup` 이후 별도 터미널에 `bash run.sh receiver`, `bash run.sh monitor`, `bash run.sh web` 실행. 브라우저 http://127.0.0.1:5003 에서 검체 사진 탭 선택.

실제 연동: ROS_DOMAIN_ID=152, 같은 LAN, `/smart_lab/specimen/recognition` (std_msgs/msg/String). PC1 Vision이 확정한 12개 슬롯을 집계하며 PC2는 이미지 재분석을 하지 않는다. 새 랙의 사진과 수량을 한 트랜잭션으로 교체하며 이전 이벤트는 유지한다. PC1 Vision 시작 전에 receiver 실행 권장.

시험: `bash run.sh photo-test 1` (4/4), `bash run.sh photo-test 2` (2/5). 테스트 샘플의 수량이며 실데이터 DB와 분리해 시험한다. 기존 PC2 기본 실행은 live 모드다.

## 웹 재시작 시 검체 초기화
`bash run.sh web` (또는 `python app.py --live --port 5003`)로 웹 서버를 실행할 때마다 최신 검체 사진/수량, 검체 정보 이벤트, QR 및 스캐너 검사 기록을 SQLite에서 삭제한다. 기존 24건 더미 검체 자동 삽입은 제거했다. AMR 이벤트, 공정 상태, 미니맵/제어는 초기화하지 않는다. 브라우저 새로고침이나 receiver 재시작만으로는 초기화되지 않는다. 웹이 다시 실행된 뒤 들어오는 신규 메시지는 정상 저장한다. 저장 기록이 필요한 경우 웹을 다시 실행하기 전에 `dashboard/instance/smart-lab.sqlite3`를 백업할 것(수신기와 웹을 종료한 상태에서 복사 권장). 기존 버전으로 실행 중인 모든 웹/수신기를 종료한 뒤 덮어쓰기하고 새 웹을 먼저 실행한다.
