# Smart Lab — 연구소 탑뷰 미니맵

최신 AMR 연동 웹 프로젝트에 덮어쓰는 패치. SQLite, Nav2, 긴급정지/재개, 랙 분류, 공정/이벤트 코드는 수정하지 않는다.

- `hospital_topview_preview.png`: 업로드한 USDA의 직접 작성된 기본 형상과 재질을 투영한 도식. 외부 USD 참조 로봇팔과 런타임 물체 등은 완전하게 재현하지 않으며 Isaac Sim 스크린샷이 아니다.
- `hospital_topview.png`: 아래 스크립트가 실제 Isaac Sim 렌더러에서 생성하는 이미지. 이 파일이 존재하고 규격이 맞으면 도식보다 우선 사용한다.
- 원본 `hospital_lobby.png`와 YAML은 유지. Nav2 지도는 290x140, 0.05m/pixel, origin (-0.5,-0.5,0). 고해상도 배경은 1450x700이지만 SVG 좌표는 290x140으로 유지한다. x 범위 -0.5~14m, y 범위 -0.5~6.5m. 실제 `/map`의 메타데이터 및 픽셀 값이 원본과 다르면 실시간 흑백 지도 표시로 복귀한다.
- 동적 연구원은 정적 배경에서 제외한다. AMR 실시간 위치 및 경로는 기존 TF 및 /plan에 따르며, 배경 이미지를 바꿔도 변경하지 않는다.

## 적용

웹 프로젝트의 app.py가 있는 디렉터리에서 패치 ZIP을 해제한다. 기존 DB는 덮어쓰지 않는다.

## 실제 Isaac Sim 촬영

Isaac Sim을 종료한 상태에서(별도 렌더러 사용으로 GPU 메모리 절약), 웹 프로젝트 폴더에서:

```bash
# AMR 워크스페이스 실제 경로 확인
find ~/Downloads ~/Documents ~/lab_ws -name hospital_lobby_shared_reach.usda 2>/dev/null
# 아래 경로를 실제 find 결과로 교체
~/isaacsim/python.sh tools/capture_hospital_topview.py \
  --stage /실제/AMR/워크스페이스/src/lab_pkg/assets/hospital_lobby_shared_reach.usda
```

원본 USD와 참조 USD를 같은 assets 폴더에 유지한다. 스크립트는 원본 카메라 `/Presentation/Top`을 세션에서만 수정하며 원본 파일을 저장하지 않는다. 실제 캡처가 끝나면 웹 서버를 재시작하고 브라우저 Ctrl+F5. 실제 AMR 모드는 기존대로 ros_monitor.py, qr_receiver.py, app.py --live --port 5003 실행. 더미 모드는 기존대로 topic_demo.py, app.py --demo --port 5003 실행. 모든 실제 ROS 터미널의 도메인 및 미들웨어 설정은 기존 AMR과 일치해야 한다.

캡처 API는 Isaac Sim 5.1 Replicator 문서에 기반하며, 이 작업 환경에는 Isaac Sim/GPU 런타임이 없어서 실제 RTX 캡처는 검증하지 못했다.
