# 최종 대리석 타일 연구실 탑뷰 미니맵

대상: smart_lab_dashboard_amr_link 또는 이전 smart_lab_topview_patch가 적용된 웹 프로젝트. app.py, live_controls.py, ros_monitor.py, DB, AMR 워크스페이스는 변경하지 않는다. 기존 웹 서버 종료 후 app.py가 있는 폴더에서 ZIP을 풀어 덮어쓴다.

사용자가 제공한 최종 대리석 타일 USDA와 floor_marble_gray.png를 tools/capture_assets_v5에 복사했다. 기존 참조 로봇팔 USD는 유지했다. 따라서 별도 경로 검색 없이 실제 Isaac Sim 5.1에서 촬영할 수 있다. 기존 Isaac Sim을 종료하고 웹 폴더에서 다음 실행:

    ~/isaacsim/python.sh tools/capture_hospital_topview.py

또는 기존 isaac_python 별칭 사용:

    isaac_python tools/capture_hospital_topview.py

원본 카메라 /Presentation/Top을 세션 레이어에서만 조정한다. X -0.5~14m, Y -0.5~6.5m, 1450x700으로 렌더링한다. 원본 USD는 저장하거나 수정하지 않는다. 연구원은 정적 지도에서 숨긴다. 런타임으로 추가하는 AMR과 물체는 이 정적 USD 촬영에 포함되지 않는다. 실제 AMR은 TF 아이콘으로 표시한다.

성공 시 static/maps/hospital_marble_tiles_topview.png 생성. 웹 서버 재시작 및 Ctrl+F5. 촬영 전에는 hospital_marble_tiles_preview.png (기존 USD 투영 도식에 새 재질과 원본 대리석 텍스처를 좌표 정렬하여 반영한 이미지, 실제 렌더 아님)를 사용한다. 이전 버전의 hospital_topview.png는 무시된다. 파일명 규칙으로 구버전 이미지 혼용을 막고, 캡처할 원본 USD 해시도 확인한다. 새 지도 PNG/YAML/기본 좌표는 기존 버전과 바이트 단위로 동일하다. 실시간 /map의 메타데이터 및 픽셀 값이 다른 경우 흑백 /map으로 복귀한다.

실제 모드: 기존 ros_monitor.py, qr_receiver.py 실행 후 python3 app.py --live --port 5003. 더미 모드: 기존 topic_demo.py 실행 후 python3 app.py --demo --port 5003. 실제 ROS 설정은 AMR과 일치해야 한다.

검증: 원본 지도 해시, 이미지 규격, 좌표 변환 및 배경 선택/불일치 복귀, Python 구문. 현재 제작 환경에는 Isaac Sim/RTX GPU가 없어 실제 캡처는 미검증이며 렌더링된 PNG는 포함하지 않는다. 참조 에셋이나 Isaac Sim 설치 경로 오류 발생 시 실행 로그 확인 필요.
