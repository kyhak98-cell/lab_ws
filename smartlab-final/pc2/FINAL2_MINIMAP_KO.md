# final2 미니맵 적용

- 기본 이미지는 final2 USDA의 형상·재질을 투영한 도식(1450×700)입니다. 실제 Isaac Sim 렌더링이 아니며 바이너리 USD 참조 로봇팔과 런타임 형상 일부는 생략됩니다.
- final2 Nav2 지도 PNG/YAML 및 정차점 YAML을 복사했습니다. 좌표계는 map, 원점 (-0.5,-0.5), 해상도 0.05m, 290×140 그대로입니다. 324개 점유 셀이 이전 지도와 다릅니다.
- 실행 중 /map의 픽셀과 좌표가 일치할 때만 탑뷰를 사용합니다. 불일치 시 안전하게 실제 /map으로 대체합니다.
- 실제 탑뷰는 PC1 패치 적용 후 `bash run-pc1.sh integrated --minimap-output "$HOME/hospital_final2_topview.png"`로 생성합니다. integrated2도 동일 옵션을 지원합니다. 초기화된 장면에서 이동 AMR과 연구원만 일시 숨긴 뒤 촬영합니다. 원본 USD는 저장/수정하지 않습니다.
- 촬영 PNG를 PC2로 복사하고 `cp ~/Downloads/hospital_final2_topview.png ~/smartlab_recognition/pc2/dashboard/static/maps/hospital_final2_topview.png`를 실행한 뒤 웹 서버를 재실행합니다. 이미지 크기는 1450×700이어야 합니다.
- 기존 tools/capture_hospital_topview.py는 이전 USD 전용 도구입니다. final2 촬영에는 사용하지 마세요.
- 웹 재시작 시 기존 검체 초기화 동작은 그대로입니다. ZIP에는 PC에 종속되는 .venv-web, 캐시, instance 런타임 DB/telemetry를 포함하지 않습니다. 기존 폴더 덮어쓰기 시 해당 파일은 삭제하지 않습니다.
