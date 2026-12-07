# AMR 통합 인계

## 포함 파일
- map/assets의 hospital_lobby_shared_reach.usda는 최종 회색 상판 맵이다. 상대 경로로 참조하는 로봇 USD를 같은 폴더에 둔다.
- map의 실행 파일로 회색 맵과 CCTV 4개를 실행한다. nav2_reference는 기존 2D 맵 참고본이다.
- inspection_ws에는 카메라 검수 노드, 전방향 모델 2개, ROS 2 인터페이스가 있다. 로봇팔 파지는 로봇팔팀 코드를 사용한다.

## 맵 실행
Isaac Sim PC에서 압축을 푼 AMR_통합 디렉터리에서 실행한다.

```bash
export ROS_DOMAIN_ID=152 ROS_DISTRO=jazzy RMW_IMPLEMENTATION=rmw_fastrtps_cpp
~/isaacsim/python.sh map/open_hospital_work_cctv.py --overview
```

Play 후 /hospital/cctv/{conveyor_pickup,collection_table,upper_amr_dock,lab_a_table}/image_raw가 발행된다.

## 검수 노드
ROS Jazzy와 호환되는 기존 검수 Python 환경에서 Ultralytics, PyTorch, OpenCV, NumPy를 사용한다. 팀 워크스페이스에 통합하는 경우 src/specimen_interfaces를 해당 워크스페이스에서 빌드한다.

```bash
cd inspection_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select specimen_interfaces
source install/local_setup.bash
export ROS_DOMAIN_ID=152 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
python inspect_live.py --ros-args -p device:=cpu
```

inspect_live.py는 동봉한 rack_all_angles.pt와 tube_all_angles.pt를 기본으로 읽는다. 위 실행의 기본 카메라 토픽은 기존 CollectionCCTV의 /hospital/cctv/image_raw다. 회색 맵 CCTV에 연결할 때 -p camera_topic:=<토픽>으로 지정한다. 현재 픽셀→월드 변환은 기존 CollectionCCTV 기준이므로, 회색 맵에서 XY·Yaw를 통합 제어에 쓰기 전에 대상 카메라별 투영과 좌표를 검증해야 한다.

- /inspection/request (std_msgs/msg/String): 검사 요청 ID
- /inspection/status (std_msgs/msg/String): 요청 ID, 상태, 완료 시 랙 수를 담은 JSON
- /inspection/result (specimen_interfaces/msg/SpecimenResult): 랙별 검수 판정, 슬롯, 월드 pose, 180° 주기 Yaw, 유효 플래그

제어에 연결할 때 요청 ID가 일치하고 pose_valid 및 yaw_valid가 참인지 확인한다.
