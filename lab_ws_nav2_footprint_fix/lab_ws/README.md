# Hospital Specimen Transport Project

## Project Environment
- Ubuntu 24.04
- ROS2 Jazzy
- NVIDIA Isaac Sim

## Build

source /opt/ros/jazzy/setup.bash
colcon build --base-paths src --symlink-install --packages-select lab_pkg
source install/setup.bash

## Hospital navigation

The scene, occupancy map and navigation points use the same meter-based world frame.
See `아이작 시뮬명령어` for the Isaac Sim, Nav2, RViz and goal commands.

When the hospital geometry or stop markers change, run
`isaac_python ~/Documents/Codex/lab_ws/lab_ws_nav2_footprint_fix/lab_ws/src/lab_pkg/sim/make_lobby_map.py` and rebuild `lab_pkg`.
The generator updates `hospital_lobby.png`, `hospital_lobby.yaml` and
`hospital_lobby_points.yaml` together. The last file supplies both AMCL's
Collection initial pose and the `send_goal` station coordinates.

## 새 병원 환경 실행 (Isaac Sim 5.1 / ROS2 Jazzy)

Isaac 실행기와 지도 생성기는 AMR 팀 ZIP에 동봉된 src/lab_pkg/assets/hospital_lobby_shared_reach.usda를 기본으로 사용합니다. 동봉된 Nav2 지도와 정차 마커는 이 병원 USD와 같은 좌표계를 사용합니다. CCTV는 기본 활성화입니다. 이 Nav2 패키지는 이 디렉터리에서 별도로 빌드합니다.

```bash
cd ~/Documents/Codex/lab_ws/lab_ws_nav2_footprint_fix/lab_ws
isaac_python src/lab_pkg/sim/make_lobby_map.py
source /opt/ros/jazzy/setup.bash
colcon build --base-paths src --symlink-install --packages-select lab_pkg
source install/setup.bash
```
지도는 동봉되어 있지만 Isaac Python의 USD 합성 결과로 다시 생성하는 것을 권장합니다.
모든 터미널에서 다음 값을 사용하세요. 더 오래된 맵의 보정값과 섞이지 않도록 이 환경의 보정 파일을 별도로 사용합니다.

```bash
export ROS_DOMAIN_ID=152 ROS_DISTRO=jazzy RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export LAB_POINTS_FILE="$HOME/.ros/lab_pkg/hospital_current_152_points.yaml"
```

Isaac Sim 터미널에서 먼저 `isaac_ros`를 실행하세요. Nova Carter USD는 기본적으로 NVIDIA 에셋 경로에서 로드하며, 로컬 파일이 있다면 `--robot-usd /절대경로/Nova_Carter_ROS.usd`로 지정할 수 있습니다.

터미널 1: `isaac_python ~/Documents/Codex/lab_ws/lab_ws_nav2_footprint_fix/lab_ws/src/lab_pkg/sim/load_lobby_carter.py --overview --play`

터미널 2: `source /opt/ros/jazzy/setup.bash; source ~/Documents/Codex/lab_ws/lab_ws_nav2_footprint_fix/lab_ws/install/setup.bash; ros2 launch lab_pkg nav_lobby.launch.py`

터미널 3: `source /opt/ros/jazzy/setup.bash; source ~/Documents/Codex/lab_ws/lab_ws_nav2_footprint_fix/lab_ws/install/setup.bash; ros2 run lab_pkg sign_goal_listener --ros-args -p use_sim_time:=true`

터미널 4: `ros2 topic pub --once /lab_id std_msgs/msg/Int32 '{data: 1}'` (LabA), 2 (LabB).
복귀: `ros2 topic pub --once /call_room std_msgs/msg/Bool '{data: true}'`.
CCTV: `ros2 run rqt_image_view rqt_image_view`에서 `/hospital/cctv/image_raw` 선택.
검체 랙도 스폰하려면 터미널 1 명령에 `--rack` 추가.
AMR 없이 제공된 병원/CCTV 코드만 실행: `isaac_python ~/Documents/Codex/lab_ws/lab_ws_nav2_footprint_fix/lab_ws/src/lab_pkg/sim/open_hospital_only.py --overview --play`.
`isaac_python` 별칭이 없다면 Isaac Sim 설치 폴더의 `python.sh`를 사용하세요.

지도는 USDA의 정적 collider bounds를 기반으로 생성했으며 AMCL 및 정차 방향은 각 출입문 중심을 향하도록 설정했습니다. 실제 Isaac Sim/ROS2 주행은 이 환경에서 테스트하지 못했습니다.


AMR parking: solid yellow 1.15 m square, centered AMR text, non-colliding geometry. Collection (2.74, 3.35), LabA (9.28, 4.78), LabB (9.28, 1.18), headings face doorway centers (Collection -12.011 deg, LabA 170.145 deg, LabB 163.770 deg; exact values in YAML). Spawn matches Collection. Occupancy map unchanged; no obstacle moved.

Navigation heading is stored in hospital:headingDeg on stop markers; floor labels retain their original visual orientation. Spawn rotation and AMCL initial pose match Collection.

## AMR 중심 보정 및 450 mm 적재대

- 기존 3개 마킹 및 출입문 방향 유지. 적재판 450 x 350 mm, 높이 750 mm. 고무판 448 x 348 mm, 가이드 연장. 기존 발/기둥 장착 위치 유지. 질량 추정 4.323 kg (기존 4 kg을 재료 체적비로 보정), 기존 관성 유지(회전 흔들림 방지 설정). 실제 안정성 검증 필요.
- Isaac Sim을 먼저 실행하고 `[parking] after reset` 및 `[calibration]` 로그 확인 후 Nav2와 goal listener를 실행. 초기화에서 차량 충돌 외곽 중심과 마킹을 일치시키고, 실제 모델에서 base_link 또는 구동축 위치를 측정하여 XY 오프셋 및 보수적 footprint를 `~/.ros/lab_pkg/calibrated_points.yaml`에 저장. 두 ROS 실행 명령은 동일 파일을 기본 사용. 여러 PC라면 보정 파일을 복사하고 `LAB_POINTS_FILE` 환경변수로 동일한 파일을 지정.
- 구동축 대체 측정 시 실제 ROS TF base_link 일치 여부 확인 필요. 정차 오차는 Nav2 허용오차 및 위치추정 오차에 의존. 지도 재생성은 런타임 보정값을 덮어쓰지 않음.
- 기존 병원 환경과 지도는 변경하지 않음. 실제 Isaac Sim 5.1/ROS2 런타임 검증은 수행하지 못함.


### Parking centre fix
Visible vehicle geometry defines parking centre; visible chassis geometry defines deck mount separately. After physics reset the actual rigid chassis pose is measured and the entire articulation is translated to the stop. Runtime validation and Nav2 calibration use the physical centre. Run Isaac before Nav2. Check `[parking] final physical chassis centre` in the console. Isaac runtime not tested in the packaging environment.

## Footprint / Nav2 startup fix

Isaac startup filters non-vehicle-scale collision bounds and validates the resulting footprint before saving. Nav2 independently validates both costmap footprints, merges only the calibrated initial pose and validated footprint into the full Nav2 configuration, and uses a nominal envelope if the saved footprint is missing or invalid. No manual deletion or editing of calibrated_points.yaml is necessary. The nominal envelope is a conservative union of the previous 722 x 500 mm configuration and the same nominal chassis translated to the measured base offset; it is not a new physical measurement. Collision checking stays enabled.

Run Isaac first, wait for `[OK] Running.`, then launch Nav2. Check `[footprint] effective:` and both costmap parameters before sending a goal. The 450 mm deck, parking alignment, stop positions and physics initialization are unchanged. Static Python/YAML tests only; verify live navigation on Isaac Sim / ROS Jazzy.
