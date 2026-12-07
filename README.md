# Hospital Specimen Transport Project

## Smart Lab 최종 통합본

- [PC1 실행 가이드](smartlab-final/README.md) · Isaac Sim 병원 씬, 로봇팔 제어, AMR/Nav2, 객체탐지
- [PC2 실행 가이드](smartlab-final/pc2/README.md) · ROS 2 수신과 웹 관제
- [시스템 구성도](smartlab-final/docs/architecture/system_overview.png) · [공정 흐름도](smartlab-final/docs/architecture/functional_flowchart.png)

두 PC를 같은 LAN에 연결하고 ROS 2 도메인 152를 사용합니다. 설치 조건과 실행 순서는 각 가이드에 있습니다.

M0609 검체 접수·검수 시뮬레이션과 Nova Carter ROS 2 작업공간입니다. Ubuntu 24.04, ROS 2 Jazzy, NVIDIA Isaac Sim 5.1을 기준으로 합니다.

| 경로 | 내용 |
|---|---|
| `isaacpjt/specimen_lab/` | 실험실 USD, 바닥 랙 운반, 책상 끝 테스트, 두 팔 인계 및 AMR 적재 |
| `isaacpjt/M0609/` | L8·L9 실습, R1 클록, ROS 2 색상 분류, RG2 랙 운반 실습과 자산 |
| `src/` | `m0609`, `nav_to_goal`, `carter_navigation` ROS 2 패키지와 창고 지도 |
| `docs/design/` | 실험실 탑뷰, 접수실 평면도, 높이별 랙 인양 비교표 |

## Isaac Sim

아래 명령은 저장소 루트에서 실행합니다. 다른 위치에 Isaac Sim을 설치했다면 `ISAAC_SIM_ROOT`를 해당 폴더로 설정하세요.

```bash
export ISAAC_SIM_ROOT="${ISAAC_SIM_ROOT:-$HOME/isaacsim}"

# 실험실 USD를 탑뷰로 열기
"$ISAAC_SIM_ROOT/python.sh" isaacpjt/specimen_lab/open_specimen_lab.py

# 두 팔로 검체 랙 인계 후 AMR 선반에 적재
"$ISAAC_SIM_ROOT/python.sh" isaacpjt/specimen_lab/run_specimen_handoff.py

# 바닥 랙 들어서 옆으로 옮기기
"$ISAAC_SIM_ROOT/python.sh" isaacpjt/specimen_lab/m0609_2fg14_l_tip.py

# 2번 팔이 검수 책상 끝에서 반대쪽으로 랙 이동
"$ISAAC_SIM_ROOT/python.sh" isaacpjt/specimen_lab/test_specimen_table_ends.py --arm 2
```

동작 스크립트에 `--headless`를 붙이면 화면 없이 실행합니다. 두 팔 인계, 책상 끝 테스트, 바닥 랙 운반은 Pause → Play로 재개하고 Stop → Play로 처음부터 시작합니다. 실험실의 AMR은 적재 시험용 정적 모델입니다.

RG2의 `isaacpjt/M0609/specimen_transfer/specimen_pick_place.py`는 티칭 자세 JSON을 별도로 사용합니다. 보유한 자세 파일을 `--poses 경로`로 넘기세요.

## ROS 2 Jazzy

```bash
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

Isaac Sim과 ROS 2 터미널은 같은 `ROS_DOMAIN_ID`를 사용합니다. 필요에 따라 팀에서 쓰는 DDS 프로필을 각 PC에서 지정하세요. 색상 분류 스크립트는 Isaac Sim ROS 2 Bridge를 사용하는 Isaac Sim 터미널에서 실행하세요.

```bash
# 창고 지도 기반 Nova Carter Nav2와 RViz2
ros2 launch carter_navigation carter_navigation.launch.py

# 기존 경유지에서 사진과 도착 시각 저장
ros2 run nav_to_goal nav_through_pose
```

사진은 노드를 실행한 디렉터리의 `patrol_photos/` 아래에 저장합니다. 다른 저장 위치는 `--ros-args -p photo_dir:=경로`로 지정합니다. 창고 지도는 기존 Nova Carter 예제용이고, 검체 실험실 USD에는 Nav2 지도와 주행용 AMR이 연결되어 있지 않습니다.

## GitHub 공유

이 저장소에는 공유 당시 PC의 `build/`, `install/`, `log/` 파일도 포함되어 있습니다. 설치 파일과 심볼릭 링크에 원본 PC의 절대 경로가 들어 있으므로 다른 PC에서는 빌드를 새로 수행하세요.
