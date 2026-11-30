# 검체 검수 코드 설치와 통합 테스트

명령은 팀 저장소 체크아웃 루트 기준이다. 프로젝트 결과와 날짜별 기록은 같은 폴더의 [개발 기록](specimen_project_notion.md)에 있다.

## 구성

| 경로 | 용도 |
|---|---|
| `ai/specimen_detection/scripts/` | 학습용 랙 구성과 데이터 생성·변환, 오프라인 검수, Yaw 추정, 정답 비교 |
| `inspect_live.py`, `publish_specimen_result.py` | 실시간 검수와 ROS 2 메시지 변환·재생 |
| `src/specimen_interfaces/` | ROS 2 결과 메시지 정의 및 빌드 |
| `integration/run_hospital_inspection_transfer.py` | 90° 빨강 풀 랙의 자동 검수·운반 |
| `integration/receive_integrated_inspection.py` | 90° 통합 실행이 사용하는 ROS 2 요청·응답 프로세스 |
| `integration/inspection_diagonal_*.py` | 45° 배치, 좌표·IK 확인, 접근·하강·닫힘·들기·운반 |
| `integration/inspection_pickup_*.py` | 개별 좌표·동작 검증 도구 |
| `integration/run_hospital_90_contact_baseline.py` | 90° 접촉 기준 로그 |
| `integration/watch_inspection_demo.py` | 시연용 ROS 2 요청과 판정·포즈 표시 |

통합 스크립트는 체크아웃의 `isaacpjt/hospital/`과 `isaacpjt/specimen_lab/`을 참조한다. 기준 브랜치에 병원 씬은 `isaacpjt/hospital.zip`으로 들어 있다. 기존 씬 파일이 있는 경우 유지하고, 없다면 아래 명령으로 풀어 `isaacpjt/hospital/open_hospital_lobby.py`와 `hospital_lobby_shared_reach.usda`가 있는지 확인한다.

```bash
unzip -n isaacpjt/hospital.zip -d isaacpjt
```

90° 자동 실행과 접촉 기준 실행에는 팀의 `selective_vacuum.py`도 필요하다. 기준 브랜치와 제공 ZIP에는 이 모듈이 없어, 검증 PC와 동일한 팀 공유본을 `isaacpjt/specimen_lab/vacuum/` 아래에 확보해야 한다. 데이터 생성·테스트 랙 배치에는 별도로 준비한 원본 랙과 `rack_one_12_seed42.usda`가 필요하다. 스크립트 상단의 입력 자산 경로를 해당 자산 위치에 맞춘다.

## ROS 2 검수 준비

두 PC에서 같은 브랜치를 체크아웃하고 각자 저장소 루트에서 실행한다. 가중치 두 개는 저장소의 `ai/specimen_detection/weights/`에 있다. 두 PC의 ROS 도메인은 같은 값으로 맞춘다. 시연에서는 152를 사용했다.

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select specimen_interfaces
source install/local_setup.bash
export ROS_DOMAIN_ID=152
```

ThinkBook에서는 Python 3.12 가상환경에 CPU PyTorch 2.8.0, torchvision 0.23.0, Ultralytics 8.4.220을 설치한 검증 환경을 사용한다. 아래는 가상환경을 저장소 루트의 `.venv`에 둔 경우다.

```bash
.venv/bin/python inspect_live.py --ros-args \
  -r __node:=specimen_live_thinkbook -p device:=cpu \
  -p "debug_dir:=$PWD/live_debug"
```

## 90° 자동 통합 실행

Isaac Sim PC에서는 ThinkBook만 검수 결과를 발행하는지 확인한다.

```bash
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
ros2 topic info /inspection/result --verbose --no-daemon
"${ISAAC_SIM_ROOT:-$HOME/isaacsim}/python.sh" integration/run_hospital_inspection_transfer.py --overview
```

씬이 열린 뒤 Play를 누르면 자동 적재, 검수, 운반이 이어진다. `PASS: TargetA inspected and dispatched with all 12 tubes`와 양쪽 PC의 동일한 검사 ID를 확인한다. 접촉 비교가 필요하면 `run_hospital_90_contact_baseline.py`를 대신 실행한다. 토픽 표시용으로는 같은 ROS 환경에서 `/usr/bin/python3 integration/watch_inspection_demo.py`를 별도 터미널에서 실행한다.

## 45° 단계별 검증 실행

ThinkBook 검수 노드를 켜둔다. Isaac Sim PC에서 원본 병원 씬을 열고 Stop 상태를 유지한다.

```bash
source /opt/ros/jazzy/setup.bash
"${ISAAC_SIM_ROOT:-$HOME/isaacsim}/python.sh" isaacpjt/hospital/open_hospital_lobby.py --overview
```

Script Editor에서 랙을 준비한다. 아래 예제의 `folder`를 실제 체크아웃의 `integration/` 절대 경로로 바꾼다.

```python
from pathlib import Path
import runpy

folder = Path("/실제/체크아웃/lab_ws/integration")
runpy.run_path(str(folder / "inspection_diagonal_check.py"))["prepare_in_isaac"]()
runpy.run_path(str(folder / "inspection_diagonal_offset_retry.py"))["prepare"]()
```

Play 상태에서 결과 수신 터미널을 먼저 실행한다. 기존 JSON이 있으면 새 ID와 새 파일명을 사용하고, 이후 Script Editor 호출에 그 파일 경로를 전달한다. 운반 스크립트의 검수 결과 경로도 같은 파일로 맞춰야 한다.

```bash
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
/usr/bin/python3 integration/inspection_pickup_preview.py \
  pickup-diagonal-001 /tmp/pickup-diagonal-001.json
```

별도 터미널에서 검수를 요청한다.

```bash
source /opt/ros/jazzy/setup.bash
ros2 topic pub --once /inspection/request std_msgs/msg/String \
  "{data: 'pickup-diagonal-001'}"
```

같은 씬에서 Script Editor로 아래를 실행해 파지·짧은 들기까지 검증한다.

```python
import asyncio
from pathlib import Path
import runpy

folder = Path("/실제/체크아웃/lab_ws/integration")
retry = runpy.run_path(str(folder / "inspection_diagonal_offset_retry.py"))
asyncio.ensure_future(retry["run"]("/tmp/pickup-diagonal-001.json"))
```

`DIAGONAL_SEAT_PASS`가 나왔을 때 팔의 자세를 유지한 채 다음을 실행한다.

```python
import asyncio
from pathlib import Path
import runpy

folder = Path("/실제/체크아웃/lab_ws/integration")
transport = runpy.run_path(str(folder / "inspection_diagonal_transport.py"))
asyncio.ensure_future(transport["transport_in_isaac"]("/tmp/pickup-diagonal-001.json"))
```

`DIAGONAL_TRANSPORT_PASS`가 나와야 운반과 배치가 통과한 것이다. 로그와 접촉 JSON은 실행된 통합 스크립트 옆에 생성된다. 통과하지 않은 상태에서 다음 동작을 시작하지 않는다. 이 경로의 −10 mm 보정은 45°에서 검증됐다.

## GitHub 반영 범위

통합 코드와 실행 문서는 기존 팀 씬과 제어 파일에 의존한다. 학습 데이터, ROS 2 빌드 결과, Python 캐시, CCTV 이미지, 실행 로그 및 별도 배포·검증 ZIP은 커밋에서 제외한다.
