# Isaac Sim 검체 랙 객체탐지와 실시간 검수

Isaac Sim의 고정 CCTV로 랙과 빨강·파랑 검체를 탐지한다. 랙마다 3×4 슬롯 상태, 색상별 개수, 충전 상태, 월드 좌표와 Yaw, 최종 검수 판정을 ROS 2로 발행한다. 아래 검증은 2026년 11월 27일에 수행했다.

## 파일 구성

| 경로 | 용도 |
|---|---|
| `inspect_live.py` | 요청을 받은 뒤 CCTV 프레임 한 장을 검사하는 ROS 2 노드 |
| `publish_specimen_result.py` | 공통 메시지 변환과 저장된 프레임의 결과 재생 |
| `src/specimen_interfaces/` | `SpecimenResult.msg`와 ROS 2 빌드 설정 |
| `ai/specimen_detection/scripts/demo_slot_inspection.py` | 저장 영상 검수, 슬롯 판정, 결과 이미지와 JSON 생성 |
| `ai/specimen_detection/scripts/demo_inspection.py`, `estimate_rack_yaw.py` | 검수 코드에서 가져오는 픽셀–월드 좌표 변환과 랙 방향 추정 |
| `ai/specimen_detection/scripts/evaluate_slot_inspection.py` | Isaac Sim 정답과 검수 결과 비교 |
| `ai/specimen_detection/scripts/spawn_four_inspection_racks.py` | Isaac Sim Script Editor용 임시 테스트 랙 배치 도구 |

## 실행 준비

- 검증 환경은 Isaac Sim 5.1, ROS 2 Jazzy, Python 3.12이다. 추론 환경에는 PyTorch, Ultralytics, NumPy, OpenCV가 필요하다. 아래 명령은 검증 환경의 `~/.venvs/specimen_yolo`를 사용한다.
- 실시간 검수에 사용하는 `rack_best.pt`와 `tube_best.pt`는 저장소의 `ai/specimen_detection/weights/`에 포함되어 있다.
- 임시 테스트 랙 도구에는 `rack_one_12_seed42.usda`가 필요하다. 기본 경로는 `~/specimen_ai_ws/ai/specimen_detection/dataset_raw/rack_one_12_seed42.usda`이며 복제 위치가 다르면 도구의 `SOURCE`를 수정한다. Isaac Sim을 정지한 상태에서 Stage의 기존 테이블 랙 두 개를 선택하고 Script Editor에서 실행한다. 도구는 세션 레이어에 테스트 랙 네 개를 배치하고 선택한 랙을 숨긴다.
- 데이터셋, 추가 학습 가중치, USD 자산, 원본 CCTV 영상과 진단 로그는 팀 공유본에서 관리한다. 커밋 전에는 `dataset/`, `dataset_raw/`, `runs/`, `live_debug/`, `build/`, `install/`, `log/`와 추가 학습 가중치가 스테이징됐는지 확인한다.

## 실시간 검수

저장소 루트에서 인터페이스를 한 번 빌드한다.

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select specimen_interfaces
source install/local_setup.bash
```

Isaac Sim에서 병원 씬을 Play 상태로 두고 검수 노드를 실행한다.

```bash
~/.venvs/specimen_yolo/bin/python inspect_live.py \
  --ros-args -p "debug_dir:=$PWD/live_debug"
```

별도 터미널에서 ROS 2와 워크스페이스 환경을 불러온 뒤 결과를 구독한다.

```bash
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
ros2 topic echo /inspection/result specimen_interfaces/msg/SpecimenResult
```

검수 노드가 `Ready`이면 ROS 2 환경을 불러온 세 번째 터미널에서 요청한다.

```bash
ros2 topic pub --once /inspection/request std_msgs/msg/String \
  "{data: 'inspection-test-001'}"
```

| 토픽 | 타입 | 동작 |
|---|---|---|
| `/hospital/cctv/image_raw` | `sensor_msgs/msg/Image` | CCTV 영상 입력. 검증 프레임은 1280×720, `rgb8` |
| `/inspection/request` | `std_msgs/msg/String` | `data`에 검사 ID를 담아 요청 |
| `/inspection/result` | `specimen_interfaces/msg/SpecimenResult` | 검출한 랙마다 결과 한 건 발행 |
| `/inspection/status` | `std_msgs/msg/String` | 검사 ID와 진행 상태를 JSON으로 발행 |

`debug_dir`를 지정하면 요청마다 원본 영상, 오버레이, 슬롯 상세 JSON을 저장한다. 랙이 없는 프레임은 `DONE`과 `rack_count: 0`으로 알린다. 프레임을 5초 내에 받지 못하면 `ERROR`와 `CAMERA_TIMEOUT`을 발행한다.

## 검증 결과

| 확인 항목 | 결과 |
|---|---|
| 명암차 기준 조정에 사용한 테스트 30장 | 랙 51/51, 슬롯 612/612 일치 |
| 별도 촬영분 30장 | 랙 54/54, 슬롯 648/648 일치 |
| 실시간 CCTV 4랙 | 빨강 단일, 파랑 단일, 혼합, 빨강 풀 랙의 48슬롯과 최종 판정 일치 |
| 회전 및 빈 랙 | 빨강 단일 랙 Yaw 45.0°와 `OK`, 빈 랙 `EMPTY`와 빈 슬롯 12개 |
| 부분 가림 | 빨강 11개, 가려진 슬롯 `UNKNOWN` 1개, 빈 슬롯 0개. 랙 판정 `UNKNOWN` |
| 랙 없음 및 영상 중단 | 각각 `DONE`과 랙 0개, `ERROR`와 `CAMERA_TIMEOUT` |
| 이동 후 새 요청 | 빨강 단일 랙 Y=2.980273 m. 목표 Y=2.980 m 대비 약 0.27 mm 차이. Yaw 45°와 `OK` 유지 |

실시간 검증에는 학습 데이터 생성에 사용한 랙 자산과 뚜껑 색상을 적용했다. 기존 씬의 다른 뚜껑 렌더링에서는 `UNKNOWN`이 관측됐다. 최종 통합 씬의 랙 자산과 렌더링을 기준으로 다시 확인한다.

## 로봇팔 인계

`inspection_id`로 한 요청의 결과를 묶는다. `rack_id`는 그 요청 안의 랙 번호다. `slot_states`는 행 우선 순서의 12칸이며 값은 `EMPTY=0`, `RED=1`, `BLUE=2`, `UNKNOWN=3`이다.

운반 후보는 `result=OK`, `pose_valid=true`, `yaw_valid=true`를 모두 만족하는 랙이다. `color_state`의 `RED_ONLY`와 `BLUE_ONLY`로 목적지를 선택한다. `rack_pose`는 `world` 기준이고, Z=0.752 m는 테이블 기준 높이다. Yaw는 180° 주기의 장축 방향이다. 로봇 베이스 좌표 변환, 그리퍼 파지 오프셋, 접근·파지·운반은 통합 단계에서 검증한다.
