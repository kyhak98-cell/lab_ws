# Smart Lab AMR 개발 기록

[프로젝트와 시연 영상](../../../README.md) · [PC1 실행 가이드](../../README.md) · [주행 패키지](../../isaacpjt/hospital/v5_light_zip/lab_ws/src/lab_pkg/) · [웹 관제 개발 기록](../web-dashboard/README.md)

**구현 범위** · Isaac Sim 병원에서 Nova Carter가 분류실의 빨강 튜브 12개가 든 랙을 싣고 검사실 A로 이동한다. 검사실 장치가 튜브를 들어 올려 통로를 확보하면 AMR은 분류실로 돌아간다. 검사와 보관은 AMR 복귀와 동시에 진행할 수 있다.

이 과정에서 **주행 성공, 검체 인계, 공정 완료**는 각각 다른 시점이다. Nav2가 이동을 끝내면 검사실 카메라로 랙을 다시 확인한다. 검사실이 튜브를 보관해도 복귀 결과가 아직 오지 않았다면 통합 제어기는 기다린다.

| 단계 | 해결할 문제 | 구현 근거 |
|---|---|---|
| 1. 정차 위치 결정 | 적재대 중심을 정차선에 맞추려면 로봇 기준점은 어디로 가야 하는가? | [시뮬레이션 보정](../../isaacpjt/hospital/v5_light_zip/lab_ws/src/lab_pkg/sim/load_lobby_carter_v5_light.py) · [목표 변환](../../isaacpjt/hospital/v5_light_zip/lab_ws/src/lab_pkg/lab_pkg/send_goal.py) |
| 2. 랙 인수 | 카메라가 본 랙과 적재대가 실제로 적재 가능한 위치인가? | [적재 잠금과 인계](../../isaacpjt/hospital/integration_handoff.py) |
| 3. 복도 주행 | 순간적인 센서값과 움직이는 연구원을 어떻게 구분해 반영하는가? | [Nav2 구성](../../isaacpjt/hospital/v5_light_zip/lab_ws/src/lab_pkg/launch/nav_lobby.launch.py) · [사람 추적](../../isaacpjt/hospital/v5_light_zip/lab_ws/src/lab_pkg/lab_pkg/human_tracker.py) |
| 4. 검사실 인계와 복귀 | 주행 응답을 어느 작업에 연결하고 언제 출발지로 돌려보내는가? | [목표 수신기](../../isaacpjt/hospital/v5_light_zip/lab_ws/src/lab_pkg/lab_pkg/sign_goal_listener.py) · [검사실 A](../../isaacpjt/hospital/integration_lab_a.py) |
| 5. 검증 | 어떤 동작을 시뮬레이터 없이 확인할 수 있는가? | [주행 테스트](../../isaacpjt/hospital/v5_light_zip/lab_ws/src/lab_pkg/test/) · [웹 연동 모의 시험](../../isaacpjt/hospital/v5_light_zip/lab_ws/src/lab_pkg/tools/check_web_amr_mock.py) |

## 1. 적재대 중심과 주행 목표 맞추기

![분류실과 검사실 A·B의 AMR 정차 구역을 표시한 병원 평면도](../../pc2/dashboard/static/maps/hospital_final2_topview_preview.png)

*최종 병원 장면의 USD 형상을 투영한 [관제용 도식](../../pc2/FINAL2_MINIMAP_KO.md)이다. 왼쪽 노란 구역은 분류실, 오른쪽 위는 검사실 A, 아래는 검사실 B다. 최종 시연은 왼쪽과 오른쪽 위를 왕복한다.*

### 좌표가 달라지는 이유

정차 지점은 적재대 중심을 기준으로 잡는다. Nav2에는 로봇의 `base_link`가 도달할 좌표를 보낸다. 두 지점 사이의 거리를 무조건 지도 X축에 더하면 로봇이 반대 방향을 바라보는 검사실에서 보정 방향이 뒤집힌다.

[`base_target()`](../../isaacpjt/hospital/v5_light_zip/lab_ws/src/lab_pkg/lab_pkg/send_goal.py)은 적재대 중심에서 로봇 기준점까지의 오프셋 `(dx, dy)`를 정차 방향 θ만큼 회전시킨다. 아래는 [저장소 기준 좌표](../../isaacpjt/hospital/v5_light_zip/lab_ws/src/lab_pkg/maps/hospital_lobby_points.yaml)의 `dx = 0.234 m`, `dy = 0`을 대입한 계산 예다.

| 지점 | 적재대 중심 (m) | 정차 방향 | Nav2 목표 (m) |
|---|---|---:|---|
| 분류실 `Collection` | (3.885, 3.000) | 0° | (4.119, 3.000) |
| 검사실 `LabA` | (11.715, 4.500) | 180° | (11.481, 4.500) |

분류실에서는 X에 0.234 m를 더하고 검사실 A에서는 같은 값을 뺀다. 이 수치는 **좌표 변환 예시**다. 실제 정차 오차를 측정한 값은 별도 주행 로그가 있어야 계산할 수 있다.

### 시뮬레이션을 먼저 시작하는 이유

1. [실행 스크립트](../../isaacpjt/hospital/v5_light_zip/open_v5_light.sh)가 최종 병원 장면을 연다. 시뮬레이터가 차체와 적재대의 상대 위치를 계산하고 `v5_light_zip/calibrated_points.yaml`에 초기 자세, 정차점, 오프셋과 차체 외곽선(footprint)을 기록한다.
2. [실행 환경](../../isaacpjt/hospital/v5_light_zip/env.sh)이 `LAB_POINTS_FILE`을 이 파일로 지정한다. Nav2와 목표 수신기는 각각 읽은 보정 파일 경로와 해시를 출력한다. 두 로그가 일치하는지 확인하면 서로 다른 좌표를 참조하는 문제를 좁힐 수 있다.
3. [보정값 병합](../../isaacpjt/hospital/v5_light_zip/lab_ws/src/lab_pkg/lab_pkg/nav_safety.py)은 기본 외곽선과 유효한 지역·전역 지도용 외곽선을 함께 감싸는 직사각형을 만든다. 외곽선 누락·형식 오류에는 경고와 기본값을 사용한다. 초기 자세나 기준점 오프셋 자체가 유효하지 않으면 실행을 중단한다.

## 2. 분류실에서 랙을 싣는 조건

컨베이어에서 처음 본 랙에는 여러 색과 빈 슬롯이 섞일 수 있다. AMR이 인수하는 대상은 로봇팔이 분류를 끝낸 **빨강 전용 랙**이다. 그래서 [객체탐지의 최초 검수](../../../ai/specimen_detection/development/README.md)와 출발 직전의 검수는 서로 다른 조건을 사용한다.

[인계 제어기](../../isaacpjt/hospital/integration_handoff.py)는 차체를 잠근 상태에서 `table_full_red`로 랙을, `collection_deck`으로 적재대 중심을 차례로 요청한다. 현재 작업 ID와 일치하는 응답만 다음 단계에 사용한다.

| 확인 시점 | 최종 코드의 판정 조건 | 통과하지 못하면 |
|---|---|---|
| 랙 재검수 | 12칸 모두 `RED`. 기준 XY (2.57, 3.17) m에서 거리 25 mm 이내, 180° 대칭을 반영한 방향 편차 ±8° 이내 | 45초를 초과해도 빨강 랙이 확인되지 않거나 위치·방향이 범위를 벗어나면 실패 |
| 적재대 재검수 | 카메라와 시뮬레이터가 본 중심 간 거리 15 mm 이내, 방향 ±8° 이내 | 안정된 응답을 35초 넘게 기다리거나 위치·방향 검사를 통과하지 못하면 실패 |
| 적재 진행 | 시작 시점 대비 적재대의 3차원 변위 15 mm 이내 | 이동량을 축별로 기록하고 적재 중단 |
| 그리퍼 퇴피 | 랙 중심의 수평 편차 12 mm 이내. 3×4 슬롯마다 튜브가 있고 랙 기준 예상 위치에서 12 mm 이내 | 랙 쏠림, 튜브 누락 또는 이탈을 기록하고 적재 중단 |
| 출발 | 적재 동작 종료 후 `rack_loaded` 기록. 주행 요청 토픽에 `sign_goal_listener`가 연결됐는지 확인 | 수신기 연결 전에는 잠금을 유지하고 출발 요청을 보류 |

시간은 시뮬레이션 진행 시간 기준이며, 거리와 각도는 구현된 허용 한계다. 예를 들어 적재 중 15 mm는 성공한 주행의 평균 오차를 의미하지 않는다.

## 3. 복도 주행과 동적 장애물 처리

```mermaid
flowchart TD
    L["LiDAR 점군"] --> S["/scan"]
    S --> A["AMCL 위치 추정"]
    S --> F["/scan_clean"]
    S --> T["연구원 후보 추적"]
    F --> C["지역·전역 비용 지도"]
    T --> C
    A --> N["NavFn 경로 계획과 RPP 경로 추종"]
    C --> N
    N --> V["속도 평활화"]
    V --> M["Collision Monitor"]
    S --> M
    M --> G["목표 수신기의 속도 출력 제어"]
    G --> R["/cmd_vel"]
```

### 관측이 끊긴 구간과 새 장애물

레이저가 잠시 돌아오지 않은 구간을 빈 공간으로 처리하면 지도에서 장애물이 사라질 수 있다. 반대로 한 번만 나타나는 점을 곧바로 지도에 넣으면 경로가 불필요하게 바뀔 수 있다.

[스캔 정제 노드](../../isaacpjt/hospital/v5_light_zip/lab_ws/src/lab_pkg/lab_pkg/scan_sanitizer.py)는 [정제 함수](../../isaacpjt/hospital/v5_light_zip/lab_ws/src/lab_pkg/lab_pkg/scan_sanitizer_math.py)에서 연속 30개 이상의 무한대 값을 `NaN`으로 바꾼다. 유효한 점은 로봇 이동을 반영해 `odom` 좌표로 옮긴다. 이전 두 스캔의 점이 있을 때 가장 가까운 점까지 0.20 m를 넘는 관측은 이번 지도 갱신에서 제외한다. 좌표 변환을 얻지 못하면 경고와 함께 원본 스캔을 전달한다.

[Nav2 설정](../../isaacpjt/hospital/v5_light_zip/lab_ws/src/lab_pkg/config/nav2_params.yaml)에서 지역·전역 장애물 레이어가 `/scan_clean`을 사용한다. AMCL, 연구원 추적, 충돌 감시에는 원본 `/scan`을 공급한다. 따라서 새 관측이 지도에 반영되기 전에도 충돌 감시기가 해당 점을 볼 수 있다.

### 사람이 움직이는 방향을 비용 지도에 반영하기

- **후보 추출** · [추적 노드](../../isaacpjt/hospital/v5_light_zip/lab_ws/src/lab_pkg/lab_pkg/social_costmap.py)는 복도 범위와 정적 지형, 차체 위치를 고려해 점들을 묶는다. [기본 설정](../../isaacpjt/hospital/v5_light_zip/lab_ws/src/lab_pkg/config/social_costmap.yaml)은 탐지 거리 8 m, 군집 간격 0.20 m, 최소 3점, 최대 크기 0.85 m다.
- **이동 추정** · [추적기](../../isaacpjt/hospital/v5_light_zip/lab_ws/src/lab_pkg/lab_pkg/human_tracker.py)는 이전 관측과 후보를 연결해 위치와 속도를 갱신한다. 로봇 자체의 회전이나 위치 추정 보정으로 생긴 좌표 변화를 사람의 이동으로 잘못 해석하지 않는지 [합성 관측 시험](../../isaacpjt/hospital/v5_light_zip/lab_ws/src/lab_pkg/test/test_human_tracker.py)으로 확인한다.
- **경로 반영** · [비용 계산](../../isaacpjt/hospital/v5_light_zip/lab_ws/src/lab_pkg/lab_pkg/social_cost_math.py)은 정지한 사람 주변에는 대칭으로, 이동 중인 사람에게는 진행 방향으로 더 넓게 비용을 준다. 겹치는 비용은 큰 값을 취한다. `/social_map`은 지역 지도, `/global_social_map`은 전역 지도에 반영된다. 전역 지도에서는 분포의 폭과 속도에 따른 확장 계수에 0.90을 곱한다.

### 계획한 경로에서 실제 속도 명령까지

NavFn이 전역 경로를 만들고 Regulated Pure Pursuit(RPP)가 경로를 따라갈 속도를 계산한다. 목표 판정 설정은 위치 0.05 m, 방향 0.05 rad이다. [충돌 감시 설정](../../isaacpjt/hospital/v5_light_zip/lab_ws/src/lab_pkg/config/collision_monitor.yaml)과 [속도별 구역 계산](../../isaacpjt/hospital/v5_light_zip/lab_ws/src/lab_pkg/lab_pkg/collision_zones.py)은 차체 주변의 정지·감속 영역과 예상 충돌 시간에 따른 접근 제한을 별도로 둔다. 감속 비율은 0.5, 접근 판단 시간은 1.5초다.

기본 실행에서는 [런치 파일](../../isaacpjt/hospital/v5_light_zip/lab_ws/src/lab_pkg/launch/nav_lobby.launch.py)이 충돌 감시기 출력을 `/cmd_vel_guard_input`으로 바꾼다. [목표 수신기](../../isaacpjt/hospital/v5_light_zip/lab_ws/src/lab_pkg/lab_pkg/sign_goal_listener.py)가 이 속도를 받아 최종 `/cmd_vel`을 발행한다. 비상 정지 중이거나 분류실로 목표를 바꾸는 동안, 또는 입력이 0.5초 넘게 끊기면 속도 0을 보낸다.

## 4. 검사실 인계와 복귀

```mermaid
sequenceDiagram
    participant H as 인계 제어기
    participant L as 목표 수신기
    participant N as Nav2
    participant A as 검사실 A
    H->>L: job과 LabA 전송
    L->>N: 보정한 목표로 이동 요청
    N-->>L: 주행 성공
    L-->>H: 같은 job의 LabA arrived
    H->>H: 차체 잠금, 적재대 수평 조정, 랙 재검수
    H->>A: 랙 위치와 방향 전달
    A-->>H: 튜브 12개 인수와 통로 확보
    par 분류실 복귀
        H->>L: 같은 job과 Room 전송
        L-->>H: Room arrived
    and 모의 검사
        A-->>H: 검사 후 빈 랙에 보관
    end
    H->>H: 복귀와 검사실 작업 모두 끝나면 complete
```

**작업 식별.** [통합 노드의 토픽 정의](../../isaacpjt/hospital/integration_v2.py)에 따라 `/hospital/amr/mission_request`에 `{"job":"demo-01","stop":"LabA"}`와 같은 JSON 문자열을 보낸다. `/hospital/amr/mission_status` 응답에는 작업 ID, 목적지와 `arrived` 또는 `failed`가 담긴다. 진행 중인 같은 요청은 무시한다. 이미 다른 목표를 수행하거나 정지 상태인 경우 새 통합 요청에는 실패를 알린다.

**도착 후 재확인.** 주행 중인 작업과 목적지가 일치해야 도착 응답을 처리한다. 도착 후에는 차체를 잠그고 적재대를 수평으로 맞춘다. `lab_a_dock` 검수에서 빨강 12칸이 확인되면 랙의 월드 XY와 방향을 기록한다. 웹의 ‘검사실 도착’ 단계는 이때 발생하는 `amr_rack_pose`에 연결된다. 45초를 초과하도록 확인되지 않으면 하역을 시작하지 않는다.

**복귀 시점.** [검사실의 `run()`](../../isaacpjt/hospital/integration_lab_a.py)이 튜브 12개를 들어 올리고 `amr_path_clear`를 기록한다. 적재대와 잠금을 원상 복구한 뒤 `Room` 복귀를 요청하고 모의 검사에 들어간다. `Room` 좌표가 따로 없으면 `Collection`을 사용한다. [인계 제어기](../../isaacpjt/hospital/integration_handoff.py)의 `await_return`에서 복귀 실패가 확인되면 검사실 작업이 끝났어도 전체 작업을 실패로 기록한다.

**시연 범위.** 웹에서 `/lab_id`로 검사실 A와 B를 선택할 수 있다. 자동 인계 요청이 허용하는 목적지는 `LabA`와 `Room`이다. 따라서 검사실 B 선택 기능과 빨강 랙의 전체 공정 시연은 구분한다.

### 정지 명령과 실제 정지 확인

[`on_emergency()`와 `tick()`](../../isaacpjt/hospital/v5_light_zip/lab_ws/src/lab_pkg/lab_pkg/sign_goal_listener.py)은 정지 명령을 받으면 기존 목적지를 보관하고, 속도 0을 보낸 뒤 활성 목표 취소를 요청한다. 이후 `/chassis/odom`에서 타임스탬프가 다른 표본을 확인한다.

| 판정 | 조건과 동작 |
|---|---|
| 정지 확인 | 선속도 크기 ≤ 0.01 m/s, 각속도 절댓값 ≤ 0.02 rad/s인 관측이 연속 2회 이상이고 마지막 수신이 0.5초 이내 |
| 확인 지연 | 5초 안에 확인되지 않으면 실패를 보고하고 계속 속도를 차단 |
| 재개 | 명시적인 재개 요청 후 정지 상태, 활성 목표 종료, Nav2 서버 준비 여부를 확인. 보류 목표가 있으면 다시 요청 |
| 결과 불명 또는 재개 지연 | 주행 결과를 확정할 수 없으면 `FAULT`로 전환. 재개 대기 15초가 지나면 재개 실패 처리 |

웹에서 요청 발행과 처리 결과를 구분하는 방법은 [관제 기록](../web-dashboard/README.md)에 정리했다.

## 5. 검증 결과와 재현 방법

[최종 통합본 커밋](https://github.com/kyhak98-cell/lab_ws/commit/205944d8f5d2d43d1ec0de2a5a1a616560c1a9f6)의 테스트를 로컬 복사본에서 실행했다. 아래 수치는 Python 테스트 사례 수다. 실제 경로의 주행 성공률·정차 오차·충돌 횟수는 측정하지 않았다.

| 시험 범위 | 한 차례 실행 결과 | 확인 내용 |
|---|---:|---|
| [스캔 정제](../../isaacpjt/hospital/v5_light_zip/lab_ws/src/lab_pkg/test/test_scan_sanitizer.py) · [충돌 영역](../../isaacpjt/hospital/v5_light_zip/lab_ws/src/lab_pkg/test/test_collision_zones.py) · [보정 병합](../../isaacpjt/hospital/v5_light_zip/lab_ws/src/lab_pkg/test/test_nav_safety.py) | 8 통과 | 단발 관측, 결측 구간, 이동 보상, 방향별 영역, 비정상 외곽선 |
| [추적기](../../isaacpjt/hospital/v5_light_zip/lab_ws/src/lab_pkg/test/test_human_tracker.py) · [비용 지도](../../isaacpjt/hospital/v5_light_zip/lab_ws/src/lab_pkg/test/test_social_costmap.py) | 26 통과 | 회전·정지·재출발, 짧은 가림, 지도 보정, 비용 중첩과 소멸 |
| [차체 외곽 계산](../../isaacpjt/hospital/v5_light_zip/lab_ws/src/lab_pkg/test/test_footprint_geometry_v3.py) | 5 통과 · 1 건너뜀 | 회전한 형상과 넓은 차체. 이전 주차 형상 코드를 전제로 한 항목은 최종 로더에서 건너뜀 |
| [연구원 우선순위](../../isaacpjt/hospital/v5_light_zip/lab_ws/src/lab_pkg/test/test_researcher_priority.py) · [무작위 이동](../../isaacpjt/hospital/v5_light_zip/lab_ws/src/lab_pkg/test/test_researcher_random.py) · [동선](../../isaacpjt/hospital/v5_light_zip/lab_ws/src/lab_pkg/test/test_researcher_routes.py) | 50 통과 · 7 실패 | 기본 난수 시드, 방향 전환·대기 동작, 시험용 장면 경로를 아래에 구분 |
| [PC1 웹 명령 모의 시험](../../isaacpjt/hospital/v5_light_zip/lab_ws/src/lab_pkg/tools/check_web_amr_mock.py) | 실행 전 중단 | 모의 `std_msgs.msg`에 `String`이 없어 목표 수신기를 불러오는 단계에서 중단. 위 집계에서 제외 |

**실패한 항목을 다시 볼 때**

- 무작위 이동 5건 중 2건은 설정의 `seed` 키와 기본값 42를 기대한다. [최종 설정](../../isaacpjt/hospital/v5_light_zip/lab_ws/src/lab_pkg/sim/researcher_random.json)에는 이 키가 없고 [이동 코드](../../isaacpjt/hospital/v5_light_zip/lab_ws/src/lab_pkg/sim/researcher_random.py)는 별도 지정이 없으면 실행마다 시드를 뽑는다. 나머지 3건은 방향 선택이나 마주치지 않는 상황에서의 위치 유지 기대값과 달랐다. 재현할 때는 실행 시드와 이동 조건을 함께 남기는 것이 좋다.
- 동선 2건은 `lab_pkg/assets/hospital_lobby_shared_reach.usda`를 읽는 단계에서 중단됐다. [통합 실행 장면](../../isaacpjt/hospital/final_scene/hospital_lobby_shared_reach.usda)은 다른 경로에 있다. 이 두 항목으로 최종 장면의 동선 일치 여부를 판정할 수 없다.

<details>
<summary>로컬 테스트 명령과 통합 실행 점검 순서</summary>

저장소 루트에서 Python 3, pytest, NumPy, SciPy, Pillow, PyYAML을 사용할 수 있는 환경으로 실행한다. 마지막 모의 시험은 별도 명령이다.

```bash
cd smartlab-final/isaacpjt/hospital/v5_light_zip/lab_ws/src/lab_pkg
python3 -m pytest -q -rs test/test_{collision_zones,footprint_geometry_v3,human_tracker,nav_safety,scan_sanitizer,social_costmap,researcher_priority,researcher_random,researcher_routes}.py
python3 tools/check_web_amr_mock.py
```

통합 실행은 [PC1 안내](../../README.md)를 따른다. `integrated`가 준비된 뒤 `nav`, `listener`, `vision`, `monitor`를 각각 실행한다. 출발 전에 멈추면 `red_rack_ready → deck_center_ready → rack_loaded`와 목표 수신기 연결을 확인한다. 도착 후 멈추면 `arrived → deck_leveled → amr_rack_pose` 순서로 마지막 기록을 찾는다. 보관 뒤에도 완료되지 않으면 같은 작업의 `amr_returned` 또는 `amr_return_failed`를 확인한다.

</details>
