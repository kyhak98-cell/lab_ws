# Smart Lab 웹 관제 개발 기록

[프로젝트와 시연 영상](../../../README.md) · [PC2 실행 가이드](../../pc2/README.md) · [관제 소스](../../pc2/dashboard/) · [AMR 개발 기록](../amr/README.md)

**구현 범위** · PC1이 보낸 검체 사진과 수량, AMR의 위치·계획 경로, 검사실의 모의 검사 결과를 PC2의 Flask 대시보드에서 확인한다. 운영자는 웹에서 주행 명령을 요청하고 AMR이 돌려준 처리 상태를 확인할 수 있다.

> **시연 전 확인** · [웹 서버 시작 코드](../../pc2/dashboard/app.py)는 실행 시 [세션 초기화](../../pc2/dashboard/integration_store.py)를 호출한다. 이전 검체 사진, 검사 이력과 이벤트가 지워진다. 보관할 DB가 있으면 먼저 백업한다. 수신기·모니터·웹 서버를 모두 띄운 다음 PC1의 검수를 시작한다. 브라우저 새로고침으로는 이 초기화가 실행되지 않는다.

| 화면에서 확인할 내용 | 데이터 출처 | 확인할 구현 |
|---|---|---|
| 사진과 빨강·파랑 수량 | 컨베이어가 멈춘 시점의 확정 검수 한 건 | [PC1 인코더](../../isaacpjt/hospital/recognition_snapshot.py) · [PC2 사진 검증](../../pc2/dashboard/specimen_photo.py) |
| 공정 단계와 검사 이력 | 인계 제어기의 공정 이벤트, 스캐너에서 읽은 라벨과 모의 결과 | [수신기](../../pc2/dashboard/qr_receiver.py) · [SQLite 저장](../../pc2/dashboard/integration_store.py) |
| 지도 위 로봇과 경로 | ROS 2의 지도, 좌표 변환(TF), Nav2 계획 경로 | [상태 수집](../../pc2/dashboard/ros_monitor.py) · [좌표 변환과 배경 선택](../../pc2/dashboard/map_data.py) |
| 정지·재개·호출 결과 | 주행 명령 토픽, AMR 상태 조회와 처리 결과 서비스 | [웹 명령 처리](../../pc2/dashboard/live_controls.py) · [PC1 수신기](../../isaacpjt/hospital/v5_light_zip/lab_ws/src/lab_pkg/lab_pkg/sign_goal_listener.py) |

## 1. 두 PC 사이에서 데이터가 흐르는 경로

```mermaid
flowchart TD
    subgraph PC1["PC1 · 병원 시뮬레이션"]
        V["검체 검수"]
        H["인계와 모의 검사"]
        N["Nav2와 목표 수신기"]
    end
    subgraph PC2["PC2 · 웹 관제"]
        Q["receiver"]
        M["monitor"]
        D[("SQLite")]
        F["amr-telemetry.json"]
        W["Flask와 ROS 2 제어 노드"]
        B["브라우저"]
    end
    V -->|검체 사진과 슬롯| Q
    H -->|공정과 검사 기록| Q
    Q --> D
    N -->|지도와 TF 및 경로| M
    M --> F
    D --> W
    F --> W
    W <-->|명령과 처리 결과| N
    W <-->|HTTP| B
```

[`run.sh`](../../pc2/run.sh)는 세 프로세스를 각각 시작한다. `receiver`는 검체와 공정 이벤트를 SQLite에 저장한다. `monitor`는 자주 바뀌는 지도·위치·경로를 파일 한 개에 갱신한다. 임시 파일에 먼저 쓴 뒤 교체하므로 웹 서버가 작성 중인 JSON을 읽을 가능성을 줄인다. `web`은 두 데이터를 읽고 별도의 ROS 2 노드로 AMR과 통신한다.

[브라우저 코드](../../pc2/dashboard/templates/index.html)는 `/api/state` 요청이 끝나면 250 ms 뒤에 다음 요청을 보낸다. 한 응답에서 현재 공정, AMR, 두 종류의 이벤트와 검사 이력을 읽는다. 사진은 용량이 커서 `/api/specimen/photo`로 따로 가져온다.

## 2. 사진과 검체 수량을 한 번에 갱신하기

이전 랙의 사진에 새 랙의 수량이 붙으면 운영자가 다른 작업을 보고도 알아차리기 어렵다. 최종 통합본은 촬영한 한 프레임과 그 프레임에서 확정한 슬롯 판정을 `/smart_lab/specimen/recognition` 한 메시지에 담는다.

1. **PC1에서 확정** · [`encode_snapshot()`](../../isaacpjt/hospital/recognition_snapshot.py)이 `RED`, `BLUE`, `EMPTY`로 판정된 12칸에서 수량을 센다. 미리보기 복사본에 수량을 표시하고 JPEG 품질 85로 압축한다. 작업 `id`, `phase=stopped`, 슬롯 목록, 색상별 수량, Base64 이미지를 JSON으로 묶는다.
2. **PC2에서 대조** · [`save_recognition()`](../../pc2/dashboard/specimen_photo.py)이 정지 단계인지 확인하고 12개 상태를 다시 세어서 수신한 수량과 비교한다. 이미지는 8 MiB 이하, 1,200만 픽셀 이하의 단일 JPEG 또는 PNG인지 확인하고 실제 디코딩까지 수행한다.
3. **이전 결과 보호** · 검증이 끝나면 하나의 SQLite 트랜잭션 안에서 `vision-photo-<id>` 이벤트와 최신 사진·수량을 저장한다. 같은 ID를 다시 받으면 저장을 건너뛴다. 수량 불일치나 손상된 이미지가 들어와도 직전 정상 결과가 남는다.
4. **브라우저 표시** · [사진 API](../../pc2/dashboard/app.py)는 이미지와 함께 `X-Photo-Red-Count`, `X-Photo-Blue-Count`, `X-Photo-Received-At`을 반환한다. 브라우저가 보낸 ETag와 버전이 같으면 `304`로 응답해 이미지 전송을 생략한다. 세션에 저장된 사진이 없으면 `404`로 수신 대기를 알린다.

**재현한 예시** · [PC1–PC2 왕복 시험](../../pc2/dashboard/tests/check_recognition.py)에 있는 1,280×720 합성 프레임과 빨강 6개·파랑 4개·빈칸 2개를 입력했다. Flask 테스트 클라이언트에서 사진 응답 `200`, 수량 헤더 `6`과 `4`, 전송한 JPEG와 동일한 응답 바이트를 확인했다. 이 시험은 검출 이후의 전달 과정만 검사한다. [객체탐지 정확도 평가](../../../ai/specimen_detection/development/README.md)는 별도로 진행했다.

## 3. 검사실의 라벨과 모의 결과 연결

### 검사 완료와 개별 기록 생성의 차이

[검사실 A 제어 코드](../../isaacpjt/hospital/integration_lab_a.py)는 튜브를 검사대에 놓은 뒤 각 튜브의 장면 경로와 검사대 슬롯을 대응시킨다. 시연에서는 `1-3`, `2-2`, `3-4` 슬롯을 양성, 나머지를 음성으로 정한다. **결과는 시뮬레이션에 지정한 값**이다.

그다음 스캐너의 12개 위치를 순회하며 [라벨 판독 코드](../../isaacpjt/hospital/decode_specimen_labels.py)로 튜브에 붙인 인쇄용 텍스처를 읽는다. 판독한 ID가 모두 등록되어 있고 12개가 서로 달라야 한다. 튜브의 장면 경로로 앞서 저장한 검사 결과를 찾아 ID와 연결한다. 따라서 `inspection_complete`가 먼저 발생하고 개별 검사 이력은 스캔이 진행된 뒤에 생긴다.

| 필드 | 역할 | PC2 저장 시 확인 |
|---|---|---|
| `job` · `ID` | 실행한 작업과 튜브 라벨 식별 | 한 작업에서 같은 라벨이 두 번 등록되지 않도록 제한 |
| `slot` · `scanner_slot` | 검사대 위치 `1-1~3-4`와 스캐너 위치 `A1~C4` | 두 위치를 따로 보관하고 각각 작업 내 중복을 제한 |
| `date_hour_min_sec` · `exam_type` | [PC1 발행 코드](../../isaacpjt/hospital/integration_handoff.py)가 스캔 이벤트 시 한국 시각과 검사 유형 A를 기록 | 시각 형식과 검사 유형 검사 |
| `exam_result` | 슬롯에 배정한 모의 결과 | `음성` 또는 `양성`만 허용 |

[수신기](../../pc2/dashboard/qr_receiver.py)는 `/smart_lab/specimen/scanned`를 받아 `patient_scans`에 저장한다. 같은 작업·슬롯의 데이터가 완전히 같으면 건너뛰고 내용이 다르면 충돌로 처리한다. 기존 [QR 연동](../../pc2/dashboard/README.md)은 `/smart_lab/specimen/qr`와 `/smart_lab/specimen/result`를 따로 받아 `qr_experiments`에서 ID로 연결한다. 웹의 실시간 이력은 두 경로의 기록을 수신 시각순으로 최대 50건까지 조회한다.

### 공정 단계와 이벤트 목록

[공정 발행부](../../isaacpjt/hospital/integration_handoff.py)가 `/smart_lab/events`로 전달하는 6개 단계는 다음과 같다. [저장부](../../pc2/dashboard/integration_store.py)는 `event_id`가 중복되면 공정 단계도 다시 쓰지 않는다.

| 단계 | PC1에서 확인한 사건 | 대시보드 표시 |
|---:|---|---|
| 0 | `red_rack_ready` · 분류한 빨강 랙 12칸 확인 | 분류 중 |
| 1 | `rack_loaded` · AMR 적재 동작 완료 | AMR 적재 완료 |
| 2 | `dispatched` · 검사실 A로 이동 요청 발행 | 검사실 A로 운반 중 |
| 3 | `amr_rack_pose` · 검사실에서 도착한 랙 재검수 | 검사 중 |
| 4 | `inspection_complete` · 12개 슬롯의 모의 결과 확정 | 최종 배치 대기 |
| 5 | `tubes_stored` · 검사한 튜브를 빈 랙에 배치 | 배치 완료 |

검체 12건이 연속 등록되면 전체 이벤트 최신 10건에서 AMR의 이동 기록이 밀릴 수 있다. [이벤트 분리 코드](../../pc2/dashboard/event_views.py)는 검체와 AMR을 나눠 **각각 최근 10건**을 조회한다. 별도 분류가 없는 공정 이벤트 중 1~3단계는 AMR 목록에 넣는다. AMR 복귀는 별도 이벤트이므로 배치 완료와 복귀 완료를 따로 확인할 수 있다.

## 4. 미니맵과 실시간 위치 맞추기

[초기 탑뷰](../../pc2/dashboard/README_TOPVIEW_KO.md)에서는 장면 형상을 투영한 도식과 시뮬레이터 촬영 이미지를 구분했다. [V5 실시간 연동](../../pc2/dashboard/README_V5_LIVE_MINIMAP_KO.md)에서는 TF 위치와 경로의 유효 시간을 다뤘다. [final2 지도 적용 기록](../../pc2/FINAL2_MINIMAP_KO.md)에 따르면 해상도와 원점을 유지하면서 이전 지도와 **324개 점유 셀**이 달라졌다. 지도 크기만 비교해서는 이 차이를 찾을 수 없다.

![final2의 관제용 탑뷰 도식](../../pc2/dashboard/static/maps/hospital_final2_topview_preview.png)

*저장소에 포함된 1,450×700 배경 도식이다. 노란 사각형은 고정된 정차 위치다. 실제 로봇 위치와 계획 경로는 실행 중 별도 데이터로 그린다.*

**좌표 변환.** [지도 처리 코드](../../pc2/dashboard/map_data.py)는 배경 해상도와 관계없이 290×140 주행 격자에서 위치를 계산한다. 원점의 회전이 0인 [기준 지도](../../pc2/dashboard/static/maps/hospital_lobby.yaml)는 원점이 (−0.5, −0.5) m이고 한 칸은 0.05 m다. 화면의 Y축은 아래로 증가하므로 높이에서 변환한 Y값을 뺀다.

| 정차 지점 | 월드 좌표 (m) | 논리 격자 좌표 |
|---|---|---|
| 분류실 | (3.885, 3.000) | (87.7, 70.0) |
| 검사실 A | (11.715, 4.500) | (244.3, 40.0) |

**배경 선택.** `/map`의 좌표계·크기·해상도·원점과 점유 픽셀이 기준 지도와 일치해야 고해상도 탑뷰를 쓴다. 조건을 만족하면 규격에 맞는 Isaac Sim 촬영본을 우선하고, 없으면 위 도식을 사용한다. 유효한 실시간 지도가 기준과 다르면 `/map` 자체를 표시한다. 정차점은 실행 보정 파일을 우선하므로 PC1과 같은 보정 좌표를 쓰는지도 확인한다.

**위치와 경로의 유효 시간.** [모니터](../../pc2/dashboard/ros_monitor.py)는 0.1초마다 `map → base_link` 좌표 변환을 읽고 `/plan`에서 계획 경로를 받는다. 다음 기준은 센서 성능 측정값이 아니라 화면에 오래된 정보를 남기지 않기 위한 처리 조건이다.

| 관측 상황 | 화면에 반영하는 방식 |
|---|---|
| TF 시각이 3초 이상 바뀌지 않음 | 현재 위치 갱신을 중단한다. 마지막으로 유효했던 위치는 수신 후 30초 미만까지 지연 표시와 함께 사용할 수 있다. |
| 경로 수신 후 4초 이상 경과 또는 로봇과 경로 끝점 사이가 0.20 m 미만 | 계획 경로를 지운다. 위치가 지연 상태일 때도 지난 경로를 표시하지 않는다. |
| 실행 중 지도 내용이 변경됨 | 이전 지도의 경로와 마지막 위치를 비운다. 같은 지도 재발행은 이 값을 유지한다. |
| 상태 파일 갱신이 4초 이상 지연됨 | 현재 위치와 경로의 사용을 중단한다. 30초 이상 지연되면 지도 데이터 갱신 지연으로 처리한다. |

## 5. 명령 전송과 주행 결과 구분하기

[웹 API](../../pc2/dashboard/app.py)의 `POST /api/live/amr`이 `202`를 반환하면 요청 토픽 발행까지 끝난 상태다. 실제 정지 확인, 호출 접수, 목적지 도착은 [PC1의 응답](../../isaacpjt/hospital/v5_light_zip/lab_ws/src/lab_pkg/lab_pkg/sign_goal_listener.py)을 기다려야 한다.

| 요청 | PC2에서 보낸 값 | 처리 결과 확인 |
|---|---|---|
| 정지·재개 | `/amr/emergency_stop`에 `true` 또는 `false` | 정지 시 속도 확인, 재개 시 보류 목표의 복원 여부를 확인 |
| 분류실 호출 | `/call_room`에 `true` | `call_room_result`는 접수, `call_room_arrival_result`는 도착 결과 |
| 검사실 선택 | `/lab_id`에 A는 1, B는 2 | 상태 응답의 대기 또는 활성 목표가 바뀌었는지 확인 |

[제어 노드](../../pc2/dashboard/live_controls.py)는 `/amr/web_status`를 0.25초 간격으로 조회한다. 2.5초 이상 새 응답이 없으면 이동 요청을 제한한다. 정지는 별도로 토픽 구독자가 연결되어 있으면 요청할 수 있다. 재개는 AMR이 정지를 확인했을 때 허용한다.

결과를 돌려주는 `/web/amr/*_result` 서비스도 두 값을 구분한다. `request.data`는 AMR의 처리 결과이고 `response.success`는 PC2가 결과를 저장했는지 나타낸다. 예를 들어 호출이 거절됐어도 그 사실이 SQLite에 기록되면 저장 응답은 성공이다. [기존 AMR 연동 문서](../../pc2/dashboard/README_AMR_LINK_KO.md)에서 서비스별 이름과 역할을 확인할 수 있다.

## 6. 검증 결과와 재현 방법

[최종 통합본](https://github.com/kyhak98-cell/lab_ws/commit/205944d8f5d2d43d1ec0de2a5a1a616560c1a9f6)의 PC2 테스트 파일 6개를 각각 별도 Python 프로세스로 실행해 **34개 사례가 모두 통과**했다. 임시 SQLite DB와 모의 ROS 메시지, Flask 테스트 클라이언트를 사용했다. 두 PC의 실제 DDS 통신, Isaac Sim 주행, 브라우저 렌더링은 이 시험 범위에 포함되지 않는다.

| 테스트 | 통과 | 확인 내용 |
|---|---:|---|
| [사진·수량](../../pc2/dashboard/tests/check_recognition.py) | 7 | 새 사진 교체, 중복·잘못된 입력, 동일 버전 재전송 방지, PC1 인코더와 PC2 API 왕복 |
| [검체·AMR 이벤트](../../pc2/dashboard/tests/check_event_feeds.py) | 3 | 검체 기록이 몰려도 AMR 이벤트가 남는지 확인 |
| [QR 저장](../../pc2/dashboard/tests/check_qr.py) | 7 | 중복·충돌, 검사 유형과 결과, 기존 스키마 이관 |
| [모의 토픽](../../pc2/dashboard/tests/check_qr_topics.py) | 7 | 늦은 구독, 정지·호출과 결과 발행, 실제 수신 함수 연결 |
| [PC2 AMR 제어](../../pc2/dashboard/tests/check_amr_bridge_mock.py) | 7 | 상태 지연, 구독자 부재, 정지·재개, 요청 처리 실패와 저장 성공 구분 |
| [세션 초기화](../../pc2/dashboard/tests/check_specimen_reset.py) | 3 | 검체·이벤트 초기화 범위, 기존 공정 단계 유지, 재시작 후 수신 |

**추가 확인 1 · 검사 이력** · 임시 DB에 한 작업의 모의 검체 12건을 저장한 뒤 마지막 건을 같은 내용으로 한 번 더 보내고, 다시 결과만 바꿔 보냈다. 동일 입력은 무시되고 결과 충돌은 거부됐다. 0~5단계 이벤트를 순서대로 입력한 뒤 `/api/state`에서 검사 이력 12건과 ‘배치 완료’를 확인했다.

**추가 확인 2 · 지도 전환** · 기준 지도와 동일한 점유 영상과 분류실 좌표를 모의 상태 파일에 넣었다. 배경은 ‘final2 USD 탑뷰 도식’, 위치는 (87.7, 70.0)으로 표시할 값이 반환됐다. 점유 영상의 한 픽셀만 바꾸자 같은 위치 좌표를 유지하면서 배경이 ‘실시간 /map’으로 바뀌었다.

<details>
<summary>테스트 명령과 시연 중 확인할 항목</summary>

[PC2 의존성](../../pc2/dashboard/requirements.txt)과 OpenCV, NumPy가 설치된 환경에서 저장소 루트를 기준으로 실행한다. PC1 인코더 왕복 시험에는 `smartlab-final/isaacpjt/hospital/`도 필요하다. PC2만 복사하면 해당 시험을 건너뛴다.

```bash
cd smartlab-final/pc2/dashboard
for test_file in tests/check_*.py
do
  python3 "$test_file" || exit 1
done
```

- **사진이 보이지 않음** · `receiver`와 웹 서버가 검수 확정 전에 실행됐는지 확인한다. 이전 발행분은 자동으로 재전송되지 않는다. 사진이 이미 있다면 수신 시각과 새 작업의 로그를 비교한다.
- **검사는 완료됐는데 이력이 비어 있음** · `inspection_complete`와 후속 `specimen_scanned`를 구분한다. `/smart_lab/specimen/scanned` 수신과 라벨 판독 결과를 확인한다.
- **로봇이 회색으로 남거나 경로가 사라짐** · `map → base_link`의 TF 시각, `/plan`의 마지막 수신 시각, 목표까지의 거리, `amr-telemetry.json`의 갱신 시각을 확인한다.
- **명령 전송 뒤 반응이 없음** · `/amr/web_status`와 해당 결과 서비스를 확인한다. 정지·복귀의 실제 판정 조건은 [AMR 기록](../amr/README.md)에서 확인할 수 있다.

</details>
