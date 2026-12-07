# Smart Lab | 검체 분류·이송 자동화

Smart Lab은 검체 튜브의 분류, AMR 이송, 모의 검사, 보관을 연결한 **Isaac Sim 기반 팀 프로젝트**입니다. 카메라로 구한 랙 위치와 방향, 슬롯별 튜브 상태를 로봇 제어에 활용하고, 웹 대시보드에서 공정 상태와 검사 기록을 확인합니다.

**실행 가이드** · [PC1 시뮬레이션·로봇 제어](smartlab-final/README.md) · [PC2 웹 관제](smartlab-final/pc2/README.md)

## 공정 흐름

**컨베이어 검수 → 로봇팔 튜브 분류 → AMR 이송 → 검사실 A 모의 검사 → 튜브 보관**

1. 상부 카메라가 픽업 구역에 도착한 랙을 감지하고 벨트 정지를 요청합니다. 정지 후 새 영상에서 랙 위치·방향과 12개 슬롯을 다시 검사합니다.
2. 분류실 로봇팔이 슬롯별 검수 결과를 받아 빨강·파랑 튜브를 분류합니다.
3. AMR이 분류된 랙을 검사실로 옮깁니다. 최종 시연은 **빨강 튜브의 검사실 A 경로**를 다룹니다.
4. 검사실에서는 튜브별 모의 검사 결과를 라벨 ID와 연결하고, 검사를 마친 튜브를 보관 랙에 배치합니다.

[상세 공정 흐름도](smartlab-final/docs/architecture/functional_flowchart.png)

## 시스템 구성

![PC1 시뮬레이션·제어와 PC2 웹 관제를 연결한 시스템 구성도](smartlab-final/docs/architecture/system_overview.png)

| 환경 | 담당 기능 |
|---|---|
| **PC1 · 시뮬레이션 및 제어** | Isaac Sim 병원 씬, 카메라 비전, 로봇팔 제어, AMR·Nav2, ROS 2 결과 발행 |
| **PC2 · 웹 관제** | ROS 2 검수·검사 결과 수신, 공정 상태와 AMR 위치·경로 표시, 검체 기록 조회 |

두 PC는 같은 LAN에서 **ROS 2 Jazzy, Fast DDS, `ROS_DOMAIN_ID=152`**를 사용합니다. PC1의 기준 시뮬레이터는 **Isaac Sim 5.1**입니다.

## 실행하기

1. **PC1**에서 [PC1 실행 가이드](smartlab-final/README.md)에 따라 Isaac Sim, ROS 2, Nova Carter 자산을 준비합니다. `smartlab-final/`에서 `bash run-pc1.sh setup`을 실행하고, 가이드 순서대로 시뮬레이터와 노드를 시작합니다.
2. **PC2**에 `smartlab-final/pc2/`를 복사합니다. [PC2 실행 가이드](smartlab-final/pc2/README.md)에 따라 수신기·모니터·웹 서버를 실행한 후 PC2의 브라우저에서 대시보드를 엽니다.

최종 랙·튜브 모델 가중치는 패키지에 포함되어 있어 시연 실행에 재학습이 필요 없습니다.

## 주요 구현과 검증

| 파트 | 주요 구현 |
|---|---|
| **객체탐지** | YOLO11n으로 랙과 튜브를 2단계 검출합니다. OpenCV로 랙 회전각을 구하고 튜브 중심을 3×4 슬롯에 대응시켜 색상·빈자리·혼입 여부를 판정합니다. |
| **로봇팔** | 슬롯별 검수 결과로 집을 튜브를 선택하고, 분류·랙 인계·검사 후 보관 작업을 수행합니다. |
| **AMR** | Nova Carter와 Nav2를 사용해 분류실과 검사실 사이에서 랙을 이송합니다. |
| **웹 관제** | ROS 2로 받은 검체 사진, 색상별 수량, AMR 위치·경로, 검사 결과를 대시보드에 표시합니다. |

비전 방식은 공통 검증 이미지 144장으로 비교했습니다. 랙 회전각 오차의 95백분위는 **YOLO11n AABB + OpenCV 0.10°**, 비교한 **YOLO OBB 후보 중 최저 2.85°**로, AABB + OpenCV 방식을 최종 적용했습니다. 최종 맵의 45° 혼입 랙 실시간 검수에서는 빨강 2개·파랑 2개·빈 슬롯 8개를 판정했습니다.

## 저장소 구성

| 경로 | 내용 |
|---|---|
| [`smartlab-final/`](smartlab-final/) | 최종 통합본과 PC1 실행 가이드 |
| [`smartlab-final/pc2/`](smartlab-final/pc2/) | 웹 관제 소스와 PC2 실행 가이드 |
| [`smartlab-final/models/`](smartlab-final/models/) | 최종 랙·튜브 모델 가중치 |
| [`smartlab-final/training/`](smartlab-final/training/) | 학습·데이터 처리 코드와 학습 지표 |
| [`smartlab-final/docs/architecture/`](smartlab-final/docs/architecture/) | 시스템 구성도와 공정 흐름도 |
| [`isaacpjt/`](isaacpjt/), [`src/`](src/), [`docs/design/`](docs/design/) | 초기 실험, 개별 기능 개발 자료와 설계 기록 |

초기 실험실과 창고 예제의 실행 명령은 [이전 README](https://github.com/kyhak98-cell/lab_ws/blob/205944d8f5d2d43d1ec0de2a5a1a616560c1a9f6/README.md#isaac-sim)에서 확인할 수 있습니다.
