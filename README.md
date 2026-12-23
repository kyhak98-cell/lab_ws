# Smart Lab | 검체 분류·이송 자동화

Isaac Sim의 병원 환경에서 검체 튜브 분류, AMR 이송, 검사실 모의 검사와 보관을 연결한 팀 프로젝트입니다. 최종 시연 범위는 **빨강 튜브의 검사실 A 경로**입니다.

[PC1 상세 실행 가이드](smartlab-final/README.md) · [PC2 상세 실행 가이드](smartlab-final/pc2/README.md)

## 최종 통합 시연 영상

https://github.com/user-attachments/assets/185d9cdf-2e8a-48f2-8701-3908d8ba2fe5

검체 인식, 로봇팔 분류, AMR 이송, 검사실 작업과 웹 관제를 1분 영상으로 확인할 수 있습니다.

## 1. 주요 기능

| 파트 | 구현 내용 |
|---|---|
| 비전 검수 | 상부 카메라로 랙을 감지해 컨베이어 정지를 요청합니다. 정지 후 YOLO11n으로 랙과 튜브를 두 단계로 검출하고, OpenCV로 랙 회전각을 추정합니다. 랙 좌표·방향과 12개 슬롯의 색상·빈자리 판정을 ROS 2로 전달합니다. [객체탐지 개발 기록](ai/specimen_detection/development/README.md) · [최종 코드와 가중치](ai/specimen_detection/development/final-vision/README.md) |
| 로봇팔 | 검수 결과를 받아 빨강·파랑 튜브를 분류합니다. 랙을 AMR에 인계하고 검사실에서 검사한 튜브를 보관 랙으로 옮깁니다. [로봇팔 개발 기록 (Notion)](https://app.notion.com/p/3-42a6ab5229d28146b9c7e36ee2fae0a3) |
| AMR | Nova Carter와 Nav2를 사용해 분류실에서 검사실로 검체 랙을 운반합니다. [AMR 개발 기록](smartlab-final/docs/amr/README.md) |
| 모의 검사·웹 관제 | 검사 결과를 라벨 ID와 연결합니다. PC2에서 검체 인식 이미지·수량, AMR 위치·경로, 검사 기록을 확인할 수 있습니다. [웹 관제 개발 기록](smartlab-final/docs/web-dashboard/README.md) |

회전각 검증 이미지 144장에서 회전각 오차의 95백분위는 최종 적용한 **YOLO11n AABB + OpenCV가 0.10°**, 비교한 **YOLO OBB 후보 중 최저값이 2.85°**였습니다. 최종 맵의 45° 혼입 랙에서는 빨강 2개·파랑 2개·빈 슬롯 8개를 판정했습니다.

## 2. 시스템 설계와 기능 흐름도

**PC1**에서 시뮬레이션, 로봇 제어, AMR 주행, 비전 검수를 실행합니다. **PC2**는 ROS 2로 상태와 검사 결과를 받아 웹 화면에 표시합니다.

![PC1과 PC2의 시스템 구성도](smartlab-final/docs/architecture/system_overview.png)

**컨베이어 감지·정지 → 정지 후 슬롯 검수 → 튜브 분류 → AMR 이송 → 검사실 A 모의 검사 → 보관**

![검체 분류부터 검사 후 보관까지의 기능 흐름도](smartlab-final/docs/architecture/functional_flowchart.png)

## 3. 운영 환경

| 항목 | 기준 환경 |
|---|---|
| PC1 | Ubuntu 24.04.5 LTS, ROS 2 Jazzy, NVIDIA Isaac Sim 5.1 |
| PC2 | Ubuntu 24.04, ROS 2 Jazzy, 웹 브라우저 |
| 통신 | 같은 LAN, Fast DDS, `ROS_DOMAIN_ID=152`. 두 PC에서 ROS 2 통신을 허용해야 합니다. |

## 4. 사용 장비

| 구분 | 장비 |
|---|---|
| PC1 개발 장비 | Intel Core Ultra 9 275HX, NVIDIA GeForce RTX 5080 Laptop GPU, OS 인식 메모리 약 62.2 GiB |
| PC2 웹 관제 장비 | Intel Core Ultra 9 275HX, NVIDIA GeForce RTX 5080 Laptop GPU (PC1과 동일한 스펙의 PC 사용) |
| Isaac Sim 가상 장비 | M0609 로봇팔과 그리퍼, Nova Carter AMR, 상부 카메라, LiDAR, 컨베이어, 검사 스테이션 및 회전 스캐너 |

PC1 사양은 개발에 사용한 장비 기준입니다.

## 5. 의존성 설치

ROS 2 Jazzy가 `/opt/ros/jazzy`에 설치되어 있어야 합니다. PC1에는 Isaac Sim과 Nova Carter 자산도 필요합니다. Isaac Sim 설치 경로가 기본값인 `$HOME/isaacsim`과 다르거나 Nova Carter USD를 로컬에서 불러오려면 [PC1 상세 가이드](smartlab-final/README.md)의 경로 설정을 따르세요.

**PC1** · 저장소 루트에서 아래 명령으로 시스템 패키지를 준비한 뒤 PC1 설정 스크립트를 실행합니다. 스크립트가 ROS 2 패키지를 빌드하고 [비전용 requirements.txt](smartlab-final/requirements.txt)의 Python 의존성을 설치합니다.

```bash
sudo apt install python3-colcon-common-extensions python3-venv python3-opencv \
  python3-scipy python3-yaml ros-jazzy-navigation2 ros-jazzy-nav2-bringup \
  ros-jazzy-pointcloud-to-laserscan ros-jazzy-rmw-fastrtps-cpp
cd smartlab-final
bash run-pc1.sh setup
```

**PC2** · `smartlab-final/pc2/`를 PC2로 복사하고 복사한 폴더에서 실행합니다. 설정 스크립트가 [웹용 requirements.txt](smartlab-final/pc2/dashboard/requirements.txt)의 의존성을 설치합니다.

```bash
sudo apt install python3-venv ros-jazzy-rmw-fastrtps-cpp
bash run.sh setup
```

## 6. 실행 순서

아래에서 **각 실행 명령은 별도 터미널**에 띄웁니다.

1. **PC2 수신 준비** · PC2의 `pc2/` 폴더에서 수신기, 모니터, 웹 서버를 시작합니다. 검수 결과가 처음 발행되기 전에 수신기를 실행하세요.

   ```bash
   bash run.sh receiver
   bash run.sh monitor
   bash run.sh web
   ```

   PC2 브라우저에서 여는 로컬 주소는 [PC2 상세 가이드](smartlab-final/pc2/README.md)를 참고하세요.

2. **PC1 통합 시뮬레이션 시작** · PC1의 `smartlab-final/` 폴더에서 아래 명령을 실행하고 `[OK] Running.` 표시를 기다립니다.

   ```bash
   bash run-pc1.sh integrated
   ```

3. **PC1 주행·검수 노드 시작** · 같은 폴더에서 Nav2, 목표 수신기, 비전, 모니터 순서로 시작합니다.

   ```bash
   bash run-pc1.sh nav
   bash run-pc1.sh listener
   bash run-pc1.sh vision
   bash run-pc1.sh monitor
   ```

4. **수신 확인** · 검수 후 PC2 대시보드에서 새 작업의 사진과 수량을 확인합니다. PC2 수신기 로그와 함께 확인하면 이전 작업에 저장된 이미지와 구분할 수 있습니다.

최종 랙·튜브 가중치는 포함되어 있어 시연 실행에 재학습이 필요 없습니다.

## 7. 최종 소스 구성 및 제출 범위

| 경로 | 내용 |
|---|---|
| [`smartlab-final/`](smartlab-final/) | PC1 실행 스크립트와 상세 실행 가이드 |
| [`final_scene/`](smartlab-final/isaacpjt/hospital/final_scene/) | 최종 병원 USD 및 씬 자산. 메인 씬은 [`hospital_lobby_shared_reach.usda`](smartlab-final/isaacpjt/hospital/final_scene/hospital_lobby_shared_reach.usda) |
| [`isaacpjt/hospital/`](smartlab-final/isaacpjt/hospital/) | 시뮬레이션 연동, 로봇 동작, 컨베이어 비전 Python 코드 |
| [`v5_light_zip/lab_ws/src/`](smartlab-final/isaacpjt/hospital/v5_light_zip/lab_ws/src/) | Nav2 런치 파일, 지도, 설정을 포함한 ROS 2 패키지 |
| [`pc2/`](smartlab-final/pc2/) | 웹 관제 소스, ROS 2 수신기, 실행 가이드 |
| [`models/`](smartlab-final/models/), [`training/`](smartlab-final/training/) | 최종 가중치, 학습·데이터 처리 코드와 학습 지표 |

NAS 소스 ZIP을 만들 때는 이 README와 `smartlab-final/`의 상대 경로를 유지하고, `src/`가 들어 있는 최종 ROS 2 워크스페이스를 포함합니다. 각 워크스페이스의 `build/`, `install/`, `log/`와 실행 중 생성된 파일은 제출 ZIP에서 제외합니다.

저장소 루트의 기존 `isaacpjt/`, `src/`, `docs/design/`에는 초기 실험과 설계 기록이 있습니다. [이전 실행 안내](https://github.com/kyhak98-cell/lab_ws/blob/205944d8f5d2d43d1ec0de2a5a1a616560c1a9f6/README.md#isaac-sim)에서 개별 실험 명령을 확인할 수 있습니다.
