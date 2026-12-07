# 검체 이송·검사 최종본

이 폴더가 실행 기준이다. 다른 위치에 풀어도 스크립트가 자신의 위치에서 소스, USD 참조, YOLO 가중치, 웹 파일을 찾는다. 실행에 재학습은 필요 없다.

## 주요 기능

분류실 카메라가 튜브 색과 랙 위치를 확인하면 로봇팔이 튜브를 색상별로 분류한다. 운반 로봇(AMR)은 랙을 검사실 1로 옮긴다. 검사실에서는 튜브별 모의 검사 결과를 바코드 ID와 연결하고 튜브를 빈 랙에 배치한다. PC2 웹에서는 공정 상태, AMR 위치·경로와 검사 기록을 확인한다.

## 시스템 설계

![PC1 병원 시뮬레이션과 PC2 웹 관제의 연결](docs/architecture/system_overview.png)

## 기능 흐름도

![분류부터 검사 후 빈 랙 배치까지의 작업 순서](docs/architecture/functional_flowchart.png)

## 사용 장비와 운영 환경

| 구분 | 장비 및 환경 |
|---|---|
| PC1 · 시뮬레이션 및 객체 인식 | Intel Core Ultra 9 275HX, NVIDIA GeForce RTX 5080 Laptop GPU, OS 인식 메모리 약 62.2 GiB, Ubuntu 24.04.5 LTS |
| PC2 · 웹 관제 | 별도 PC 1대. Ubuntu, ROS 2 Jazzy, 웹 브라우저 사용. 세부 하드웨어 사양 미확인 |
| 네트워크 | 두 PC가 같은 LAN에 연결되며 ROS 2 통신이 허용되어야 함 |
| 가상 장비 | Isaac Sim 안의 Nova Carter AMR, 로봇팔, 카메라, LiDAR, 검사 스테이션 및 회전 스캐너 |

PC1 사양은 패키지 작성 시 확인한 개발 PC 기준이다. 최소 요구 사양을 뜻하지 않는다.

## 의존성

- [PC1 비전용 requirements.txt](requirements.txt)는 설치 스크립트에서 직접 지정한 Python 패키지와 버전을 담는다. 아래 setup 명령이 GPU 또는 CPU용 PyTorch를 먼저 설치한 뒤 이 목록을 적용한다.
- Isaac Sim은 자체 Python 환경을 사용한다. ROS 2와 시스템 패키지는 아래 PC1 준비 절차로 설치한다.
- [PC2 웹용 requirements.txt](pc2/dashboard/requirements.txt)는 PC2에서 별도로 사용한다.

## PC1 준비

기준 환경은 Ubuntu 24.04, ROS 2 Jazzy, Isaac Sim 5.1과 NVIDIA GPU다. Isaac Sim은 기본적으로 `$HOME/isaacsim`에서 찾는다. 다르게 설치했다면 각 실행 터미널에서 `export ISAAC_SIM_ROOT="/설치/경로"`를 지정한다. Nova Carter 원본은 Isaac Sim의 NVIDIA 자산 경로 또는 사용자가 제공한 로컬 USD가 필요하다. 로컬 자산을 쓰려면 시뮬레이터 실행 명령 뒤에 `--robot-usd "/경로/Nova_Carter_ROS.usd"`를 지정한다. 그 USD의 의존 자산도 접근 가능해야 한다.

ROS 2 Jazzy 설치 후 시스템 의존성을 준비한다.

```bash
sudo apt install python3-colcon-common-extensions python3-venv python3-opencv python3-scipy python3-yaml ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-pointcloud-to-laserscan ros-jazzy-rmw-fastrtps-cpp
bash run-pc1.sh setup
```

`setup`은 현재 압축을 푼 위치에서 ROS 패키지를 빌드하고 Python 가상환경을 만든다. 초기 설치에는 패키지 다운로드가 필요하다. `bash run-pc1.sh setup cpu`는 비전 추론용 PyTorch만 CPU 버전으로 설치한다. Isaac Sim 실행에는 별도로 호환 NVIDIA GPU가 필요하다.

## PC1 실행

패키지 폴더에서 아래를 **각각 별도 터미널**로 실행한다. 먼저 시뮬레이터가 `[OK] Running.`을 표시하면 나머지를 실행한다.

```bash
bash run-pc1.sh integrated
bash run-pc1.sh nav
bash run-pc1.sh listener
bash run-pc1.sh vision
bash run-pc1.sh monitor
```

- AMR 주행 영상은 임무 구간별로 저장한다. 검사실 1 도착 시 `amr-to-LabA-*.mp4`, 분류실(Room) 복귀 시 `amr-to-Room-*.mp4`를 닫는다. 중간 정지 구간은 해당 영상에 포함된다.
- 객체 인식은 판정 PNG와 JSON만 저장한다. MP4는 AMR 주행 구간에만 생성된다.
- 영상과 라벨 PNG 없이 판정 JSON·로그만 남기려면 첫 줄의 `integrated`를 `integrated2`로 바꾼다.
- CPU 비전 환경을 선택했으면 `bash run-pc1.sh vision --device cpu`를 사용한다.
- `lab-action scanner_rotation_complete`로 검사실 1 스캐너 회전까지 단독 실행할 수 있다.
- 설치 후 통째로 이동했다면 **새 위치에서 setup을 다시 실행**해 colcon 설치 경로를 갱신한다. 실행 결과는 `isaacpjt/hospital/recordings`, `integration_v2_logs`, `v5_light_zip/ros_logs`에 생성된다.

## PC2 실행

이 폴더의 [PC2 실행 가이드](pc2/README.md)에 따라 `pc2/`를 PC2로 복사한다. 이 폴더에는 별도 제출된 PC2 최종본을 반영했다. Ubuntu와 ROS 2 Jazzy를 설치한 후 PC2의 해당 폴더에서 `bash run.sh setup`을 한 번 실행한다. `bash run.sh receiver`, `bash run.sh monitor`, `bash run.sh web`은 별도 터미널에 띄운다. PC2 브라우저에서 `http://127.0.0.1:5003`에 접속한다.

두 PC는 같은 LAN에서 Fast DDS, `ROS_DOMAIN_ID=152`를 사용한다. 외부 PC에서 `ros2 topic echo /smart_lab/specimen/scanned std_msgs/msg/String`으로 스캔 결과 수신을 확인할 수 있다. ROS 환경을 source하고 도메인을 맞춘 터미널에서 실행한다.

## 학습 자료

- `models/`에는 즉시 사용하는 랙·튜브 YOLO 가중치가 있다.
- `training/`에는 학습 스크립트, 초기 체크포인트, 학습 곡선·평가 지표, 라벨 생성 코드가 있다.
- 선택형 `smartlab-training-captures.zip`을 **이 README 옆에** 풀면 `training/captures/`에 원본 이미지와 좌표 라벨이 생긴다.
- 재학습은 `.venv-vision/bin/python training/train_all_angles.py --device 0`으로 실행한다. 학습은 새 체크포인트를 별도 실험 폴더에 저장한다.
- `docs/architecture/`에 시스템·노드 아키텍처와 기능 흐름도가 있다.

컨베이어 정지 후 인식이 확정되면 PC1의 비전 노드가 `/smart_lab/specimen/recognition`에 12개 슬롯 상태, 색상별 수량, JPEG(Base64)를 JSON 문자열로 발행한다. 기존 JPEG 검체 사진 토픽도 함께 지원한다.

PC2 웹에서 색상별 수량과 사진이 함께 표시되는지는 두 PC 간 실시간 검증이 필요하다.
