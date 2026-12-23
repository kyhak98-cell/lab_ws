# Smart Lab 객체탐지

Isaac Sim의 CCTV 영상에서 **검체 랙의 위치와 방향, 12개 슬롯의 튜브 상태**를 파악해 로봇 제어와 웹 관제에 전달합니다. 이 폴더에는 객체탐지 기능의 개발 과정과 소스가 있습니다. 팀 시연은 [팀 최종 통합본](https://github.com/kyhak98-cell/lab_ws/tree/main/smartlab-final)에서 실행합니다.

| 찾는 내용 | 문서 |
|---|---|
| 검출·좌표 변환·슬롯 판정 원리, 1~3차 실험과 통합 검증 | [개발 기록과 검증 자료](development/README.md) |
| 최종 적용 Python 코드, 가중치, 입력 설정 | [최종 객체탐지 코드 안내](development/final-vision/README.md) |
| Isaac Sim·ROS 2 준비와 실행 순서 | [팀 최종본 PC1 실행 가이드](https://github.com/kyhak98-cell/lab_ws/blob/main/smartlab-final/README.md) |

## 최종 검수 흐름

1. **랙 검출** · 첫 번째 YOLO11n이 CCTV 전체 영상에서 랙을 찾습니다. 픽업 구역에 튜브가 든 랙이 들어오면 벨트 정지를 요청합니다.
2. **튜브 검출** · Python 코드가 원본 영상에서 랙 영역을 잘라 두 번째 YOLO11n에 전달합니다. 튜브 뚜껑이 입력에서 차지하는 비율이 커지고, 튜브 결과를 해당 랙에 연결할 수 있습니다.
3. **회전각·슬롯 판정** · OpenCV로 랙 외곽선의 긴 변 방향을 구해 테이블 위 회전각(Yaw)을 추정합니다. 그 방향을 기준으로 3×4 슬롯을 배치하고 각 튜브의 검출 중심을 슬롯에 대응시킵니다. HSV와 슬롯의 영상 특징을 이용해 빨강·파랑·빈자리·미확인 상태를 판정합니다.
4. **결과 전달** · 정지 후 새 영상으로 재검수합니다. 팀 통합 노드는 연속 두 번의 유효한 랙 검수에서 슬롯 상태가 같고 중심 차이가 3 mm 이내일 때 랙 중심 XY·Yaw와 슬롯별 상태·월드 XY를 제어에 보내고, 컨베이어 정지 검수가 확정되면 수량과 검수 이미지를 웹 관제에 보냅니다.

## 입출력과 모델 설정

| 구분 | 팀 최종 통합본 기준 |
|---|---|
| 대표 영상 입력 | `/hospital/cctv/conveyor_pickup/image_raw` |
| 컨베이어 정지 요청 | `/conveyor_sort/belt/stop` |
| 제어용 검수 결과 | `/conveyor_sort/vision/result` · 랙 중심 XY, Yaw, 슬롯별 상태와 월드 XY |
| 웹 관제용 검수 결과 | `/smart_lab/specimen/recognition` · 확정된 12칸의 상태, 색상별 개수와 JPEG |
| 모델과 입력 설정 | 랙·튜브 YOLO11n 2종. 배포 노드의 추론 인자는 랙 `imgsz=1280`, 튜브 `imgsz=320` |

슬롯 XY는 랙의 회전과 카메라 보정을 반영해 계산한 **슬롯 중심 좌표**입니다. 튜브 검출 박스의 중심은 어느 슬롯에 꽂혀 있는지 대응시키는 데 사용합니다. 3차 시험의 960·640 입력과 팀 배포 설정은 [개발 기록](development/README.md#입력-영역과-처리-시간)에서 구분했습니다.

[컨베이어 정지와 결과 확정 조건](development/README.md#컨베이어-정지와-결과-확정) · [로봇팔과 AMR, 웹 관제 연동](development/README.md#통합-결과-전달)

## 대표 검증

45°로 놓인 혼입 랙의 실시간 검수에서 **빨강 2개·파랑 2개·빈 슬롯 8개·미확인 0개**를 확인했습니다.

![45° 혼입 랙 실시간 검수 화면](development/03-model-selection/07_최종_모델선정과_이미지검수/05_3차_실시간_검수/01_45도_고정혼합랙/overlay.png)

공통 검증 이미지 144장에서 랙 회전각 오차 P95는 **YOLO11n AABB + OpenCV 0.10°**, 비교한 OBB 후보 중 가장 낮은 값은 **2.85°**였습니다. 평가 조건과 전체 결과는 [3차 모델 비교 기록](development/README.md#3차-비교와-최종-선정)에 있습니다.

## 초기 데모와 보존 자료

초기 데모에서 사용한 `/inspection/*` 토픽, `OK`·`NO`·`EMPTY`·`UNKNOWN` 검수 규칙, ThinkBook CPU 추론 절차는 [당시 검수 문서](../../docs/specimen_inspection.md), [운반 실행 절차](../../docs/specimen_runbook.md), [1차 데모 개발 기록](development/README.md#1차-데모)에 보존했습니다.
