# 팀 최종 적용 객체탐지 소스

[객체탐지 파트 개요](../../README.md) · [개발 기록](../README.md)

팀 main의 d7c10f8 커밋에 들어 있는 객체탐지 소스와 모델 가중치다. 통합 실행에는 병원 씬과 ROS 노드가 필요하다. [팀 최종본 실행 가이드](https://github.com/kyhak98-cell/lab_ws/blob/d7c10f84f6ba75067d8f7627a3fa98c376589d5c/smartlab-final/README.md)를 따른다.

| 파일 | 역할 |
|---|---|
| [conveyor_sort_vision.py](isaacpjt/hospital/conveyor_sort_vision.py) | 랙·튜브 추론, 컨베이어 검수 결과 발행. 랙 imgsz=1280, 튜브 imgsz=320 |
| [conveyor_sort_camera.py](isaacpjt/hospital/conveyor_sort_camera.py) | 컨베이어 카메라 연결 |
| [vision_helpers](isaacpjt/hospital/vision_helpers/) | 월드 좌표, 회전각과 슬롯 판정 |
| [recognition_snapshot.py](isaacpjt/hospital/recognition_snapshot.py) · [vision_recording.py](isaacpjt/hospital/vision_recording.py) | 검수 사진·기록 처리 |
| [models](models/) | 최종 랙·튜브 가중치. 12월 1일 AMR 전달본과 SHA-256 일치 |
| [training](training/) · [requirements.txt](requirements.txt) | 데이터 준비·학습 코드, 초기 가중치, 비전 의존성 |

웹 관제용 인식 결과는 /smart_lab/specimen/recognition으로 전달한다. 처음 사용한 /inspection/* 인터페이스는 [1차 데모 기록](../README.md#1차-데모)에 있다.

제어용 /conveyor_sort/vision/result에는 랙 중심 월드 XY, Yaw, 슬롯별 상태와 월드 XY가 들어간다. 슬롯 XY는 각 슬롯 중심을 월드 좌표로 환산한 값이다.
