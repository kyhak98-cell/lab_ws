# Specimen Detection

**[객체탐지 개발 기록과 소스 모음](development/README.md)** · 1차 데모, 2차 전방향 학습, 3차 모델 비교, 최종 적용 코드와 검증 자료

검체 랙 내 검체 종류 혼합 여부 자동 검수 시스템

## Environment

- Ubuntu 24.04
- Isaac Sim 5.1.0
- ROS2 Jazzy
- NVIDIA Replicator
- YOLO11n
- OpenCV

## Inspection Rules

- OK: 단일 종류의 검체만 존재
- NO: 두 종류 이상의 검체가 혼합
- EMPTY: 검체가 존재하지 않음
- UNKNOWN: 검수 결과가 불확실함

빈 슬롯은 혼합 여부 판단에 영향을 주지 않는다.

## Development Pipeline

1. 검체 랙 및 튜브 모델 준비
2. 검체 색상 및 배치 랜덤화
3. Replicator 합성 데이터 생성
4. Bounding Box 자동 라벨링
5. YOLO 데이터셋 변환
6. YOLO 모델 학습
7. 검체 혼합 여부 판단
8. 성능 평가
9. ROS2 통합

## PC Configuration

- Personal PC: 코드 개발, GitHub 관리, CPU 추론
- Simulation PC: Isaac Sim, 데이터 생성, GPU 학습
