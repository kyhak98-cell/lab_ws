# PC2 웹 관제

Ubuntu 24.04, ROS 2 Jazzy, python3-venv, ros-jazzy-rmw-fastrtps-cpp가 필요하다. PC1과 같은 LAN에서 ROS_DOMAIN_ID=152를 사용한다. 기존 DB는 별도로 백업하고 새 폴더에서 설치한다.

이 폴더에서 `bash run.sh setup`을 한 번 실행한다. 이후 아래 명령을 각각 별도 터미널에서 실행한다.

```bash
bash run.sh receiver
bash run.sh monitor
bash run.sh web
```

PC2 브라우저에서 http://127.0.0.1:5003 을 연다. PC1이 컨베이어 인식을 확정하기 전에 receiver를 시작한다. 이전 발행분은 재전송되지 않는다. /smart_lab/specimen/recognition 하나에서 12칸 상태, 빨강·파랑 수량과 사진을 함께 받는다. 화면은 마지막으로 저장한 사진을 표시하므로 새 작업의 수신 로그와 비교한다.

전체 소스에서 PC1 인코더 연동 테스트에는 OpenCV와 NumPy가 추가로 필요하다. PC2만 복사하면 해당 테스트는 생략된다.
