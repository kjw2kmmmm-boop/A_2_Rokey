# Isaac Sim과 ROS 2를 GPU PC 두 대에 나눠 실행하기

| 위치 | 실행되는 작업 |
| --- | --- |
| GPU PC 1 | Isaac Sim 5.1 헤드리스, 창고 씬과 로봇, 물리, CCTV·손목 카메라·라이다, ROS 2 Bridge |
| GPU PC 2 | ROS 2 Jazzy, CCTV 누출 검출 및 손목 검증, Nav2·AMCL, AMR·로봇팔 제어, Task Manager, 웹 관제 |

현재 누출 실행에는 저장 지도와 AMCL, 기존 CV 검출기가 사용된다. YOLO, SLAM, 별도 DB는 이 실행의 자동 시작 목록에 포함돼 있지 않다.

## 처음 한 번 설정

1. GPU PC 1에서 Isaac Sim 5.1의 `python.sh` 경로와 SSH 접속 계정을 확인한다. GPU PC 2에서 `ssh -o BatchMode=yes isaac-gpu1 true`가 성공하도록 호스트 키 및 공개 키 인증을 설정한다. `isaac-gpu1`은 예시 SSH 별칭으로, 접속 가능한 `user@주소`로 바꿔도 된다. SSH 서버는 루프백 주소의 원격 포워딩을 허용해야 한다.
2. GPU PC 2에 기존 프로젝트 실행에 필요한 ROS 2 Jazzy, Fast DDS RMW(`rmw_fastrtps_cpp`), Nav2 및 관제 의존성을 준비한다. 저장소에서 `colcon build --symlink-install`을 실행한다.
3. 두 PC를 같은 유선 LAN에 연결한다. DDS 검색용 멀티캐스트와 데이터용 UDP가 두 PC 사이에서 허용돼야 한다. 프로젝트의 다른 실행과 겹치지 않는 ROS 도메인을 선택한다. 이 실행기는 두 PC에 동일한 도메인과 Fast DDS UDPv4 프로파일을 설정한다.

## 실행

GPU PC 2의 저장소에서 실행한다.

```bash
python3 isaac_sim/tetete/start_split.py \
  --isaac-ssh isaac-gpu1 \
  --isaac-python /home/rokey/isaacsim/python.sh \
  --domain-id 88
```

GPU PC 1에 Isaac 창을 열 필요가 없다. 시작할 때 SSH로 Isaac을 띄우고, 시뮬레이터가 준비되면 ROS 노드와 관제 화면이 열린다. 코드 전달과 Isaac의 연결 상태 확인은 SSH 터널의 루프백 HTTP로 처리한다. 카메라·라이다·`/clock`·`/odom`과 주행·팔 제어는 신뢰하는 LAN의 ROS 2 DDS로 직접 왕복한다.

준비 완료 후 GPU PC 2에서 [관제 화면](http://localhost:8000/#control)을 열고 **서서히 발생**을 실행한다. 별도 브라우저를 쓰려면 GPU PC 2의 IP로 접속한다. 관제에 필요한 포트는 8000, 9090, 8080이다. Ctrl+C를 누르면 로컬 ROS 프로세스가 먼저 종료되고, 이어서 이번 실행이 시작한 원격 Isaac이 종료된다. 단일 PC에서는 기존 `start_local.py`를 사용한다.

## 프레임과 통신 확인

- GPU PC 2의 `~/leak_clean_videos/isaac_ssh_*.log`에서 10초 간격 `Kit update rate … Hz`를 확인한다. 이 값은 헤드리스 앱 업데이트 빈도다. PC 2 실행 콘솔은 시나리오 준비 중 실제 경과 시간 대비 `/clock` 진행률도 한 번 표시한다.
- 전송 확인은 같은 도메인을 지정한 GPU PC 2 터미널에서 `ROS_DOMAIN_ID=88 ros2 topic hz /cctv/nw/image_raw`처럼 실행한다. CCTV 4대의 640×360 RGB 원본이 각각 4 Hz일 때 CCTV 페이로드만 합쳐 약 88 Mb/s다. 라이다·손목 카메라·프로토콜 오버헤드는 추가되므로 유선 기가비트 연결을 권장한다.
- 단일/분산 실행을 비교할 때는 동일 씬과 누출 단계에서 카메라 토픽 수신률, `/clock` 진행률, Kit 갱신률을 기록한다. GUI와 헤드리스는 화면 렌더링 부하가 다르므로 관측된 차이에 이 영향도 포함된다.
