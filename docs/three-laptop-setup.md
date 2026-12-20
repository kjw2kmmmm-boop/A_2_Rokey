# 노트북 3대 구성 (Final)

시연을 노트북 3대에 나눠 띄우는 방법과, 지금 구조를 그대로 돌릴 때 충돌을 막는 주의사항이다.
기준 브랜치는 `Final`이다. 2026-12-18에 108 한 대에서 전체 시연을 성공한 코드와 같다.

| PC | 하는 일 | 띄우는 것 |
|---|---|---|
| PC1 (GPU) | Isaac Sim | Isaac Sim 창 하나만 띄운다. 저장소, colcon, `start_all.py`는 쓰지 않는다 |
| PC2 (GPU) | ROS 백엔드와 비전 | `start_all.py` 하나만 띄운다. Task Manager, DB, 비전(leak_detector), Nav2, rosbridge(9090), web_video_server(8080), 프론트 파일 서버(8000), 코드 서버(8765)가 여기서 모두 켜진다 |
| PC3 | 웹 UI | 브라우저만 쓴다. `http://<PC2_IP>:8000/#control` |

통신 조건은 다음과 같다.
- 세 PC 모두 같은 유선 허브(10.10.0.x)에 연결한다.
- 도메인은 `ROS_DOMAIN_ID=108`이다.
- RMW는 `rmw_fastrtps_cpp`이다.
- `/clock`은 Isaac 하나만 보낸다.

---

## 0. 도메인만 맞추면 되나?

**통신이 연결되는 것은 도메인만 맞으면 거의 된다.** 같은 허브(같은 서브넷)에서는 DDS가 멀티캐스트로 서로를 자동으로 찾는다.
다만 지금 설정에서는 아래 세 가지가 더 맞아야 한다.

1. **유선으로 연결한다.**
   - 108의 `~/.ros/fastdds_whitelist.xml`은 DDS가 쓸 **자기 PC의 랜카드**를 정해 둔 파일이다. 지금은 127.0.0.1과 10.10.0.1~4만 들어 있다.
   - 이 파일을 쓰는 PC는 와이파이(AP, 예: 172.18.0.x)로는 DDS를 주고받지 않는다.
   - 그래서 세 PC 모두 허브에 유선으로 꽂고, **각 PC의 유선 IP가 그 PC의 whitelist에 들어 있어야** 한다. 다른 PC의 IP는 있어도 되고 없어도 상관없다. 효과가 없기 때문이다.
   - 와이파이는 인터넷 용도로 켜 둬도 된다. 지게차 에셋을 받으려면 Isaac PC에 인터넷이 필요하다.
2. **도메인 108을 쓰는 다른 PC는 모두 같은 시스템에 섞인다.**
   - 도메인은 남과 섞이지 않게 해 줄 뿐이다. 같은 도메인에서 노드를 두 번 띄우는 것은 막지 못한다.
   - 허브에 붙은 109(10.10.0.2), 10.10.0.3, 10.10.0.7 같은 PC에서 도메인 108로 무언가를 켜면 같은 이름의 노드와 토픽이 둘이 된다.
3. **Isaac의 코드 실행 포트(8226)는 도메인과 관계가 없다.**
   - 같은 허브에 있는 누구나 PC1 Isaac에 코드를 보낼 수 있다.
   - 12-18 13:14에 10.10.0.7에서 Run Remotely가 들어와 시연 중인 씬이 바뀌었다. 그 결과 가짜 누출이 생기고 "운영자 정지" 상태가 반복됐다. 원인은 DDS가 아니라 이 포트였다.

---

## 1. 준비 (한 번만)

### 모든 PC (PC3는 브라우저만 쓰면 1-4만 해당)

1. **유선 IP를 고정한다.** 세 PC 모두 `10.10.0.x/24`로 맞추고, IP가 겹치지 않게 한다. 확인: `ip -4 -br addr`
2. **ROS 환경변수를 넣는다.** `~/.bashrc`에 넣는다. 108에 있는 것과 같은 내용이다.
   ```bash
   export ROS_DOMAIN_ID=108
   export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
   export FASTRTPS_DEFAULT_PROFILES_FILE="$HOME/.ros/fastdds_whitelist.xml"
   # 아래 두 개는 넣지 않는다 (있으면 지운다). 다른 PC를 못 찾게 된다
   # export ROS_LOCALHOST_ONLY=1
   # export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
   ```
   확인: `printenv | grep -E "ROS_|RMW|FASTRTPS"`
3. **whitelist에 자기 유선 IP를 넣는다.** 108의 파일을 복사한 뒤 `<address>`에 자기 IP를 넣는다.
   - 파일이 없거나 경로가 틀려도 Fast DDS는 기본 설정으로 동작한다. 하지만 PC마다 설정이 달라지므로 세 PC를 같은 방식으로 맞춘다.
4. **시계를 맞춘다.** `timedatectl`에서 `System clock synchronized: yes`인지 본다.
   - ROS 시간은 Isaac의 `/clock`을 쓰지만 로그와 DB 시각은 PC의 시계를 쓴다(추정). 시계가 어긋나면 PC끼리 로그를 맞춰 보기 어렵다.
5. **방화벽을 연다.** `sudo ufw status`가 active이면 허브 대역을 연다.
   ```bash
   sudo ufw allow from 10.10.0.0/24
   ```
   - 도메인 108의 DDS는 UDP 34400번대 포트를 쓴다(7400 + 250×108). 포트를 하나씩 열지 말고 대역 전체를 연다.

### PC1 (Isaac)

- Isaac Sim 5.1을 위 환경변수가 들어간 터미널에서 켠다. 108의 `~/.bashrc` 140번 줄 근처처럼 Isaac 내부 ROS 라이브러리도 `LD_LIBRARY_PATH`에 넣는다.
  - 확인: Isaac 프로세스 환경에 `ROS_DOMAIN_ID=108`이 있어야 한다.
  - `start_all.py`는 Isaac이 보고한 도메인을 그대로 따라간다. 그래서 **Isaac 쪽 도메인이 틀리면 PC2 전체가 그 틀린 도메인으로 켜진다.**
- VS Code 연동 확장(포트 8226)이 켜져 있어야 한다.
- **저장소를 둘 필요가 없다.** PC2의 코드 서버(8765)가 `isaac_sim/`과 필요한 `src/solvent` 일부를 묶어서 보낸다. Isaac은 그것을 `~/leak_response_run/<버전>`에 풀어서 쓴다.
- 지게차 시연(`--forklift`)에는 인터넷이 필요하다.

### PC2 (백엔드 + 비전)

```bash
git clone -b Final <저장소> ~/A_2_Rokey
cd ~/A_2_Rokey
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -y     # 처음 한 번
colcon build --symlink-install
```
- **저장소에 다른 파일을 두지 않는다.** 코드 서버는 `git ls-files -co --exclude-standard`로 파일을 고른다. 그래서 커밋되지 않은 수정과 새 파일도 그대로 Isaac에 간다. 시연 전에 `git status`가 깨끗한지 본다.
- 비전 노드(leak_detector, wrist_inspector)는 이 PC에서만 켜진다. 다른 PC에서 `vision.launch.py`를 따로 켜지 않는다.

---

## 2. 실행 순서

1. **PC1**: Isaac Sim을 켜고, 씬은 열지 않은 채 기다린다. 씬은 PC2가 보낸다.
2. **PC2**: 이전에 켠 것을 끈 뒤(아래 3장) 실행한다.
   ```bash
   python3 ~/A_2_Rokey/isaac_sim/tetete/start_all.py \
       --isaac <PC1_IP> --host <PC2_IP> --forklift --no-browser --leak-cause IBC_VALVE
   ```
   - `--forklift`를 빼면 `demo_final.usda`가 아니라 `ridgeback_m0609_navigation.usda`(지게차 없음)가 열린다.
   - `--host`에는 **PC2의 유선 IP**를 쓴다. 기본값은 10.10.0.7이다. 틀리면 Isaac이 코드를 받으러 엉뚱한 PC로 간다.
   - `--remote`는 쓰지 않는다. `2_run_remotely.py`에 10.10.0.7이 박혀 있어서 그 주소로만 동작한다.
   - "준비 끝" 줄이 나올 때까지 기다린다. 처음에는 몇 분 걸린다.
3. **PC3**: 브라우저에서 `http://<PC2_IP>:8000/#control`을 연다.
   - **PC3에서 프론트 서버를 따로 띄우지 않는다.** `frontend/js/config.js`는 rosbridge와 영상 주소를 `location.hostname`(페이지를 연 주소)으로 만든다. PC3에서 띄워 `localhost:8000`으로 열면 PC3의 9090과 8080으로 연결하려다 실패한다.
4. 끝낼 때는 PC2에서 Ctrl+C를 누른다. 다시 할 때도 PC2에서 같은 명령만 다시 실행한다. 씬과 로봇은 처음 상태로 돌아간다.
   - **Isaac에서 Stop/Play를 누르지 않는다.** 시간이 되돌아가면 `start_all`이 "Stop/Play를 눌러 시간이 되돌아갔다"며 멈춘다.

---

## 3. 충돌을 막는 점검표 (실행 직전에 매번)

| # | 확인할 것 | 명령 / 방법 | 정상 |
|---|---|---|---|
| 1 | PC2에 예전 실행이 남아 있지 않은가 | `ss -ltnp \| grep -E ':(9090\|8080\|8000\|8765) '` | 아무것도 없음. 남아 있으면 `start_all`이 "이미 켜져 있습니다"라며 멈춘다. 그 PID를 끈다 |
| 2 | PC1에서 `start_all`이나 ROS 노드가 돌지 않는가 | PC1에서 `pgrep -af ros2`, `pgrep -af start_all` | Isaac만. 108을 PC1로 쓰면 지금 108에서 도는 `start_all`(한 대 모드)을 먼저 끈다 |
| 3 | 도메인 108을 쓰는 다른 PC가 없는가 | PC2에서 `ros2 daemon stop; ros2 node list` | 노드 이름이 두 번 나오지 않음. `/task_manager`, `/leak_detector` 등이 하나씩만 있어야 한다 |
| 4 | `/clock`을 보내는 곳이 하나인가 | `ros2 topic info /clock` | `Publisher count: 1` (Isaac) |
| 5 | 팀원 PC가 PC1에 코드를 보내지 않는가 | 시연 중 팀원 VS Code의 Run Remotely와 `start_all`을 금지한다. 필요하면 다른 PC의 허브 선을 뺀다 | - |
| 6 | 세 PC가 같은 커밋인가 | PC2에서 `git log -1 --oneline`, `git status` | `Final` 최신, 수정 없음. (PC1은 PC2가 보낸 코드를 쓰므로 따로 맞출 필요가 없다) |
| 7 | 카메라가 네트워크를 넘어 들어오는가 | PC2에서 `ros2 topic hz /cctv/nw/image_raw`, `ros2 topic bw /cctv/nw/image_raw` | 값이 나옴. 4대 모두 확인한다 |
| 8 | 시뮬 속도 | `start_all` 출력의 "시뮬 속도" | 33% 이상. 낮으면 팔 동작이 시간 초과될 수 있다 |

`ros2 daemon`은 예전에 본 노드 목록을 들고 있을 수 있다. 3번은 `ros2 daemon stop` 다음에 본다.

---

## 4. 한 대일 때와 달라지는 위험

1. **카메라 대역폭**
   - 한 대에서는 영상이 PC 안에서 오갔다. 이제는 CCTV 4대(`/cctv/*/image_raw`)와 손목 `/rgb`, `/depth`의 원본 영상이 허브를 지나 PC2로 간다.
   - 허브가 100 Mbps이거나 와이파이를 거치면 영상이 끊긴다(추정). 그러면 비전이 오래된 영상을 받아 '신호 끊김'이 되거나, 배경 학습이 끝나지 않는다.
   - 7번 점검에서 `bw` 합계가 링크 속도의 절반을 넘으면, Isaac 쪽 `frameSkipCount`를 올리는 방안을 검토한다(`isaac_common/ros2_bridge.py`).
2. **QoS**
   - 영상은 `sensor_data`(best effort)로 나간다. 네트워크에서 잃어버린 장은 다시 보내지 않으므로, 손실이 많으면 hz가 떨어진다.
   - 웹 영상은 `config.js`의 `qos_profile=sensor_data` 덕분에 받을 수 있다. 이 값은 지우지 않는다.
3. **지연과 시간 초과**
   - 서비스와 액션의 타임아웃은 한 대 기준으로 맞춰져 있다. 네트워크 지연이 붙으면 경계에 걸리는 동작이 생길 수 있다(추정).
   - 첫 실행 로그 `~/leak_clean_videos/launch_*.log`(PC2)에서 timeout과 재시도 줄을 찾아본다.
4. **오래된 데이터 판정**
   - leak_detector의 로봇 가림(robot_mask)은 로봇 위치가 1초 넘게 안 오면 가림을 푼다. 배관 가림 위치는 Isaac 안의 `demo_pipe_visual`이 `/pipe_a`, `/pipe_b/robot_pose`로 보낸다.
   - 위치 토픽이 네트워크에서 늦어지면 로봇이나 배관 움직임을 누출로 볼 수 있다.
5. **Isaac 쪽 rclpy**
   - `demo_pipe_visual`은 Isaac 안에서 rclpy 노드(`demo_pipe_visual_<pid>`)를 만든다. Isaac 프로세스 환경의 도메인과 whitelist가 틀리면 배관 가림이 PC2에 오지 않는다.
   - 이때 A/B 배관을 연결하는 순간 가짜 누출이 날 수 있다. 12-18 run 7에서 겪었다.

---

## 5. 문제가 생겼을 때

| 증상 | 먼저 볼 것 |
|---|---|
| PC2에서 "Isaac(…:8226)에 연결하지 못했습니다" | PC1의 Isaac 확장 포트 8226, `--isaac` IP, 방화벽 |
| Isaac은 씬을 열었는데 PC2가 `/odom` 또는 `/clock`을 못 받음 | Isaac 프로세스의 `ROS_DOMAIN_ID`, `RMW_IMPLEMENTATION`, whitelist에 PC1 유선 IP가 있는지 |
| Isaac이 코드를 못 받음 ("start_all.py --remote를 먼저 켜세요") | `--host`가 PC2 유선 IP인지, PC2 방화벽 8765 |
| 웹은 열리는데 상태와 영상이 안 나옴 | 주소창이 `<PC2_IP>:8000`인지(`localhost` 아님), PC2 방화벽 9090/8080 |
| 노드 이름이 두 개씩 보임, 상태가 번갈아 바뀜 | 3장 2·3·5번. 같은 도메인의 다른 PC |
| 갑자기 가짜 누출이나 "운영자 정지"가 반복됨 | 누가 PC1에 Run Remotely를 보냈는지(3장 5번), 배관 가림이 오는지(`ros2 topic hz /pipe_a/robot_pose`) |

---

## 6. 아직 확인하지 않은 것

- 이 문서의 3대 구성은 **아직 실제로 돌려 보지 않았다.** 108 한 대(`--isaac 127.0.0.1`)에서만 성공했다.
- 배관 가림과 배관 충돌 끄기를 넣은 상태에서 누출 시나리오(S_2 누출 → 청소 → 재개)를 끝까지 돌리지 않았다. 누출 없는 전체 시연(run 10)은 성공했다.
- 팔 시뮬 시간 수정은 `Final`에 들어 있지 않다. 성우님의 `amr_control_node.py` 변경과 합친 뒤 시험해야 한다.
