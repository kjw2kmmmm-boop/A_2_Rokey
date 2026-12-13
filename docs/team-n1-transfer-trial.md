# 팀 씬 N_1 → A 단건 ROS 시험

대상은 팀의 `origin/ASSET/2026-12-12` 씬과 지게차 구동 코드다. N_1은 (3.1, 6.0) m, A는 (10.4, 6.0) m이며 좌표계는 `isaac_usd_world`다. 시험 파라미터가 켜질 때만 팀 좌표 파일을 사용한다.

Task의 기존 `/lift/step` 액션으로 N_1 접근, 픽업 정렬, 포크 삽입, 인양, A 이동, 하역 정렬, 하강, 포크 인출을 차례로 실행한다. A에 N_1 배치가 관측되고 포크 인출 결과가 돌아오면 `COMPLETED`에서 끝난다. 주입이나 반출 작업은 생성하지 않는다. 좌표는 시험 YAML에서 읽으며 DB는 사용하지 않는다.

## 준비와 실행

1. 팀 브랜치의 별도 복사본에서 `isaac_sim/scenes/forklift_navigation_review.usda`를 Isaac Sim 5.1로 연다. 팀 씬의 구역을 비우고 Play를 켠다. 팀 씬의 A/B 배관은 `PipePose=Folded`여야 하며 공급과 마스터 로봇은 없는 단건 환경이다.
2. 팀과 Task 실행 ID를 맞춘다. 아래 예제는 `team-n1`을 사용한다. Task와 브리지를 ROS Jazzy 환경의 서로 다른 터미널에서 시작한다.

```bash
ros2 run solvent task_manager --ros-args -p use_sim_time:=true \
  -p n1_delivery_trial:=true -p run_id:=team-n1

python3 -m solvent.facility.isaac_bridge_node --ros-args \
  -p use_sim_time:=true -p n1_delivery_trial:=true
```

Isaac Script Editor에서 현재 통합 저장소와 팀 씬을 연 별도 복사본 경로를 지정한다. Isaac 내장 ROS 2 Python을 사용한다.

```python
import sys
import rclpy

repo = "/home/sohojin/cobot3_ws/A_2_Rokey"
team_checkout = "/경로/팀-시험-씬-복사본"
sys.path[:0] = [repo, repo + "/src/solvent"]
from isaac_sim.scripts.team_n1_transfer import attach_team_n1_trial

if not rclpy.ok():
    rclpy.init()
trial_node = rclpy.create_node("team_n1_transfer")
trial = attach_team_n1_trial(trial_node, team_checkout, run_id="team-n1")
```

상태가 들어온 뒤 `ros2 service call /task_manager/start std_srvs/srv/Trigger '{}'`를 실행한다. `/lift/status`와 `/facility/tank_state`에서 적재와 하역 상태를 확인한다. 종료는 Script Editor에서 `trial.close()`와 `trial_node.destroy_node()`를 호출한다. 팀 씬이나 자산을 저장하는 단계는 없다.

## 확인 범위

로컬 시험에 실제 ROS Jazzy Task와 ROS 브리지를 사용하고 Isaac 지게차 관측·구동은 대역으로 실행했다. 두 좌표의 여덟 단계와 완료 후 추가 명령 억제를 확인했다. Isaac에서 실제 바퀴 주행과 물리 하역은 미검증이다. 단건 접점은 팀 좌표 경로를 사용한다.
