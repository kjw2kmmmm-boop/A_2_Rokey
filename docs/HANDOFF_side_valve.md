# 인수인계: 새 IBC 에셋 + 옆에서 밸브 잠그기

작성 2026-12-17, 브랜치 `shin_cleaning` (마지막 커밋 `71af4b8`). 이어받는 Claude 가 먼저 읽는 문서다.
규칙은 `AGENTS.md`, 구조는 `README.md` 에 있다.

## 0. 먼저 알 것

- **새 IBC 에셋은 아직 없다.** 나중에 팀에서 받는다. 이 문서의 치수는 모두 **지금(옛) 에셋** 값이다. 새 치수를 추측해서 넣지 않는다.
- **지금까지의 작업은 대부분 커밋되지 않았다.** `git checkout`, `git restore`, `git stash`, `git reset`, `git clean` 을 쓰면 사라진다. 새 에셋을 받으려고 `git pull` 하기 전에도 사용자에게 먼저 커밋할지 묻는다.
- 커밋과 push 는 사용자가 직접 한다.

## 1. 할 일 (사용자 요청)

1. IBC 에셋이 바뀐다: **철창을 없애고, 아래 밸브를 조금 앞으로 뺀다.**
2. 그에 맞춰 누출 에셋과 누출이 나오는 방식도 조금 바꾼다. (구체적인 방식은 아직 못 들었다)
3. 로봇이 **누출을 밟지 않는 자리에서, 탱크의 왼쪽이나 오른쪽 옆에서** 아래 밸브를 잠근다.
4. **지금 방식(정면에서 잠그기)은 그대로 두고**, 옆에서 잠그는 방식을 **추가**한다.

왜 필요한가: 지금 정지점은 누출 위다. 북쪽 2번 탱크 기준 로봇 중심은 (4.93, 4.57), 몸체 앞끝은 y = 4.57 + 0.466 ≈ 5.04 다.
누출 중심은 (4.8, 5.0) 이라 지름 0.8 m 누출(y 4.6~5.4)이면 몸체가 그 위에 걸친다.

## 2. 지금 전체 흐름

누출 발생 → 공급 차단·정지 확인 → **아래 밸브 앞으로 이동 → 잠금 → 1.05 m 후진** → 누출 앞으로 이동 → 손목 카메라 확인 → 거리 맞춤 → 청소 → 재확인 → 남았으면 반복 → 완료

| 단계 | 파일 |
|---|---|
| 순서 판단 (ROS 없음) | `src/solvent/solvent/task_manager/leak_response_flow.py` |
| 순서 실행 (액션 호출) | `src/solvent/solvent/task_manager/leak_response_node.py` |
| 밸브 잠금 액션 | `src/solvent/solvent/arm/amr_control_node.py` (`_execute` → `_navigate` → `_locate_handle` → `_plan` → `_run_plan` → `_verify` → `_back_away`) |
| 밸브 경로 계산 (ROS 없음) | `src/solvent/solvent/arm/valve_operate_plan.py` (`load_operate_specs`, `plan_operate`, `plan_views`, `_hand_frame`), IK 는 `arm/m0609_closed_ik.py` |
| 빨간 손잡이 찾기 | `src/solvent/solvent/vision/valve_handle_detector.py` |
| 밸브 위치·정지점·탱크 모양 | `src/solvent/config/valves.yaml` |
| 밸브 동작 파라미터 | `src/solvent/config/amr_control.yaml` |
| Isaac 누출 생성 | `isaac_sim/scripts/leak_scenario.py` (`_spawn`, `_fill`, `_open_valve`, `_check_valve`, `_freeze`) |
| Isaac 밸브 관절 | `isaac_sim/scripts/valve_sim_setup.py`(팀원 파일), `valve_turn.py` |
| Isaac 차체 고정 | `isaac_sim/scripts/base_brake.py` (팔이 밀 때 차체가 미끄러지는 것을 막음) |
| 누출 위치 | `src/solvent/config/leak_scenario.yaml` (`spill_x_m`, `spill_y_m`) |

## 3. 지금 치수 (옛 에셋)

map 기준은 m, 탱크 기준은 원점이 탱크 가운데 바닥이고 앞면이 -y 다.

| 항목 | 값 |
|---|---|
| 북쪽 탱크 1~4 중심 | x = 3.1, 4.8, 6.5, 8.2 / y = 6.0 / 방향 0°, 앞면은 y = 5.5 |
| 남쪽 탱크 1~4 중심 | 같은 x / y = 1.0 / 방향 180°, 앞면은 y = 1.5 |
| 탱크 폭, 탱크 사이 틈 | 1.2 m, 약 0.5 m |
| 로봇 몸체 | 앞뒤 0.932 m, 좌우 0.79 m → **탱크 사이 틈에는 못 들어간다** |
| 아래 밸브 축 (탱크 기준) | (0, -0.449, 0.364), 세로 축 |
| 아래 손잡이 중심 / 잡는 점 | (0.034, -0.449, 0.364) / (0.072, -0.449, 0.364) |
| 손잡이 크기 | 0.093 × 0.018 × 0.013, 빨간색 |
| 각도 | **0° = 잠김, 90° = 열림** (레버를 로봇 쪽으로 돌리면 열림) |
| 정지점 (북쪽) | 탱크 x + 0.13, y = 4.57, yaw 90° |
| 팔 받침 위치 | base_link 앞 0.3, 높이 0.716 |
| 누출 중심 | 탱크 x / y = 5.0(북), 2.0(남), 지름 0.1~0.8 |

## 4. 새 에셋을 받으면 바꿀 것

에셋 파일 자체는 고치지 않고, 우리 설정을 에셋에 맞춘다 (사용자 지시).

1. 에셋에서 확인: 밸브 축 위치, 손잡이 중심·크기·색, 0° 자세가 잠김인지, 회전 방향, 손잡이 prim 이름(지금 `BottomHandle/Lever`, `Stem`), 밸브 몸통 크기, 팔레트 크기. 옛 값은 `isaac_sim/assets/solvent_facility/assets/ibc/ibc_pallet_preview.usda` 와 `assets/ibc_tank.usda` 에서 나왔다.
2. `valves.yaml`
   - `operate.tank_boxes_m`: **앞 철망 상자 3개를 지우고**, 아래 밸브 몸통 상자를 새 위치로. 통은 철망 없이도 남는다.
   - `operate.low`: `lever_center_m`, `grip_m`, `lever_size_m`, 필요하면 `hands_deg`
   - 아래 밸브 8개(`IBC_North_1_Outlet` ~ `IBC_South_4_Outlet`)의 `pivot_m`, `axis`, `stop`, `sim.prim`, `sim.parts`
3. `leak_scenario.yaml` 의 `spill_y_m`: 밸브가 앞으로 나오면 새는 자리도 앞으로 간다. 누출이 통로 쪽으로 나오므로 로봇이 지나갈 폭이 남는지 본다.
4. 치수를 그대로 적은 테스트: `src/solvent/test/valve_scene.py`, `fake_valve_robot.py`, `test_valve_operate.py`, `test_valve_node.py`, `test_valve_close_plan.py`
5. 철창이 없어지면 CCTV 결함 감지 쪽(`isaac_sim/scripts/ibc_defect_*.py`)도 영향을 받을 수 있다. 철창이 있는 영상으로 만든 학습 데이터도 확인한다.

## 5. 옆에서 잠그기: 제안 설계 (아직 구현 안 함)

사용자가 정한 것은 "옆에서, 누출을 안 밟고, 기존 방식은 유지" 까지다. 아래는 제안이다.

- **고르는 방법**: `amr_control.yaml` 에 `valve_approach: front | side` 를 추가하고 기본값은 `front`. `front` 일 때는 지금과 똑같이 동작해야 한다.
- **정지점**: `valves.yaml` 의 각 아래 밸브에 `side_stops`(왼쪽, 오른쪽)를 **추가**한다. `stop` 은 그대로 둔다.
- **"옆"의 뜻**: 탱크 사이에는 못 들어가므로, 탱크 앞 통로에서 왼쪽이나 오른쪽으로 비켜 서는 자리다. 탱크 양 끝(1번, 4번)은 바깥쪽이 벽이나 다른 설비에 막히는지 확인한다.
- **비켜 설 거리**: 로봇이 탱크를 바라본다면(yaw 90°) 옆으로 최소 `누출 반지름 + 0.395 + 여유`. 지름 0.8 m 면 약 0.80 m + 여유다. 비스듬히 서면 달라진다.
- **팔이 닿는지가 핵심**: 멀리 비켜 설수록 손잡이까지 멀어진다. 정지점 후보 (x, y, yaw) 를 격자로 놓고 `plan_operate` 와 `plan_views` 가 둘 다 되는 자리만 고른다. 주차 오차(몇 cm, 몇 도)를 줘도 되는지 같이 본다. **아직 계산해 보지 않았다.**
- **손 방향**: `hands_deg` 의 옆 각은 탱크 정면 기준이다. 옆에서 오면 왼쪽·오른쪽 각각 새 후보가 필요할 수 있다. 같은 값을 좌우 뒤집어 쓰면 되는지 확인한다. 손잡이가 한쪽(+x)으로 뻗어 있어 좌우가 대칭이 아니다.
- **좌우 고르기**: CCTV 누출 범위와 몸체가 겹치지 않고, 로봇이 갈 수 있는 쪽. 둘 다 안 되면 정면으로 갈지, 실패로 끝낼지는 사용자에게 묻는다(안전 동작).
- **가는 길**: `_navigate` 는 Nav2 에 목표만 보낸다. 이때 **누출을 피해 가라는 정보는 주지 않는다.** 정지점이 누출 밖이어도 가는 길에 밟을 수 있다. nav 폴더는 못 고치므로 통로 가운데 경유점을 먼저 보내는 방법 등을 검토한다.
- **누출 범위 전달**: `CloseValve` 액션 목표에는 누출 범위가 없다. 팀원 인터페이스라 바꾸려면 먼저 묻는다. `amr_control_node` 가 누출 감지 토픽을 직접 구독하면 액션을 안 바꿔도 된다.
- **잠근 뒤**: `_back_away` 는 정지점에서 바라보는 방향의 반대로 물러난다. 옆 정지점에서도 누출을 밟지 않고 통로에 멈추는지 확인한다.

### 누출 쪽

- 지금은 `contamination/spill_live.py` 로 방울이 떨어져 퍼진다. 화면 버튼은 "서서히 발생" 과 "한 번에 발생"(severity `Instant`, `_fill`) 두 가지다.
- 누출이 나면 그 탱크의 아래 밸브가 열리고, 밸브가 잠기면 누출이 멈춘다. 새 방식에서도 이 연결은 유지한다.
- 큰 누출은 `clean_depth_m`(0.40 m) 씩 로봇 쪽부터 나눠 닦는다.

## 6. 건드리면 안 되는 것 (사용자 지시)

- **nav 폴더와 Nav2 설정**: 우리 것이 아니다.
- **에셋 파일**: 최신 것을 받아서 쓰기만 한다.
- 팀원 파일은 고치기 전에 묻는다: `isaac_sim/scripts/valve_sim_setup.py`, `task_manager_core.py`, `task_manager_node.py`, `m0609_kinematics.py`, `CloseValve.action`
- Isaac 씬은 저장(Ctrl+S)하지 않는다.
- 읽기와 치명적이지 않은 작업은 묻지 않고 진행한다. 답변과 질문은 짧은 한국어로 한다. 토큰을 아낀다.

## 7. 이미 겪은 문제 (다시 하지 말 것)

- Isaac 에서 Play 전에 손잡이를 돌려 두면 0° 로 돌아간다 → Play 뒤에 관절 드라이브로 연다 (`valve_turn.py`).
- 카메라에는 손잡이의 절반만 빨갛게 보인다 → 깊이로 나머지를 이어 붙인다 (`_grow_by_depth`).
- `/facility/tank_state` 를 믿었더니 엉뚱한 주입 작업장으로 갔다 → 아래 밸브는 항상 보관 칸으로 간다.
- 팔이 밀면 차체가 미끄러져 밸브가 덜 돌아갔다 → `base_brake.py`.
- 밸브를 잠그는 동안 누출이 커져 이동이 거절됐다 → 잠그는 동안 범위를 갱신하고, 그래도 거절되면 0.30 m 물러나 다시 찍는다 (`BACK_OFF`).
- 여러 덩어리 누출을 나눠 자르다 `leak_response` 노드가 죽었다 → `cleanable()` 에서 고침.

## 8. 지금 상태

| 항목 | 상태 |
|---|---|
| 정면에서 아래 밸브 잠그기, 잠근 뒤 후진 | Isaac 에서 성공 |
| 누출 대응 테스트 | `test_leak_response_flow.py` 39개 통과 |
| `BACK_OFF`, `cleanable()` 수정 | 테스트만 통과, **Isaac 미확인** |
| "한 번에 발생" 버튼 | **화면에서 미확인** (이 PC 에 node 가 없어 JS 문법 검사도 못 함) |
| 밸브 잠금 → 청소 → 완료 전체 | 이 변경 뒤 **끝까지 성공한 적 없음** |
| 옆에서 잠그기 | **시작 안 함** |

주입 A·B, 북쪽 4번, 남쪽 4번의 누출은 잠글 밸브가 정해지지 않아 운영자 확인 대기로 간다.
`isaac_sim/scripts/tests` 는 이 작업 전부터 10개쯤 실패하고, 최신 IBC 에셋 때문에 2개가 더 실패한다(`test_ibc_cctv_defects`, `test_ibc_defect_math`).

## 9. 실행과 시험

```bash
# 테스트 (Isaac 없이)
cd ~/a2_merge/src/solvent
source /opt/ros/jazzy/setup.bash && source ~/a2_merge/install/setup.bash
python3 -m pytest test/test_valve_operate.py test/test_valve_node.py test/test_valve_close_plan.py test/test_leak_response_flow.py -q

# 밸브만 시험: 로봇을 정지점에 바로 세운다 (주행 없음)
python3 ~/a2_merge/isaac_sim/tetete/valve_test.py leak --fake       # Isaac 없이
python3 ~/a2_merge/isaac_sim/tetete/valve_test.py leak --tank N_2   # Isaac

# 전체: 코드를 고쳤으면 Ctrl+C 로 끄고 다시 켠 뒤, 브라우저에서 Ctrl+Shift+R
cd ~/a2_merge && python3 isaac_sim/tetete/start_all.py
```

`valve_test.py` 와 `start_all.py` 는 같은 포트를 쓰므로 동시에 켜지 않는다.
실패하면 `~/.ros/log/latest/launch.log` 와 `~/.ros/log/` 의 최근 `python3_*.log` 를 본다.

## 10. 진행 순서

1. 새 에셋이 왔는지 확인한다. 없으면 치수 작업은 하지 않고, 기다릴지 옛 치수로 5번 설계를 먼저 만들지 사용자에게 묻는다.
2. 새 치수를 `valves.yaml` 에 넣고 **정면 방식이 여전히 되는지** 먼저 확인한다.
3. 옆 정지점을 계산으로 찾는다. 닿는 자리가 없으면 거기서 멈추고 사용자에게 알린다.
4. `valve_approach: side` 를 구현하고 테스트를 추가한다.
5. `valve_test.py` 로 밸브만 시험하고, 그다음 `start_all.py` 로 전체를 시험한다.

사용자에게 물을 것: 누출이 어떻게 나오게 바꿀지, 옆자리가 둘 다 막혔을 때 어떻게 할지.
