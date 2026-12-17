# demo_sequence ROS mock 시험 도구 (시험 전용, synthetic)

`demo_sequence_mock.launch.py` 에 없는 인터페이스를 채워 시연 한 판을 ROS 수준에서 끝까지 돌린다. 물리 결과가 아니다.

- `mock_shims.py`: `/facility/operation_isaac` → `/facility/operation` 전달, `/amr_control/open_valve`·`navigate_to_pose` 3 s 뒤 성공, `/lift/robot_pose` 를 끝난 지게차 단계로 합성
- `operator.py`: `/demo_sequence/start` → 첫 `close_valve` 실행 순간 `/leak_scenario/inject` (S_3) → 청소 DONE 뒤 `/task_manager/approve_recovery`
- `run.sh [회차이름]`: 저장소 루트에서 빌드 후 실행. `ROS_DOMAIN_ID=109`, `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` (다른 PC 와 섞이지 않음). 결과는 `$OUT/<회차>/` (기본 /tmp/demo_ros_mock). `NOSHIM=1` 이면 보조 노드 없이 시작 전 점검(거부)만 본다.
