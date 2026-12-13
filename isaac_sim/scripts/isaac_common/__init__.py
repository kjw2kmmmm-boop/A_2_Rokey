"""
Isaac Sim 5.x 스크립트가 같이 쓰는 헬퍼 (Script Editor·standalone 공통).

  usd_utils           스테이지 얻기, prim 찾기·지우기, Gf ↔ numpy 행렬, 월드 자세, 색 재질, 기본 도형
  physics_utils       충돌·강체·질량, 물리 재질, 충돌 제외, 고정 관절 붙이기/떼기, 관절 드라이브 목표
  articulation_utils  로봇 관절 찾기(이름), 관절 프레임·한계 읽기, 장착 고정 관절 찾기, 강체 링크 경로
  grasp               GraspAttachment: 그리퍼·툴·포크로 물체 잡기/놓기 (고정 관절 + 충돌 제외)
  camera_utils        카메라 찾기, 월드 위치·회전·초점거리 읽기 → leak_detector.yaml 조각
  ros2_bridge         카메라 영상·/clock 을 ROS 2 로 내보내는 OmniGraph (edits 는 순수 함수)
  sim_loop            Play 보장, 매 프레임 콜백 (스테이지가 바뀌면 스스로 멈춤)
  transform_utils     4x4 자세·쿼터니언·회전 벡터 (numpy 만)
  app                 standalone 실행용 SimulationApp 시작 (다른 import 보다 먼저)

스크립트에서 이 패키지를 찾는 법: cctv_ros2_bridge.py 의 _add_isaac_scripts_to_path() 를 복사해 쓴다
(Script Editor 는 __file__ 이 없을 수 있어서 ISAAC_SCRIPTS_DIR 환경변수·기본 위치를 차례로 찾는다).

규칙
  - Isaac/pxr 모듈은 함수 안에서 import 한다: 일반 Python 에서도 이 패키지를 import·검사할 수 있게.
  - SimulationApp 을 쓰는 standalone 스크립트는 SimulationApp(...) 을 만든 '뒤에' 이 패키지 함수를 부른다.
  - ROS 노드 쪽(src/solvent)은 이 패키지를 import 하지 않는다 (AGENTS.md 11번).

사용 (이 폴더의 부모, 즉 isaac_sim/scripts 가 sys.path 에 있어야 한다)
  from isaac_common import usd_utils, physics_utils, sim_loop
"""
