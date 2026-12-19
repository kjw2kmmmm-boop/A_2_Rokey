# Yolo_Gara — 4대 CCTV 실시간 YOLO 검출 & IBC 수평 분사 토글 GUI 가이드

발표 자료 캡처 및 회색(`Gray`)·노란색(`Yellow`) 오염물 YOLO 검출 시연을 위해, **기존 통합 시나리오(`task_manager`, `leak_response`, `nav2` 등)를 전혀 건드리지 않고** 단독으로 띄울 수 있는 검증용 GUI와 스크립트 안내서입니다.

---

## 1. 주요 구성 파일

| 파일 | 역할 |
|---|---|
| `tools/yolo_cctv_gui.py` | **4대 CCTV 실시간 YOLO GUI** (검출 화면 + 상단 밸브 오탐 제외 필터 + 8기 IBC Gray/Yellow 분사 토글 + 스냅샷 저장) |
| `tools/verify_yolo_cctv.py` | CLI 단독 4대 CCTV 캡처 & YOLO 추론 스크립트 |
| `isaac_sim/scripts/verify_jet_spill_sim.py` | Isaac Sim 세션 레이어 기반 수평 포물선 분사(`Jet_Spill.usda`) + CCTV 브리지 제어 |
| `isaac_sim/assets/contamination/Viscous_Spill_Gray.usda` | 회색 오염물 머티리얼/색상 규격 참조 |
| `isaac_sim/assets/contamination/Viscous_Spill_Yellow.usda` | 노란색 오염물 머티리얼/색상 규격 참조 |

> **참고**: 학습 가중치(`*.pt`)는 `.gitignore`로 제외되어 있으므로, 실행 PC의 `<저장소 루트>/runs_gray_yellow/train_960_m_v1/weights/best.pt` 위치에 `best.pt` 파일을 복사해 두세요.

---

## 2. 사전 준비 (처음 한 번만)

시스템 ROS 2 Jazzy(`numpy 1.26`, `cv2 4.6`, `cv_bridge`)와 충돌하지 않도록 **`~/yolo_env` 격리 가상환경**을 만들어 `ultralytics`를 설치합니다.

```bash
python3 -m venv ~/yolo_env
~/yolo_env/bin/pip install --upgrade pip
~/yolo_env/bin/pip install ultralytics pillow
```

- `yolo_cctv_gui.py`는 `cv_bridge`를 쓰지 않고, 시스템 Python(`/usr/bin/python3`)으로 ROS 2 토픽만 받아 `/dev/shm/yolo_cctv_gui/`에 넘긴 뒤 `~/yolo_env`에서 YOLO 추론을 수행하므로 ROS 2 환경이 깨지지 않습니다.

---

## 3. 실행 방법 (발표 캡처 순서)

### ① Isaac Sim 5.1 실행 및 씬 열기
```bash
export ROS_DISTRO=jazzy
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export LD_LIBRARY_PATH=$LD_LIBRARY_PATH:$HOME/isaacsim/exts/isaacsim.ros2.bridge/jazzy/lib
~/isaacsim/isaac-sim.sh --enable isaacsim.code_editor.vscode --enable isaacsim.ros2.bridge
```
1. Isaac Sim 상단 `File → Open`에서 `<저장소 루트>/isaac_sim/scenes/demo_final.usda`를 엽니다.
2. *(주의: 작업 후 `Ctrl+S`로 씬 원본을 덮어쓰지 마세요.)*

### ② 4대 CCTV YOLO + 분사 토글 GUI 실행
새 터미널을 열고 아래 명령어를 실행합니다 (Isaac Sim의 `ROS_DOMAIN_ID`를 자동으로 감지하며, `8226` 포트로 연결해 CCTV 브리지와 Play까지 자동으로 켭니다):

```bash
cd <저장소 루트>
~/yolo_env/bin/python tools/yolo_cctv_gui.py
```

---

## 4. GUI 사용법

- **왼쪽 2×2 화면 (`CCTV_NW`, `CCTV_NE`, `CCTV_SW`, `CCTV_SE`)**
  - 실시간 CCTV 영상 위에 `best.pt` (`imgsz=960`) 바운딩 박스, 세그멘테이션 마스크, 클래스명(`gray_spill`, `yellow_spill`), confidence가 표시됩니다.
- **오른쪽 제어 패널**
  - **YOLO 실시간 추론 (best.pt)**: 추론 ON/OFF 토글
  - **IBC 상단 밸브 오탐 제외 필터**: IBC 상단 밸브 뚜껑에서 발생하는 오탐을 제외 (`Excl:N`으로 제외 수 표시)
  - **제외 영역(보라색 박스) 화면 표시**: 어느 영역이 예외처리되는지 보라색 반투명 박스로 시각화 ON/OFF
  - **Conf 슬라이더**: 최소 confidence 임계값 조절 (기본 `0.25`)
  - **IBC 밸브 수평 분사 토글 (`North_1~4`, `South_1~4`)**:
    - 원하는 탱크의 **`Gray`** 또는 **`Yellow`** 버튼을 누르면 해당 IBC 하단 노즐에서 수평 포물선으로 분사되어 바닥 타원(`0.40m × 1.00m`)으로 퍼집니다 (약 18초 뒤 자동 정지 후 웅덩이 유지).
    - 다시 누르면 해당 탱크의 오염물이 바닥 잔여물 없이 즉시 지워집니다.
  - **전체 분사 끄기 (Clear All)**: 모든 테스트 오염물 즉시 제거
  - **Isaac 재연결 / CCTV 켜기**: `demo_final.usda`를 다시 열었을 때 한 번 눌러 재연결
  - **현재 4분할 스냅샷 저장**: 발표 자료용 현재 4분할 화면을 `~/yolo_jet_eval_results/gui_snap_*.jpg`에 저장

---

## 5. 문제 해결 (Troubleshooting)

- **GUI에 `CCTV 영상 수신 대기 중...`만 계속 뜰 때**
  1. Isaac Sim에서 `isaacsim.code_editor.vscode`(포트 `8226`)와 `isaacsim.ros2.bridge` 확장이 켜져 있는지 확인하세요.
  2. GUI 오른쪽 아래 **`Isaac 재연결 / CCTV 켜기`** 버튼을 누르세요.
- **로봇/메인 시나리오에 영향이 있나요?**
  - 없습니다. 모든 분사는 메모리상의 `Session Layer`에서만 동작하며, 기존 시나리오 파일은 수정되지 않았습니다.
