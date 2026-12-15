#!/usr/bin/env python3
"""
Isaac Sim 이 켜진 PC 한 대에서 누출 대응 전체를 켠다 (start_all.py --isaac 127.0.0.1 과 같다).

    python3 ~/A_2_Rokey/isaac_sim/tetete/start_local.py

먼저 할 것 (처음 한 번):
  1) 저장소 루트에서 colcon build --symlink-install
  2) Isaac Sim 5.1 을 켜고 Window → Extensions 에서 isaacsim.code_editor.vscode 를 켠다 (포트 8226)
그 뒤에는 Isaac Sim 을 켜 두고 이 파일만 실행한다. 끝낼 때는 Ctrl+C.
--no-browser 처럼 start_all.py 의 다른 옵션도 그대로 붙일 수 있다.
"""
from pathlib import Path
import runpy
import sys

sys.argv = [sys.argv[0], '--isaac', '127.0.0.1', *sys.argv[1:]]
runpy.run_path(str(Path(__file__).resolve().parent / 'start_all.py'), run_name='__main__')
