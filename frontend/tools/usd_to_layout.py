"""Isaac Sim 시설 USD(usda 텍스트)에서 2D 지도용 선·위치를 뽑아 js/facility_layout.js 로 만든다.

사용 (저장소 루트에서):
    B=origin/assets/solvent-facility-v1:isaac_sim/assets/solvent_facility
    git show $B/assets/floor_markings.usda > /tmp/fm.usda
    git show $B/solvent_floor_scene.usda > /tmp/scene.usda
    python3 frontend/tools/usd_to_layout.py /tmp/fm.usda /tmp/scene.usda > frontend/js/facility_layout.js

씬이 바뀌면 다시 실행한다. 표준 라이브러리만 쓴다.
"""
import json
import math
import re
import sys

# 바닥 표시 색(displayColor) → 지도에서의 종류
COLOR_KIND = {
    '0.95, 0.67, 0.06': 'zone',      # 노란 구역 외곽선
    '0.72, 0.79, 0.8': 'storage',    # 회색 저장 위치 외곽선
    '0.23, 0.67, 0.78': 'waste',     # 하늘색 폐기물 처리 구역
    '0.9, 0.56, 0.035': 'route',     # 주황 이동선(파선)
}
CUBE_RE = re.compile(r'def Cube "(\w+)"\s*\{(.*?)\}', re.S)


def vec(body: str, op: str) -> list[float] | None:
    """prim 본문에서 xformOp:<op> 값 (x, y, z) 을 읽는다. 없으면 None."""
    m = re.search(rf'xformOp:{op} = \(([^)]*)\)', body)
    return [float(v) for v in m.group(1).split(',')] if m else None


def floor_segments(text: str) -> dict[str, list[list[float]]]:
    """바닥 표시 Cube 를 선분 [x1, y1, x2, y2] (m, map 프레임) 으로 바꾼다."""
    out: dict[str, list[list[float]]] = {k: [] for k in COLOR_KIND.values()}
    for _name, body in CUBE_RE.findall(text):
        color = re.search(r'displayColor = \[\(([^)]*)\)\]', body)
        kind = COLOR_KIND.get(color.group(1).strip()) if color else None
        t, s = vec(body, 'translate'), vec(body, 'scale')
        if not kind or not t or not s:
            continue
        rot = re.search(r'xformOp:rotateZ = (-?[\d.]+)', body)
        a = math.radians(float(rot.group(1))) if rot else 0.0
        half = s[0] / 2
        dx, dy = half * math.cos(a), half * math.sin(a)
        out[kind].append([round(t[0] - dx, 3), round(t[1] - dy, 3), round(t[0] + dx, 3), round(t[1] + dy, 3)])
    return out


def scene_points(text: str, group: str) -> list[dict]:
    """씬에서 group 아래 Xform 들의 이름과 (x, y) 위치."""
    start = text.find(f'"{group}"')
    if start < 0:
        return []
    block = text[start:]
    end = re.search(r'\n    def ', block[1:])
    block = block[: end.start() + 1] if end else block
    pts = []
    # 형식: def Xform "이름" ( references ... ) { xformOp ... }
    for name, body in re.findall(r'def Xform "(\w+)"\s*\(.*?\)\s*\{(.*?)\n        \}', block, re.S):
        t = vec(body, 'translate')
        if t:
            pts.append({'name': name, 'x': round(t[0], 3), 'y': round(t[1], 3)})
    return pts


def pipe_segments(text: str) -> list[list[float]]:
    """Pipes 아래 수평 직관(Segment_*)을 선분 [x1, y1, x2, y2] 로 바꾼다. 직관 에셋은 x 방향 1 m 기준."""
    start = text.find('def "Pipes"')
    end = text.find('def "Valves"')
    if start < 0 or end < 0:
        return []
    segs = []
    for _name, body in re.findall(r'def Xform "(Segment_\w+)"\s*\(.*?\)\s*\{(.*?)\n            \}', text[start:end], re.S):
        t, s = vec(body, 'translate'), vec(body, 'scale')
        if not t or not s or 'rotateY' in body:
            continue
        rot = re.search(r'xformOp:rotateZ = (-?[\d.]+)', body)
        a = math.radians(float(rot.group(1))) if rot else 0.0
        half = s[0] / 2
        dx, dy = half * math.cos(a), half * math.sin(a)
        segs.append([round(t[0] - dx, 3), round(t[1] - dy, 3), round(t[0] + dx, 3), round(t[1] + dy, 3)])
    return segs


def storage_bays(segments: list[list[float]], height_m: float, tol_m: float = 0.05) -> list[dict]:
    """회색 저장 위치 선분을 맞닿는 것끼리 묶어 사각형으로 만든다.

    이름은 북쪽(위) 줄 왼쪽부터 N1, N2..., 남쪽 줄 S1, S2... (임시 이름, 팀과 맞출 것)
    """
    boxes = [[min(a[0], a[2]), min(a[1], a[3]), max(a[0], a[2]), max(a[1], a[3])] for a in segments]
    merged = True
    while merged:
        merged = False
        for i in range(len(boxes)):
            for j in range(i + 1, len(boxes)):
                a, b = boxes[i], boxes[j]
                if a[0] - tol_m <= b[2] and b[0] - tol_m <= a[2] and a[1] - tol_m <= b[3] and b[1] - tol_m <= a[3]:
                    boxes[i] = [min(a[0], b[0]), min(a[1], b[1]), max(a[2], b[2]), max(a[3], b[3])]
                    boxes.pop(j)
                    merged = True
                    break
            if merged:
                break
    bays = []
    for row, prefix in ((lambda b: (b[1] + b[3]) / 2 > height_m / 2, 'N'), (lambda b: (b[1] + b[3]) / 2 <= height_m / 2, 'S')):
        for i, b in enumerate(sorted((b for b in boxes if row(b)), key=lambda b: b[0]), start=1):
            bays.append({'id': f'{prefix}{i}', 'x': round(b[0], 3), 'y': round(b[1], 3),
                         'width': round(b[2] - b[0], 3), 'height': round(b[3] - b[1], 3)})
    return bays


def robot_waiting(text: str) -> dict | None:
    """로봇 대기 구역(2 x 2 m, 씬 README) 의 중심과 크기."""
    m = re.search(r'def Xform "RobotWaitingZone".*?xformOp:translate = \(([^)]*)\)', text, re.S)
    if not m:
        return None
    x, y, _z = (float(v) for v in m.group(1).split(','))
    return {'x': x, 'y': y, 'width': 2.0, 'height': 2.0}


def main() -> None:
    """usda 두 개를 읽어 facility_layout.js 내용을 표준 출력으로 낸다."""
    floor = open(sys.argv[1], encoding='utf-8').read()
    scene = open(sys.argv[2], encoding='utf-8').read()
    segments = floor_segments(floor)
    layout = {
        'size': {'width': 12.0, 'height': 7.0},  # 바닥 12 x 7 m (씬 README)
        'door': {'x': 0.0, 'y': 3.5, 'width': 2.5},  # 서쪽 출입구 중심, 폭 m
        'robotWaiting': robot_waiting(scene),
        'segments': segments,
        'bays': storage_bays(segments['storage'], 7.0),
        'pipes': pipe_segments(scene),
        'valves': scene_points(scene, 'Valves'),
        'safety': scene_points(scene, 'SafetyEquipment'),
    }
    print('// 자동 생성 파일 — 직접 고치지 말고 tools/usd_to_layout.py 로 다시 만든다.')
    print('// 출처: origin/assets/solvent-facility-v1 의 floor_markings.usda, solvent_floor_scene.usda (단위 m, map 프레임)')
    print(f'export const FACILITY_LAYOUT = {json.dumps(layout, ensure_ascii=False)};')


if __name__ == '__main__':
    main()
