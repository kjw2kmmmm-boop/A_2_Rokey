"""밸브 이동 중 지도 오염 상자와 회전한 차체 사각형의 겹침 검사 (m, rad)."""
from solvent.nav.rectangular_footprint import clear_boxes


def clear_motion(start, end, regions, body_half_m, margin_m):
    return clear_boxes(start, end, regions, body_half_m, margin_m)
