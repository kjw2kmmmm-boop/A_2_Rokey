"""밸브 시험 씬: 탱크를 옮기면 회전축이 같이 옮겨지는지 (Isaac 없이)."""
import numpy as np
from valve_test_scene import moved_item

TOP = {'pivot_m': [6.5, 1.035, 1.224], 'axis': [0.0, 1.0, 0.0], 'sim': {'prim': 'x'}}


def test_axis_moves_with_the_tank():
    moved = moved_item(TOP, (6.5, 1.0, 180.0), (10.4, 6.0, 0.0))
    assert np.allclose(moved['pivot_m'], (10.4, 5.965, 1.224))
    assert np.allclose(moved['axis'], (0.0, -1.0, 0.0), atol=1e-9)
    assert TOP['pivot_m'] == [6.5, 1.035, 1.224]
    assert np.allclose(moved_item(TOP, (6.5, 1, 180), (6.5, 1, 180))['pivot_m'], TOP['pivot_m'])
