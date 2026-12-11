"""Check observed LiDAR metadata mismatch without ROS."""
import pytest
from solvent.nav.scan_geometry import corrected_angle_max


def test_measured_scan() -> None:
    """Preserve the measured increment and correct the last angle."""
    result = corrected_angle_max(-3.1415927410125732, 3.135702133178711,
                                 0.005890486296266317, 1066)
    assert result == pytest.approx(3.1317751645110548)


def test_valid_scan() -> None:
    """Do not alter a valid scan."""
    assert corrected_angle_max(-1, 1, 0.5, 5) == 1


@pytest.mark.parametrize('args', [(0, 1, 0.1, 2), (0, 1, 0, 10),
                                  (0, float('nan'), 0.1, 10)])
def test_invalid_scan(args: tuple) -> None:
    """Reject unsupported geometries."""
    with pytest.raises(ValueError):
        corrected_angle_max(*args)
