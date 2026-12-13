"""
Pure IBC fill math for the PKG-04 mock facility (no ROS, no Isaac).

Values follow IMPLEMENTATION_TASKS T04: target 900 L in 90 s and
0 L = 60 kg / 900 L = 1032 kg. These are mock-model constants only;
they are not a safety policy and not a measured physical property.
"""
import math

MAX_TANK_VOLUME_L = 900.0
DEFAULT_TARGET_VOLUME_L = 900.0
DEFAULT_FILL_DURATION_SEC = 90.0
DEFAULT_FILL_RATE_LPS = DEFAULT_TARGET_VOLUME_L / DEFAULT_FILL_DURATION_SEC
EMPTY_TANK_MASS_KG = 60.0
FULL_TANK_MASS_KG = 1032.0
LIQUID_MASS_PER_LITER_KG = (
    (FULL_TANK_MASS_KG - EMPTY_TANK_MASS_KG) / MAX_TANK_VOLUME_L)


def is_finite_number(value: object) -> bool:
    """Return True for a real finite int/float (bool excluded)."""
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return False
    try:
        return math.isfinite(value)
    except OverflowError:
        return False


def validate_volume_l(volume_l: float) -> float:
    """
    Validate a tank volume.

    :param volume_l: volume in liters, must be within [0, 900].
    :return: the volume as float.
    :raises ValueError: if not finite or out of range.
    """
    if not is_finite_number(volume_l):
        raise ValueError(f'volume_l must be a finite number: {volume_l!r}')
    if volume_l < 0.0 or volume_l > MAX_TANK_VOLUME_L:
        raise ValueError(
            f'volume_l must be within [0, {MAX_TANK_VOLUME_L}]: {volume_l}')
    return float(volume_l)


def mass_from_volume_kg(volume_l: float) -> float:
    """
    Return total IBC mass for a liquid volume (linear model).

    :param volume_l: liquid volume in liters, [0, 900].
    :return: total mass in kg, 60 kg at 0 L to 1032 kg at 900 L.
    :raises ValueError: if volume is invalid.
    """
    volume_l = validate_volume_l(volume_l)
    return EMPTY_TANK_MASS_KG + LIQUID_MASS_PER_LITER_KG * volume_l


def advance_volume_l(volume_l: float, target_l: float, rate_lps: float,
                     dt_sec: float) -> float:
    """
    Advance a fill deterministically and never pass the target.

    :param volume_l: current volume in liters.
    :param target_l: target volume in liters, [0, 900].
    :param rate_lps: fill rate in liters per second, > 0.
    :param dt_sec: virtual elapsed time in seconds, >= 0.
    :return: new volume in liters, clamped to target_l.
    :raises ValueError: on invalid inputs.
    """
    volume_l = validate_volume_l(volume_l)
    target_l = validate_volume_l(target_l)
    if not is_finite_number(rate_lps) or rate_lps <= 0.0:
        raise ValueError(f'rate_lps must be finite and > 0: {rate_lps!r}')
    if not is_finite_number(dt_sec) or dt_sec < 0.0:
        raise ValueError(f'dt_sec must be finite and >= 0: {dt_sec!r}')
    if volume_l >= target_l:
        return volume_l
    return min(target_l, volume_l + rate_lps * dt_sec)
