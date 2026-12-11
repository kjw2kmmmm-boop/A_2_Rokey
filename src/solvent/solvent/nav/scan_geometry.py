"""Pure geometry check for the measured off-by-one scan mismatch."""
import math


def corrected_angle_max(amin: float, amax: float, increment: float,
                        count: int) -> float:
    """Return upper angle in radians, correcting only the observed off-by-one."""
    if count < 2 or not all(map(math.isfinite, (amin, amax, increment))):
        raise ValueError('Invalid scan geometry')
    if increment <= 0 or amax <= amin:
        raise ValueError('Invalid scan angles')
    expected = round((amax - amin) / increment) + 1
    if expected == count:
        return amax
    if expected - count == 1:
        return amin + (count - 1) * increment
    raise ValueError(f'Unexpected scan count: {count}, expected {expected}')
