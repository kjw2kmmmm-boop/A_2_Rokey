"""Pure capture-state and sampling helpers, with no ROS dependency."""
import math

TERMINAL = {'finished', 'finished_with_skips', 'failed', 'interrupted'}
VALID_STATUS = {'pending', 'active', 'retry', 'reached', 'skipped', 'aborted'}
VALID_PHASE = TERMINAL | {'waiting', 'running'}


def parse_snapshot(data, frame):
    """Validate status snapshot without checking or modifying motion."""
    if not isinstance(data, dict) or data.get('frame_id') != frame:
        raise ValueError('Unexpected snapshot frame')
    mission_id = data.get('mission_id')
    phase = data.get('phase')
    if not isinstance(mission_id, str) or not mission_id or phase not in VALID_PHASE:
        raise ValueError('Invalid mission identity or phase')
    points = data.get('points')
    if not isinstance(points, list) or not 1 <= len(points) <= 100:
        raise ValueError('Invalid waypoint list')
    for p in points:
        if not isinstance(p, dict) or p.get('status') not in VALID_STATUS:
            raise ValueError('Invalid waypoint status')
        for key in ('x_m', 'y_m', 'yaw_deg'):
            if not isinstance(p.get(key), (float, int)) or not math.isfinite(p[key]):
                raise ValueError('Invalid waypoint coordinate')
        if not isinstance(p.get('name'), str) or not p['name']:
            raise ValueError('Invalid waypoint name')
    index = data.get('active_index')
    if index is not None and (type(index) is not int or not 0 <= index < len(points)):
        raise ValueError('Invalid active index')
    return data


def should_sample(previous, current, threshold):
    """Store planar map position when translation exceeds threshold (metres)."""
    return (all(math.isfinite(v) for v in current)
            and (previous is None or math.dist(previous, current) >= threshold))


def points_from_config(rows):
    """Normalize the existing patrol YAML for initial pending markers."""
    return [dict(name=str(r['name']), x_m=float(r['x_m']), y_m=float(r['y_m']),
                 yaw_deg=float(r['yaw_deg']), status='pending') for r in rows]
