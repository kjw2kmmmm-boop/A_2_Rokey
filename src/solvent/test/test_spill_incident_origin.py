"""Regression tests for incident-to-CCTV assignment."""
from solvent.vision.spill_tracker import Box, Detection, SpillTracker


def test_origin_stays_with_incident_after_other_camera_events():
    tracker = SpillTracker('run', 'map', 10.0)
    first = Detection('a', 'cam1', 'floor', 'map', 1.0, (Box(1., 1., 1.4, 1.5),))
    other = Detection('b', 'cam2', 'floor', 'map', 2.0, (Box(1.1, 1., 1.5, 1.5),))
    remote = Detection('c', 'cam3', 'floor', 'map', 3.0, (Box(5., 5., 5.4, 5.5),))
    a = tracker.report_detection(first, 1.0)
    b = tracker.report_detection(other, 2.0)
    c = tracker.report_detection(remote, 3.0)
    assert a.accepted and b.accepted and c.accepted
    assert a.incident_id == b.incident_id != c.incident_id
    assert tracker.origin_detection(a.incident_id) == first
    assert tracker.origin_detection(c.incident_id) == remote
    assert tracker.origin_detection('unknown') is None
