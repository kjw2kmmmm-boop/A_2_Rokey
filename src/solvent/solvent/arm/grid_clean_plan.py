"""Plan continuous sweeps along the measured wet grid using the rectangular head."""
import math

import numpy as np

from solvent.arm.physical_clean import MIN_HALF_M


def grid_path(grid, boxes, base_in_map, head_length_m=0.24,
              head_width_m=0.07, sweep_step_m=0.12, margin_m=0.03):
    """Return base_link XY waypoints (m) and selected wet-cell count.

    The head's long axis is base X. Group source cells into X lanes, then
    sweep each lane's actual Y extent. Preserve the nonuniform source edges.
    """
    xs, ys = np.asarray(grid.x_edges_m, float), np.asarray(grid.y_edges_m, float)
    if (len(xs) != grid.width + 1 or len(ys) != grid.height + 1
            or len(grid.data) != grid.width * grid.height
            or not np.isfinite(xs).all() or not np.isfinite(ys).all()
            or np.any(np.diff(xs) <= 0) or np.any(np.diff(ys) <= 0)
            or grid.header.frame_id != 'map'):
        raise ValueError('[BAD_REQUEST] invalid measured grid')
    rows, cols = np.nonzero(np.asarray(grid.data).reshape(grid.height, grid.width) == 1)
    x, y = (xs[cols] + xs[cols+1])/2, (ys[rows] + ys[rows+1])/2
    keep = np.zeros(len(x), bool)
    for x0, y0, x1, y1 in boxes:
        keep |= (x >= x0) & (x <= x1) & (y >= y0) & (y <= y1)
    rows, cols = rows[keep], cols[keep]
    if not len(rows):
        raise ValueError('[BAD_REQUEST] no wet cells in selected work area')
    corners = np.stack([np.column_stack((xs[cols+dx], ys[rows+dy],
                                        np.zeros(len(rows)), np.ones(len(rows))))
                        for dx, dy in ((0, 0), (0, 1), (1, 0), (1, 1))], axis=1)
    corners = (corners @ np.linalg.inv(base_in_map).T)[..., :2]
    return _sweep_lanes(corners, head_length_m, head_width_m,
                        sweep_step_m, margin_m), len(rows)


def _sweep_lanes(corners, length, width, step, margin):
    """Use the original head-centre inset and X lane pitch, with variable Y runs."""
    xmin, xmax = corners[..., 0].min(), corners[..., 0].max()
    # No extra X lane is needed if the entire wet extent fits under the head.
    start, end = xmin - margin + length/2, xmax + margin - length/2
    if start >= end:
        lanes = np.array([(xmin + xmax)/2])
    else:
        lanes = np.linspace(start, end, math.ceil((end-start)/step) + 1)
    centers = corners.mean(axis=1)
    assignment = np.argmin(np.abs(centers[:, 0, None] - lanes), axis=1)
    points = []
    for i, x in enumerate(lanes):
        members = corners[assignment == i]
        if not len(members):
            continue
        ymin, ymax = members[..., 1].min(), members[..., 1].max()
        center = (ymin + ymax)/2
        # Same margin and minimum 20 mm travel as the original physical sweep.
        half = max((ymax-ymin)/2 + margin - width/2, MIN_HALF_M)
        ends = (center-half, center+half)
        if (len(points)//2) % 2:
            ends = ends[::-1]
        points.extend([[float(x), float(y)] for y in ends])
    return points
