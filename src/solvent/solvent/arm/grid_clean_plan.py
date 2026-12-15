"""Convert measured floor cells into suction-sized serpentine waypoints (m)."""
import math

import numpy as np


def grid_path(grid, boxes, base_in_map, cell_m=0.12, radius_m=0.12):
    """Return base-frame nozzle XY points and count of covered measured cells.

    Group by metric coordinates, not array index: observation edge cells can
    be smaller than 20 mm. A target cell's four corners must be covered.
    """
    xs, ys = np.asarray(grid.x_edges_m, float), np.asarray(grid.y_edges_m, float)
    if (len(xs) != grid.width + 1 or len(ys) != grid.height + 1
            or len(grid.data) != grid.width * grid.height
            or not np.isfinite(xs).all() or not np.isfinite(ys).all()
            or np.any(np.diff(xs) <= 0) or np.any(np.diff(ys) <= 0)
            or grid.header.frame_id != 'map'):
        raise ValueError('[BAD_REQUEST] invalid measured grid')
    if not 0 < cell_m <= math.sqrt(2) * radius_m:
        raise ValueError('[BAD_REQUEST] grid size exceeds suction footprint')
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
    centers = corners.mean(axis=1)
    # Fit the grid origin to the selected wet cells rather than global map origin.
    origin = corners.min(axis=(0, 1))
    groups = np.floor((centers - origin) / cell_m).astype(int)
    unique = np.unique(groups, axis=0)
    points = []
    for lane, gx in enumerate(np.unique(unique[:, 0])):
        gy = sorted(unique[unique[:, 0] == gx, 1], reverse=bool(lane % 2))
        for yy in gy:
            members = corners[(groups[:, 0] == gx) & (groups[:, 1] == yy)]
            # Centre the nozzle on actual wet extent within the work cell.
            points.append((members.min(axis=(0, 1)) + members.max(axis=(0, 1))) / 2)
    def covers(path):
        """Conservative swept circular coverage: each cell corner is covered
        by at least one continuous cleaning segment."""
        covered = np.zeros(corners.shape[:2], bool)
        for a, b in zip(path, path[1:]):
            delta = b - a
            norm = float(delta @ delta)
            t = np.clip(((corners-a) @ delta) / norm, 0, 1) if norm else 0
            near = a + np.asarray(t)[..., None] * delta
            covered |= np.linalg.norm(corners - near, axis=-1) <= radius_m + 1e-10
        for point in path:
            covered |= np.linalg.norm(corners - point, axis=-1) <= radius_m + 1e-10
        return covered.all(axis=1)
    # Add only genuinely uncovered source cells; remove redundant intermediate points.
    for i in np.flatnonzero(~covers(points)):
        points.append(centers[i])
    i = 1
    while i < len(points)-1:
        candidate = points[:i] + points[i+1:]
        if covers(candidate).all():
            points = candidate
        else:
            i += 1
    if not covers(points).all():
        raise ValueError('[UNREACHABLE] suction path does not cover selected wet cells')
    if len(points) == 1:
        # A single cleaning point is handled by a timed dwell in Isaac.
        pass
    return [list(map(float, p)) for p in points], len(rows)
