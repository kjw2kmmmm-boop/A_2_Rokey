"""Shared oriented footprint, in map metres and radians."""
import math

BODY_HALF_M = (0.466, 0.395)
PADDING_M = 0.02


def swept_poses(start, end):
    """Sample translation and rotation, including both endpoint yaws."""
    dx, dy = end[0]-start[0], end[1]-start[1]
    turn = math.remainder(end[2]-start[2], 2*math.pi)
    count = max(1, math.ceil(math.hypot(dx, dy)/0.02),
                math.ceil(abs(turn)/math.radians(2)))
    for k in range(count+1):
        t = k/count
        yield start[0]+t*dx, start[1]+t*dy, start[2]+t*turn


def overlaps_box(pose, box, half_m, margin=0.0):
    """Separating-axis test against a map-axis rectangle."""
    x, y, yaw = pose
    dx, dy = (box[0]+box[2])/2-x, (box[1]+box[3])/2-y
    bx, by = (box[2]-box[0])/2+margin, (box[3]-box[1])/2+margin
    f, s = half_m
    c, t = math.cos(yaw), math.sin(yaw)
    ac, at = abs(c), abs(t)
    return (abs(dx) <= bx+f*ac+s*at and abs(dy) <= by+f*at+s*ac
            and abs(dx*c+dy*t) <= f+bx*ac+by*at
            and abs(-dx*t+dy*c) <= s+bx*at+by*ac)


def clear_boxes(start, end, boxes, half_m=BODY_HALF_M, margin=0.0):
    return all(not overlaps_box(p, b, half_m, margin)
               for p in swept_poses(start, end) for b in boxes)


def disk_gap(pose, disk, half_m):
    dx, dy = disk.x-pose[0], disk.y-pose[1]
    c, s = math.cos(pose[2]), math.sin(pose[2])
    f, l = dx*c+dy*s, -dx*s+dy*c
    return math.hypot(max(abs(f)-half_m[0], 0.), max(abs(l)-half_m[1], 0.))-disk.radius


def clear_disks(start, end, disks, half_m, margin):
    return all(disk_gap(p, d, half_m)>margin for p in swept_poses(start, end) for d in disks)


def clear_costmap(grid, start, end, half_m=BODY_HALF_M, padding=PADDING_M):
    """Check actual occupied/unknown cells, not the circular inflation envelope."""
    m = grid.metadata
    r, w, h = m.resolution, m.size_x, m.size_y
    ox, oy = m.origin.position.x, m.origin.position.y
    q = m.origin.orientation
    if (not all(map(math.isfinite, (r, ox, oy, *start, *end, *half_m, padding,
                                    q.x, q.y, q.z, q.w)))
            or r<=0 or w<=0 or h<=0 or len(grid.data)!=w*h or min(half_m)<=0 or padding<0
            or abs(q.x)+abs(q.y)+abs(q.z)>1e-6 or abs(abs(q.w)-1)>1e-6):
        return False
    half = tuple(v+padding for v in half_m)
    for pose in swept_poses(start, end):
        x, y, yaw = pose
        c, s = abs(math.cos(yaw)), abs(math.sin(yaw))
        ex, ey = half[0]*c+half[1]*s, half[0]*s+half[1]*c
        i0, i1 = math.floor((x-ex-ox)/r), math.floor((x+ex-ox)/r)
        j0, j1 = math.floor((y-ey-oy)/r), math.floor((y+ey-oy)/r)
        if i0<0 or j0<0 or i1>=w or j1>=h:
            return False
        for j in range(j0,j1+1):
            for i in range(i0,i1+1):
                if grid.data[j*w+i]>=254:
                    bx, by = ox+i*r, oy+j*r
                    if overlaps_box(pose, (bx,by,bx+r,by+r), half):
                        return False
    return True


def detour_waypoints(start, goal, boxes, half_m=BODY_HALF_M, margin=0.02):
    """Bounded waypoint routes around a blocking envelope, shortest first."""
    if not boxes:
        return []
    x0,y0 = min(b[0] for b in boxes),min(b[1] for b in boxes)
    x1,y1 = max(b[2] for b in boxes),max(b[3] for b in boxes)
    pad = math.hypot(*half_m)+margin+0.15
    points = [(x,y,goal[2]) for x,y in ((x0-pad,y0-pad),(x1+pad,y0-pad),
                                        (x1+pad,y1+pad),(x0-pad,y1+pad))]
    routes = [(p,) for p in points]
    routes += [(points[i],points[(i+d)%4]) for i in range(4) for d in (-1,1)]
    def length(route):
        seq = (start,*route,goal)
        return sum(math.dist(a[:2],b[:2]) for a,b in zip(seq,seq[1:]))
    return sorted(routes,key=length)
