"""Independent conservative geometry checks (map metres)."""
import math

def validated(box):
    x0,y0,x1,y1 = box
    if not all(map(math.isfinite,box)) or not (x0<x1 and y0<y1):
        raise ValueError('Invalid spill bounds')
    return tuple(box)

def distance(point, box):
    x,y=point
    x0,y0,x1,y1=box
    return math.hypot(max(x0-x,0,x-x1),max(y0-y,0,y-y1))

def samples(path, step=0.025):
    if not path:
        return
    yield path[0]
    for a,b in zip(path,path[1:]):
        n=max(1,math.ceil(math.dist(a,b)/step))
        for i in range(1,n+1):
            yield tuple(a[j]+(b[j]-a[j])*i/n for j in range(2))

def clearance(path, boxes):
    return min((distance(p,b) for p in samples(path) for b in boxes),default=math.inf)

def pad(box, margin):
    return box[0]-margin,box[1]-margin,box[2]+margin,box[3]+margin

def union(a,b):
    return min(a[0],b[0]),min(a[1],b[1]),max(a[2],b[2]),max(a[3],b[3])

def cloud_points(boxes, step=0.025):
    for x0,y0,x1,y1 in boxes:
        nx=max(1,math.ceil((x1-x0)/step))
        ny=max(1,math.ceil((y1-y0)/step))
        for i in range(nx+1):
            for j in range(ny+1):
                yield (x0+(x1-x0)*i/nx,y0+(y1-y0)*j/ny,0.15)


def bypass_candidates(start, goal, boxes, radius):
    """Suggest two-corner bypasses around detected bounds; never execute these directly.

    Nav2 must plan each segment and the actual returned path must pass collision
    and clearance checks. Prefer shorter corridors with a small extra margin.
    """
    if not boxes:
        return []
    bounds = boxes[0]
    for box in boxes[1:]:
        bounds = union(bounds, box)
    x0, y0, x1, y1 = bounds
    out = []
    for extra in (0.20, 0.40):
        d = radius + extra
        if abs(goal[0]-start[0]) >= abs(goal[1]-start[1]):
            xs = (x0-d, x1+d) if goal[0] >= start[0] else (x1+d, x0-d)
            for y in (y0-d, y1+d):
                out.append([(xs[0], y), (xs[1], y)])
        else:
            ys = (y0-d, y1+d) if goal[1] >= start[1] else (y1+d, y0-d)
            for x in (x0-d, x1+d):
                out.append([(x, ys[0]), (x, ys[1])])
    return sorted(out, key=lambda via: sum(math.dist(a, b)
                  for a, b in zip([start]+via, via+[goal])))


def visible_marking(values):
    """Outside rolling grid (None) is not an obstacle-registration failure."""
    visible = [v for v in values if v is not None]
    return not visible or 254 in visible


def box_probe_points(box):
    """Sample the interior and center, including for partially visible local regions."""
    x0, y0, x1, y1 = box
    return [(x0+(x1-x0)*i/8, y0+(y1-y0)*j/8)
            for i in range(1, 8) for j in range(1, 8)]


def transform_points(points, translation, quaternion):
    """Apply a TF target<-source rigid transform to XYZ points, in metres.

    Quaternion order is ROS (x,y,z,w). Normalize once and use full 3-D rotation
    so synthetic cloud coordinates transform back to the same map positions.
    """
    if not all(map(math.isfinite, (*translation, *quaternion))):
        raise ValueError("Nonfinite cloud TF")
    norm=math.sqrt(sum(v*v for v in quaternion))
    if norm<1e-8:
        raise ValueError("Invalid cloud TF quaternion")
    x,y,z,w=(v/norm for v in quaternion)
    tx,ty,tz=translation
    row1=(1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w))
    row2=(2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w))
    row3=(2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y))
    for a,b,c in points:
        yield (row1[0]*a+row1[1]*b+row1[2]*c+tx,
               row2[0]*a+row2[1]*b+row2[2]*c+ty,
               row3[0]*a+row3[1]*b+row3[2]*c+tz)
