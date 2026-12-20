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
