"""Conservative trial-only swept disk checks. Not a TM permission or approved footprint."""
import math

def distance_segment(x, y, a, b):
    dx, dy = b[0]-a[0], b[1]-a[1]
    t = ((x-a[0])*dx+(y-a[1])*dy)/(dx*dx+dy*dy) if dx or dy else 0.
    t=max(0.,min(1.,t))
    return math.hypot(x-a[0]-t*dx,y-a[1]-t*dy)

def check_grid(data, width, height, resolution, origin, a, b, radius, blocked):
    """Reject unknown/outside and any blocked cell intersecting a conservative capsule."""
    if width<=0 or height<=0 or len(data)!=width*height or not math.isfinite(resolution) or resolution<=0:
        raise ValueError("Invalid grid metadata")
    if not all(map(math.isfinite, (*origin,*a,*b,radius))) or radius<=0:
        raise ValueError("Invalid capsule")
    ox,oy,yaw=origin
    c,s=math.cos(yaw),math.sin(yaw)
    def uv(p):
        x,y=p[0]-ox,p[1]-oy
        return (c*x+s*y,-s*x+c*y)
    a,b=uv(a),uv(b)
    if min(a[0],b[0])-radius<0 or min(a[1],b[1])-radius<0 or max(a[0],b[0])+radius>width*resolution or max(a[1],b[1])+radius>height*resolution:
        return False,"outside_grid"
    pad=radius+resolution/math.sqrt(2)
    i0=max(0,math.floor((min(a[0],b[0])-pad)/resolution))
    i1=min(width-1,math.floor((max(a[0],b[0])+pad)/resolution))
    j0=max(0,math.floor((min(a[1],b[1])-pad)/resolution))
    j1=min(height-1,math.floor((max(a[1],b[1])+pad)/resolution))
    for j in range(j0,j1+1):
        for i in range(i0,i1+1):
            if blocked(data[j*width+i]) and distance_segment((i+.5)*resolution,(j+.5)*resolution,a,b)<=pad:
                return False,f"blocked_cell={i},{j},value={data[j*width+i]}"
    return True,"clear"

def straight_plan(points, start, goal, max_error):
    """Require a forward, monotonic, nearly straight Nav2 plan; never shortcut a curve."""
    if len(points)<2 or not all(math.isfinite(v) for p in points for v in p):
        return False
    length=math.dist(start,goal)
    if length<=0 or math.dist(points[0],start)>.04 or math.dist(points[-1],goal)>.04:
        return False
    ux,uy=(goal[0]-start[0])/length,(goal[1]-start[1])/length
    last=-.05
    for x,y in points:
        t=(x-start[0])*ux+(y-start[1])*uy
        if t<last-.005 or not -.04<=t<=length+.04 or distance_segment(x,y,start,goal)>max_error:
            return False
        last=t
    return True

def scan_points(scan, tf):
    """Transform actual LaserScan endpoints with timestamped 3-D quaternion."""
    p=tf.transform.translation;q=tf.transform.rotation
    result=[]
    for i,r in enumerate(scan.ranges):
        if not math.isfinite(r) or not scan.range_min<=r<scan.range_max:
            continue
        a=scan.angle_min+i*scan.angle_increment
        lx,ly=r*math.cos(a),r*math.sin(a)
        tx,ty,tz=-2*q.z*ly,2*q.z*lx,2*(q.x*ly-q.y*lx)
        x=p.x+lx+q.w*tx+q.y*tz-q.z*ty
        y=p.y+ly+q.w*ty+q.z*tx-q.x*tz
        if not math.isfinite(x+y):raise ValueError("Invalid scan transform")
        result.append((x,y))
    return result
