"""Validated map-frame velocity zones; independent of ROS and UI."""
import math

def _distance(x, y, a, b):
    dx, dy = b[0]-a[0], b[1]-a[1]
    length = dx*dx+dy*dy
    t = min(1., max(0., ((x-a[0])*dx+(y-a[1])*dy)/length)) if length else 0.
    return math.hypot(x-a[0]-t*dx, y-a[1]-t*dy)

def _intersect(a,b,c,d):
    def cross(p,q,r):
        return (q[0]-p[0])*(r[1]-p[1])-(q[1]-p[1])*(r[0]-p[0])
    u,v,w,z=cross(a,b,c),cross(a,b,d),cross(c,d,a),cross(c,d,b)
    return (u*v<0 and w*z<0) or any(
        abs(value)<1e-9 and _distance(point[0],point[1],p,q)<1e-9
        for value,point,p,q in ((u,c,a,b),(v,d,a,b),(w,a,c,d),(z,b,c,d)))

def validate_zones(zones):
    if not isinstance(zones,list) or len(zones)>32:
        raise ValueError("Expected at most 32 speed zones")
    out=[]
    for zone in zones:
        if not isinstance(zone,dict):
            raise ValueError("Invalid speed zone")
        polygon=zone.get("polygon")
        if not isinstance(polygon,list) or not 3<=len(polygon)<=128:
            raise ValueError("A speed zone requires 3-128 vertices")
        pts=[(float(p["x"]),float(p["y"])) for p in polygon]
        if any(not math.isfinite(v) or abs(v)>100000 for pt in pts for v in pt):
            raise ValueError("Invalid zone coordinates")
        n=len(pts)
        if any(math.dist(pts[i],pts[(i+1)%n])<1e-5 for i in range(n)):
            raise ValueError("Duplicate polygon vertices")
        area=sum(pts[i][0]*pts[(i+1)%n][1]-pts[(i+1)%n][0]*pts[i][1] for i in range(n))
        if abs(area)<1e-8:
            raise ValueError("Zero-area zone")
        for i in range(n):
            for j in range(i+2,n):
                if i==0 and j==n-1:
                    continue
                if _intersect(pts[i],pts[(i+1)%n],pts[j],pts[(j+1)%n]):
                    raise ValueError("Self-intersecting speed zone")
        linear=float(zone["linear_limit_mps"])
        angular=float(zone["angular_limit_radps"])
        if not math.isfinite(linear) or not 0<=linear<=1 or not math.isfinite(angular) or not 0<=angular<=2:
            raise ValueError("Invalid velocity limit")
        out.append({"polygon":[{"x":x,"y":y} for x,y in pts],
                    "linear_limit_mps":linear,"angular_limit_radps":angular})
    return out

def limits_at(zones,x,y,margin,linear_max,angular_max):
    if not all(math.isfinite(v) for v in (x,y,margin,linear_max,angular_max)) or min(margin,linear_max,angular_max)<0:
        raise ValueError("Invalid pose or envelope")
    for zone in zones:
        pts=[(p["x"],p["y"]) for p in zone["polygon"]]
        inside=False
        close=False
        for i,a in enumerate(pts):
            b=pts[(i+1)%len(pts)]
            close |= _distance(x,y,a,b)<=margin
            if (a[1]>y)!=(b[1]>y):
                inside ^= x < a[0]+(y-a[1])*(b[0]-a[0])/(b[1]-a[1])
        if inside or close:
            linear_max=min(linear_max,zone["linear_limit_mps"])
            angular_max=min(angular_max,zone["angular_limit_radps"])
    return linear_max,angular_max


def validate_operating_area(boundary, exclusions):
    if not isinstance(exclusions,list) or len(exclusions)>32:
        raise ValueError("Invalid exclusions")
    def polygon(value):
        return validate_zones([{"polygon":value,"linear_limit_mps":0,"angular_limit_radps":0}])[0]["polygon"]
    return polygon(boundary),[polygon(zone) for zone in exclusions]

def inside_operating_area(area,x,y,margin):
    if not all(math.isfinite(v) for v in (x,y,margin)) or margin<0:
        return False
    def relation(polygon):
        points=[(p["x"],p["y"]) for p in polygon]
        inside=False
        distance=math.inf
        for i,a in enumerate(points):
            b=points[(i+1)%len(points)]
            distance=min(distance,_distance(x,y,a,b))
            if (a[1]>y)!=(b[1]>y):
                inside ^= x < a[0]+(y-a[1])*(b[0]-a[0])/(b[1]-a[1])
        return inside,distance
    boundary,exclusions=area
    inside,distance=relation(boundary)
    if not inside or distance<=margin:
        return False
    for zone in exclusions:
        inside,distance=relation(zone)
        if inside or distance<=margin:
            return False
    return True
