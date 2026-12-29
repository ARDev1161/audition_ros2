"""Metadata-only exact-time spatial evidence; no inference from audio labels."""
from dataclasses import dataclass
import json
import math
from pathlib import Path

OBSERVER, BEARING, SOURCE = range(3)


def finite(values, count):
    return len(values)==count and all(isinstance(v,(float,int)) and math.isfinite(v) for v in values)


def distance_segment(x,y,a,b):
    dx,dy=b[0]-a[0],b[1]-a[1]
    t=max(0.,min(1.,((x-a[0])*dx+(y-a[1])*dy)/(dx*dx+dy*dy)))
    return math.hypot(x-a[0]-t*dx,y-a[1]-t*dy)


def polygon_relation(x,y,polygon,radius=0.):
    """Inside, outside, or intersects/touches boundary. No nearest fallback."""
    inside=False
    for a,b in zip(polygon,polygon[1:]+polygon[:1]):
        if distance_segment(x,y,a,b)<=radius+1e-9:return "boundary"
        if (a[1]>y)!=(b[1]>y) and x<(b[0]-a[0])*(y-a[1])/(b[1]-a[1])+a[0]:
            inside=not inside
    return "inside" if inside else "outside"


def _segments_intersect(a,b,c,d):
    def cross(p,q,r):return (q[0]-p[0])*(r[1]-p[1])-(q[1]-p[1])*(r[0]-p[0])
    ab_c,ab_d=cross(a,b,c),cross(a,b,d)
    cd_a,cd_b=cross(c,d,a),cross(c,d,b)
    if ab_c*ab_d<0 and cd_a*cd_b<0:return True
    return any(abs(cross(p,q,r))<=1e-9 and
               min(p[0],q[0])-1e-9<=r[0]<=max(p[0],q[0])+1e-9 and
               min(p[1],q[1])-1e-9<=r[1]<=max(p[1],q[1])+1e-9
               for p,q,r in ((a,b,c),(a,b,d),(c,d,a),(c,d,b)))


@dataclass(frozen=True)
class Places:
    frame: str
    polygons: dict

    @classmethod
    def load(cls,path,context,frame):
        if not path:return cls(frame,{})
        p=Path(path)
        if p.stat().st_size>262144:raise ValueError("zone config exceeds 256 KiB")
        data=json.loads(p.read_text())
        if not isinstance(data,dict):raise ValueError("expected zone configuration object")
        if (data.get("map_id"),data.get("map_revision"),data.get("frame"))!=(context.map_id,context.map_revision,frame):
            raise ValueError("zone config must match map identity, revision and frame")
        zones=data.get("zones")
        if not isinstance(zones,list) or len(zones)>256:raise ValueError("expected at most 256 zones")
        result={}
        for zone in zones:
            if not isinstance(zone,dict):raise ValueError("expected zone object")
            name=zone.get("id");points=zone.get("polygon")
            if (not isinstance(name,str) or not name or len(name.encode())>128 or "\x00" in name or
                    name in result or not isinstance(points,list) or not 3<=len(points)<=128):
                raise ValueError("invalid zone ID/polygon")
            if not all(isinstance(x,list) and finite(x,2) and max(map(abs,x))<=1e6 for x in points):
                raise ValueError("invalid zone coordinate")
            polygon=tuple(tuple(x) for x in points)
            edges=list(zip(polygon,polygon[1:]+polygon[:1]))
            if len(set(polygon))!=len(polygon) or abs(sum(a[0]*b[1]-b[0]*a[1] for a,b in edges))<=1e-9:
                raise ValueError("degenerate polygon")
            for i,(a,b) in enumerate(edges):
                for j in range(i+2,len(edges)):
                    if i==0 and j==len(edges)-1:continue
                    if _segments_intersect(a,b,*edges[j]):raise ValueError("self-intersecting polygon")
            result[name]=polygon
        return cls(frame,result)

    def classify(self,x,y,radius=0.):
        if not self.polygons:return "", "unconfigured"
        inside=[];boundary=False
        for name,polygon in self.polygons.items():
            rel=polygon_relation(x,y,polygon,radius)
            if rel=="inside":inside.append(name)
            elif rel=="boundary":boundary=True
        if boundary or len(inside)>1:return "", "ambiguous"
        if not inside:return "", "outside"
        return inside[0],"known"


def covariance_valid(c):
    if not finite(c,9):return False
    if any(abs(c[i*3+j]-c[j*3+i])>1e-8 for i in range(3) for j in range(3)):return False
    a,b,d=c[0],c[4],c[8]
    if min(a,b,d)<0:return False
    if min(a*b-c[1]*c[1],a*d-c[2]*c[2],b*d-c[5]*c[5]) < -1e-10:return False
    det=a*(b*d-c[5]*c[5])-c[1]*(c[1]*d-c[2]*c[5])+c[2]*(c[1]*c[5]-b*c[2])
    return det>=-1e-10 and max(map(abs,c))<=1e8


def text_ok(s):
    try:return isinstance(s,str) and bool(s.strip()) and len(s.encode("utf-8"))<=512 and "\x00" not in s
    except UnicodeError:return False


@dataclass(frozen=True)
class Location:
    kind:int
    stamp_ns:int
    frame:str
    provider:str
    method:str
    vector:tuple
    origin:tuple=()
    orientation:tuple=()
    covariance:tuple=()
    zone:str=""
    zone_status:str="unconfigured"

    def valid(self):
        if (self.kind not in (OBSERVER,BEARING,SOURCE) or type(self.stamp_ns) is not int or
                not 0<self.stamp_ns<(1<<63) or not all(text_ok(v) for v in (self.frame,self.provider,self.method)) or
                not finite(self.vector,3) or max(map(abs,self.vector))>1e6 or
                self.zone_status not in ("known","ambiguous","outside","unconfigured") or
                ((self.zone_status=="known") != bool(self.zone)) or
                (self.zone and not text_ok(self.zone))):
            return False
        if self.kind==OBSERVER:
            return finite(self.orientation,4) and abs(sum(v*v for v in self.orientation)-1.)<1e-5 and not self.origin and not self.covariance
        if self.kind==BEARING:
            return (finite(self.origin,3) and max(map(abs,self.origin))<=1e6 and
                    abs(sum(v*v for v in self.vector)-1.)<1e-5 and not self.orientation and
                    not self.zone and self.zone_status=="unconfigured" and
                    (not self.covariance or covariance_valid(self.covariance)))
        return not self.origin and not self.orientation and covariance_valid(self.covariance)


def observer_location(stamp,frame,position,orientation,places):
    zone,status=places.classify(position[0],position[1])
    value=Location(OBSERVER,stamp,frame,"tf2","exact_observed_start",tuple(position),
                   orientation=tuple(orientation),zone=zone,zone_status=status)
    return value if value.valid() else None


def source_location(stamp,frame,provider,method,position,covariance,places):
    if frame!=places.frame or not covariance_valid(covariance) or not finite(position,3):return None
    # Circular upper bound of the 2-sigma XY covariance ellipse. We attach
    # no zone if that uncertainty intersects a boundary or overlapping place.
    a,b,c=covariance[0],covariance[1],covariance[4]
    radius=2*math.sqrt(max(0.,(a+c+math.hypot(a-c,2*b))/2))
    zone,status=places.classify(position[0],position[1],radius)
    value=Location(SOURCE,stamp,frame,provider,method,tuple(position),
                   covariance=tuple(covariance),zone=zone,zone_status=status)
    return value if value.valid() else None
