"""Analytical reference paths for single-pass SMC tracking experiments."""
import bisect
import math
from smc_turtlebot3.smc_core import ReferenceState


def _lerp(a, b, u):
    return a + (b - a) * u


def _catmull_rom(p0, p1, p2, p3, u):
    u2, u3 = u*u, u*u*u
    return tuple(0.5*(2*p1[i] + (-p0[i]+p2[i])*u
        + (2*p0[i]-5*p1[i]+4*p2[i]-p3[i])*u2
        + (-p0[i]+3*p1[i]-3*p2[i]+p3[i])*u3) for i in (0, 1))


class PaperTrajectoryGenerator:
    def __init__(self, trajectory="figure_eight", sample_count=5000,
                 speed_scale=1.0, geometry_scale=1.0):
        aliases = {"trajectory_1": "figure_eight", "trajectory_2": "paper_trajectory_2"}
        self.trajectory = aliases.get(trajectory.lower(), trajectory.lower())
        self.speed_scale = float(speed_scale)
        self.geometry_scale = float(geometry_scale)
        if not math.isfinite(self.speed_scale) or not 0.05 <= self.speed_scale <= 2.0:
            raise ValueError("speed_scale must be finite and between 0.05 and 2.0")
        if not math.isfinite(self.geometry_scale) or not 0.05 <= self.geometry_scale <= 2.0:
            raise ValueError("geometry_scale must be finite and between 0.05 and 2.0")
        if self.trajectory not in ("figure_eight", "circle", "paper_trajectory_2"):
            raise ValueError("trajectory must be figure_eight, circle or paper_trajectory_2")
        self.points = [
            (x * self.geometry_scale, y * self.geometry_scale)
            for x, y in self._build_path(sample_count)
        ]
        self._build_arc_table()
        self._align_start_heading()

    def _build_path(self, count):
        points = []
        if self.trajectory == "figure_eight":
            for i in range(count+1):
                tau = 2*math.pi*i/count
                points.append((2-2*math.cos(tau), math.sin(2*tau)))
        elif self.trajectory == "circle":
            for i in range(count+1):
                tau = 2*math.pi*i/count
                points.append((1-math.cos(tau), math.sin(tau)))
        else:
            controls = [(0,0),(1.2,0),(2.8,0),(3.65,.15),(4,.8),(4,1.35),
                        (3.75,1.9),(3,2),(2,2),(1,2),(.25,1.75),(0,1),(-.05,.4)]
            segments = max(1, count//len(controls))
            for j in range(len(controls)):
                p0,p1 = controls[(j-1)%len(controls)],controls[j]
                p2,p3 = controls[(j+1)%len(controls)],controls[(j+2)%len(controls)]
                for k in range(segments):
                    points.append(_catmull_rom(p0,p1,p2,p3,k/segments))
            points.append(points[0])
        return points

    def _build_arc_table(self):
        self.distance = [0.0]
        for a,b in zip(self.points,self.points[1:]):
            self.distance.append(self.distance[-1]+math.hypot(b[0]-a[0],b[1]-a[1]))
        last = len(self.points)-1
        raw = []
        for i in range(len(self.points)):
            a,b = self.points[(i-1)%last],self.points[(i+1)%last]
            raw.append(math.atan2(b[1]-a[1],b[0]-a[0]))
        self.heading = [raw[0]]
        for h in raw[1:]:
            self.heading.append(self.heading[-1]+(h-self.heading[-1]+math.pi)%(2*math.pi)-math.pi)
        self.curvature = [0.0]*len(self.points)
        for i in range(1,len(self.points)-1):
            ds=self.distance[i+1]-self.distance[i-1]
            if ds>1e-9:
                self.curvature[i]=(self.heading[i+1]-self.heading[i-1])/ds
        self.curvature[0],self.curvature[-1]=self.curvature[1],self.curvature[-2]
        self.length=self.distance[-1]

    def _align_start_heading(self):
        self.start_heading=self.heading[0]
        c,s=math.cos(self.start_heading),math.sin(self.start_heading)
        x0,y0=self.points[0]
        self.points=[(c*(x-x0)+s*(y-y0),-s*(x-x0)+c*(y-y0)) for x,y in self.points]
        self.heading=[h-self.start_heading for h in self.heading]

    def _speed_knots(self):
        if self.trajectory=="figure_eight":
            knots = [(0.0,0.0),(2.0,.16),(4.0,.20)]
        elif self.trajectory=="circle":
            knots = [(0.0,0.0),(2.0,.16),(4.0,.18)]
        else:
            knots = [(0.0,0.0),(2.5,.20),(5.0,.18)]
        return [(time_s, speed * self.speed_scale) for time_s, speed in knots]

    def speed(self,t):
        t=max(0.0,float(t))
        knots=self._speed_knots()
        for (ta,va),(tb,vb) in zip(knots,knots[1:]):
            if t<=tb:
                return _lerp(va,vb,(t-ta)/(tb-ta))
        return knots[-1][1]

    def _distance_at_time(self,t):
        t=max(0.0,float(t))
        knots=self._speed_knots()
        total=0.0
        for (ta,va),(tb,vb) in zip(knots,knots[1:]):
            end=min(t,tb)
            if end>ta:
                d=end-ta
                total += va*d + .5*((vb-va)/(tb-ta))*d*d
            if t<=tb:
                return total
        return total+max(0.0,t-knots[-1][0])*knots[-1][1]

    def _path_at_distance(self,distance):
        distance=max(0.0, min(self.length, float(distance)))
        i=min(len(self.distance)-2,bisect.bisect_right(self.distance,distance)-1)
        ds=self.distance[i+1]-self.distance[i]
        u=0.0 if ds<=1e-12 else (distance-self.distance[i])/ds
        return (_lerp(self.points[i][0],self.points[i+1][0],u),
                _lerp(self.points[i][1],self.points[i+1][1],u),
                _lerp(self.heading[i],self.heading[i+1],u),
                _lerp(self.curvature[i],self.curvature[i+1],u))

    def sample(self,t):
        t=max(0.0,float(t))
        d=min(self.length, self._distance_at_time(t))
        x,y,theta,k=self._path_at_distance(d)
        v=self.speed(t)
        eps=.01
        v0=self.speed(max(0.0,t-eps))
        v1=self.speed(t+eps)
        a=(v1-v0)/(2*eps)
        k0=self._path_at_distance((d-v*eps)%self.length)[3]
        k1=self._path_at_distance((d+v*eps)%self.length)[3]
        alpha=(k1*v1-k0*v0)/(2*eps)
        return ReferenceState(x,y,theta,v,k*v,a,alpha)

    @property
    def duration(self):
        """Time required to traverse the path exactly once."""
        knots = self._speed_knots()
        distance = 0.0
        for (ta, va), (tb, vb) in zip(knots, knots[1:]):
            segment_time = tb - ta
            segment_distance = 0.5 * (va + vb) * segment_time
            if distance + segment_distance >= self.length:
                remaining = self.length - distance
                acceleration = (vb - va) / segment_time
                if abs(acceleration) < 1e-12:
                    return ta + remaining / max(va, 1e-12)
                discriminant = va * va + 2.0 * acceleration * remaining
                return ta + (-va + math.sqrt(max(0.0, discriminant))) / acceleration
            distance += segment_distance
        cruise_speed = knots[-1][1]
        return knots[-1][0] + (self.length - distance) / cruise_speed
