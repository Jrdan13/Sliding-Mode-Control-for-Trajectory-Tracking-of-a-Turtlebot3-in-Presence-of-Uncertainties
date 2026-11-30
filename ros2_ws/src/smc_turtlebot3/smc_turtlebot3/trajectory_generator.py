"""Reference paths reconstructed from Figures 5 and 6 of the paper.
The paper publishes plots, not machine-readable waypoints; these are approximate.
"""
import bisect
import math
from smc_turtlebot3.smc_core import ReferenceState

def _lerp(a,b,u): return a+(b-a)*u

def _catmull_rom(p0,p1,p2,p3,u):
    u2,u3=u*u,u*u*u
    return tuple(0.5*(2*p1[i]+(-p0[i]+p2[i])*u+(2*p0[i]-5*p1[i]+4*p2[i]-p3[i])*u2+(-p0[i]+3*p1[i]-3*p2[i]+p3[i])*u3) for i in (0,1))

class PaperTrajectoryGenerator:
    def __init__(self,trajectory="trajectory_1",sample_count=4000):
        self.trajectory=trajectory.lower()
        if self.trajectory not in ("trajectory_1","trajectory_2"): raise ValueError("trajectory must be trajectory_1 or trajectory_2")
        self.points=self._build_path(sample_count); self._build_arc_table(); self._align_start_heading()
    def _build_path(self,count):
        pts=[]
        if self.trajectory=="trajectory_1":
            for i in range(count+1):
                tau=math.pi+2*math.pi*i/count
                pts.append((2+2*math.cos(tau),math.sin(2*tau)))
        else:
            controls=[(0,0),(1.2,0),(2.8,0),(3.65,.15),(4,.8),(4,1.35),(3.75,1.9),(3,2),(2,2),(1,2),(.25,1.75),(0,1),(-.05,.4)]
            n=len(controls); segments=max(1,count//n)
            for j in range(n):
                p0,p1,p2,p3=controls[(j-1)%n],controls[j],controls[(j+1)%n],controls[(j+2)%n]
                for k in range(segments): pts.append(_catmull_rom(p0,p1,p2,p3,k/segments))
            pts.append(pts[0])
        return pts
    def _build_arc_table(self):
        self.distance=[0.]
        for i in range(1,len(self.points)):
            self.distance.append(self.distance[-1]+math.hypot(self.points[i][0]-self.points[i-1][0],self.points[i][1]-self.points[i-1][1]))
        hs=[]
        for i in range(len(self.points)):
            a=max(0,i-1); b=min(len(self.points)-1,i+1)
            hs.append(math.atan2(self.points[b][1]-self.points[a][1],self.points[b][0]-self.points[a][0]))
        self.heading=[hs[0]]
        for h in hs[1:]: self.heading.append(self.heading[-1]+(h-self.heading[-1]+math.pi)%(2*math.pi)-math.pi)
        self.curvature=[0.]*len(self.points)
        for i in range(1,len(self.points)-1):
            ds=self.distance[i+1]-self.distance[i-1]
            if ds>1e-9: self.curvature[i]=(self.heading[i+1]-self.heading[i-1])/ds
        self.length=self.distance[-1]
    def _align_start_heading(self):
        self.start_heading=self.heading[0]; c,s=math.cos(self.start_heading),math.sin(self.start_heading)
        x0,y0=self.points[0]
        self.points=[(c*(x-x0)+s*(y-y0),-s*(x-x0)+c*(y-y0)) for x,y in self.points]
        self.heading=[h-self.start_heading for h in self.heading]
    @staticmethod
    def _piecewise(t,knots):
        if t<=knots[0][0]: return knots[0][1]
        for (ta,va),(tb,vb) in zip(knots,knots[1:]):
            if t<=tb: return _lerp(va,vb,(t-ta)/(tb-ta))
        return knots[-1][1]
    def speed(self,t):
        if self.trajectory=="trajectory_1":
            knots=[(0,0),(2,.18),(30,.18),(34,0)]
        else:
            knots=[(0,0),(2.5,.20),(5,.18),(8,.16),(11,.14),(15,.14),(18.5,.18),(22,.18),(25,.18),(28,0)]
        return max(0.,self._piecewise(t,knots))
    @property
    def duration(self): return 34. if self.trajectory=="trajectory_1" else 28.
    def _path_at_distance(self,d):
        d=min(max(0.,d),self.length); i=min(len(self.distance)-2,bisect.bisect_right(self.distance,d)-1)
        ds=self.distance[i+1]-self.distance[i]; u=0. if ds<=1e-12 else (d-self.distance[i])/ds
        return (_lerp(self.points[i][0],self.points[i+1][0],u),_lerp(self.points[i][1],self.points[i+1][1],u),_lerp(self.heading[i],self.heading[i+1],u),_lerp(self.curvature[i],self.curvature[i+1],u))
    def sample(self,t):
        t=max(0.,float(t)); steps=max(1,int(t/.02)); dt=t/steps if steps else 0.
        distance=sum(self.speed((i+.5)*dt)*dt for i in range(steps))
        x,y,theta,curvature=self._path_at_distance(distance); v=self.speed(t); omega=curvature*v
        eps=.01; a=(self.speed(t+eps)-self.speed(max(0.,t-eps)))/(eps+min(eps,t))
        om0=self._path_at_distance(max(0.,distance-v*eps))[3]*self.speed(max(0.,t-eps))
        om1=self._path_at_distance(min(self.length,distance+v*eps))[3]*self.speed(t+eps)
        alpha=(om1-om0)/(2*eps)
        return ReferenceState(x,y,theta,v,omega,a,alpha)
