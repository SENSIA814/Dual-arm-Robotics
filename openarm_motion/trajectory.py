"""ROS-compatible quintic segments with conservative whole-segment bounds.

Pure standard library: identical validation/interpolation on PC and S600.
"""
import bisect
import math
from .gripper import GRIPPERS


def finite(values, count, label):
    if not isinstance(values, (list,tuple)) or len(values)!=count:
        raise ValueError(f'{label}: expected {count} values')
    if any(isinstance(x,bool) or not isinstance(x,(int,float)) or not math.isfinite(x) for x in values):
        raise ValueError(f'{label}: non-finite or invalid number')
    return list(map(float,values))


def coefficients(q0,v0,a0,q1,v1,a1,T):
    # Polynomial in normalized u=t/T, not in seconds.
    c0=q0;c1=v0*T;c2=a0*T*T/2
    d=q1-c0-c1-c2;v=v1*T-c1-2*c2;a=a1*T*T-2*c2
    return [c0,c1,c2,10*d-4*v+a/2,-15*d+7*v-a,6*d-3*v+a/2]


def evaluate(c,u,T):
    q=sum(x*u**i for i,x in enumerate(c))
    v=sum(i*c[i]*u**(i-1) for i in range(1,6))/T
    a=sum(i*(i-1)*c[i]*u**(i-2) for i in range(2,6))/(T*T)
    return q,v,a


def bernstein(c):
    return [sum(c[k]*math.comb(i,k)/math.comb(5,k) for k in range(i+1)) for i in range(6)]


def certified_within(control,lower,upper,depth=10):
    """Tighten a conservative Bernstein hull by exact de Casteljau subdivision.

    A coarse acceleration hull can be 3x the actual commanded acceleration at
    a trajectory boundary. Subdivision avoids rejecting valid faster plans;
    unresolved bounds are rejected, never accepted based on point sampling.
    """
    if min(control)>=lower and max(control)<=upper:return True
    if control[0]<lower or control[0]>upper or control[-1]<lower or control[-1]>upper or depth==0:return False
    rows=[control]
    while len(rows[-1])>1:
        row=rows[-1];rows.append([(row[i]+row[i+1])*.5 for i in range(len(row)-1)])
    left=[row[0] for row in rows];right=[row[-1] for row in reversed(rows)]
    return certified_within(left,lower,upper,depth-1) and certified_within(right,lower,upper,depth-1)


class Trajectory:
    def __init__(self, data, config):
        self.names=data.get('joint_names',[])
        valid=[config['arm_names'],config['arm_names'][:7],config['arm_names'][7:]]+[[n] for n in config['gripper_names']]
        if not isinstance(self.names,list) or len(set(self.names))!=len(self.names) or not any(set(self.names)==set(g) for g in valid):
            raise ValueError('Trajectory must contain one complete arm, both arms, or one gripper')
        points=data.get('points',[]);n=len(self.names)
        if not isinstance(points,list) or not 2<=len(points)<=4000:raise ValueError('Expected 2–4000 trajectory points')
        self.points=[];self.times=[];self.segments=[]
        for i,p in enumerate(points):
            t=p.get('time');finite([t],1,'time')
            if t<0 or t>120 or (i and t-self.times[-1]<1e-6):raise ValueError('Trajectory times must strictly increase (1 us minimum), maximum 120 s')
            self.times.append(t)
            self.points.append((finite(p.get('positions'),n,'positions'),
                finite(p.get('velocities') or [0.]*n,n,'velocities'),
                finite(p.get('accelerations') or [0.]*n,n,'accelerations')))
        if abs(self.times[0])>1e-9:raise ValueError('Trajectory must start at time zero')
        if any(abs(v)>1e-5 for v in self.points[0][1]+self.points[-1][1]):raise ValueError('Start and end velocities must be zero')
        envelopes={}
        for j,name in enumerate(self.names):
            limit=config['joints'][name];lo=limit.get('nominal_lower',limit['lower']);hi=limit.get('nominal_upper',limit['upper'])
            stroke=GRIPPERS.get(name)
            if stroke and abs(stroke.limit_open(self.points[-1][0][j])-self.points[-1][0][j])>1e-8:
                raise ValueError(f'{name}: goal exceeds the calibrated working opening')
            if not lo-.002<=self.points[-1][0][j]<=hi+.002:raise ValueError(f'{name}: goal must be inside the original motion limits')
            start=self.points[0][0][j]
            # Allow the measured start within its small zero-side margin,
            # never plan farther outward than that starting position.
            envelopes[name]=(max(limit['lower'],min(lo,start)),min(limit['upper'],max(hi,start)))
        for k in range(len(points)-1):
            T=self.times[k+1]-self.times[k];segment=[]
            for j,name in enumerate(self.names):
                c=coefficients(*(self.points[k][x][j] for x in range(3)),*(self.points[k+1][x][j] for x in range(3)),T)
                b=bernstein(c);v=[5*(b[i+1]-b[i])/T for i in range(5)]
                a=[4*(v[i+1]-v[i])/T for i in range(4)]
                limit=config['joints'][name]
                low,high=envelopes[name]
                if not certified_within(b,low-.002,high+.002):raise ValueError(f'{name}: trajectory moves outside its allowed start envelope')
                if not certified_within(v,-limit['velocity']-1e-4,limit['velocity']+1e-4):raise ValueError(f'{name}: interpolated velocity exceeds {limit["velocity"]} rad/s')
                if not certified_within(a,-limit['acceleration']-1e-3,limit['acceleration']+1e-3):raise ValueError(f'{name}: interpolated acceleration exceeds limit')
                nominal_low=limit.get('nominal_lower',limit['lower']);nominal_high=limit.get('nominal_upper',limit['upper'])
                end_position=self.points[k+1][0][j]
                envelopes[name]=(max(low,min(nominal_low,end_position)),min(high,max(nominal_high,end_position)))
                segment.append(c)
            self.segments.append(segment)
        self.duration=self.times[-1]

    def sample(self,t):
        k=min(len(self.segments)-1,max(0,bisect.bisect_right(self.times,t)-1))
        T=self.times[k+1]-self.times[k];u=min(1.,max(0.,(t-self.times[k])/T))
        return {name:evaluate(self.segments[k][j],u,T) for j,name in enumerate(self.names)}

    def check_start(self,positions,tolerance=.03):
        if any(abs(positions[n]-q)>tolerance for n,q in zip(self.names,self.points[0][0])):
            raise ValueError('Start pose changed: plan again from the current robot state')
