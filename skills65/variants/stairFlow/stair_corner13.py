"""A single foot clock over two separate stair flights and a quarter-turn landing.
Compose contact plans before the body and hands are generated.
"""
from odd_risers13 import adjust_schedule
from through_stairs12 import ThroughReturn,plan as compact_plan
from landing12 import set_passes,exit_profile
from energy_stairs12 import make_plan
from stairs12 import *
from kin12 import *
from step_model12 import steps,evaluate
from blocks12 import box
from dataclasses import dataclass,replace
from copy import copy
from types import SimpleNamespace

@dataclass
class StairCorner(ThroughReturn):
    landing_steps:int=6
    side_speed:float=2.23
    first_short:bool=True
    def closed(self):
        if self.highest%2==1 and self.stride==2:
            if self.highest<5 or self.highest>21:raise ValueError('Unexpected number of steps')
            ThroughReturn.closed(replace(self,highest=self.highest+1))
        else:ThroughReturn.closed(self)
        if not 5<=self.landing_steps<=10 or not 1.72<=self.side_speed<=2.91:
            raise ValueError('Landing needs 5–10 supports and a running exit')
        return self

def treads(origin_x,origin_z,hs,rise,d,side,x,z):
    upper=np.clip(np.floor((z-origin_z)/d)+1.,0.,hs)
    lower=np.clip(np.floor((side*x-origin_x)/d)+1.,0.,hs)
    return rise*np.minimum(upper,hs-lower)
class Floor:
    sign=1.
    def __init__(self,p,edge,center,lo,hi):
        self.q=p;self.edge=edge;self.center=center
        self.lo=lo;self.hi=hi;self.s=-1 if p.turn=='left'else 1
    def ground(self,x,z):
        p=self.q
        return treads(self.edge,.0,p.highest,p.rise,p.tread,self.s,x,z)
    def points(self,xyz):return self.ground(xyz[...,0],xyz[...,2])
    def scene(self):
        p=self.q;n=p.highest;top=n*p.rise;d=p.tread;s=self.s
        yr=p.rise
        panels=[]
        deck=[.656,.718,.688]
        strip=[.639,.725,.664]
        tint=[.847,.859,.789]
        def platform(x,z,w,d,h,color):
            panels.append(box([s*x,h-.028,z],[w,.056,d],color))
            panels.append(box([s*x,h-.058-.5*yr,z],[w-.003,yr+.005,d-.003],deck))
        ztop=(n-1)*d
        length=-self.lo
        width=1.72
        platform(0.,self.lo/2,width,length,0.,tint)
        for j in range(1,n):
            h=yr*j
            z=(j-.5)*d
            shade=[.813,.835,.773] if j%2 else tint
            platform(0.,z,width,d,h,shade)
            panels.append(box([0.,h+.00053,z-d*.5+.027],[width-.038,.001,.021],strip))
            x=self.edge+(n-j-.5)*d
            platform(x,self.center,d,width,h,shade)
            panels.append(box([s*(x+d*.5-.027),h+.00053,self.center],[.021,.001,width-.038],strip))
        zmax=self.center+width*.5
        assert ztop<self.center-width*.5 and self.edge>width*.5
        platform((self.edge-width*.5)*.5,(ztop+zmax)*.5,self.edge+width*.5,zmax-ztop,top,tint)
        panels.append(box([0.,top+.00054,ztop+.027],[width-.038,.001,.021],strip))
        panels.append(box([s*(self.edge-.027),top+.00054,self.center],[.021,.001,width-.038],strip))
        x0=self.edge+ztop
        platform(.5*(self.hi+x0),self.center,self.hi-x0,width,0.,tint)
        return dict(kind='ledges',z=[],levels=[0.],name='上楼经平台转入下一梯段',
            flight90=dict(n=n,tread=d,rise=yr,side=s,edge=float(self.edge)),blocks=panels)
def flight_layout(q):
    q.closed()
    n1=(q.highest+q.stride-1)//q.stride
    n2=q.highest
    land=q.landing_steps
    first=n1+land;last=first+n2
    s=-1 if q.turn=='left' else 1
    up=Stairs(count=q.highest,tread=q.tread,rise=q.rise,skip=q.stride,period=q.period,
         speed=q.speed,before=q.before,after=land+n2+q.after,left_lead=bool(n1%2),gait='run',
         assertive=.932,effort=q.sprint,hz=q.hz,seed=q.seed)
    down=replace(up,skip=1,rise=-q.rise,period=max(.224,q.descend),
            tempo=max(.224,q.descend)/q.descend,speed=q.speed*.916,before=3,after=q.after,
            left_lead=bool((n1+first)%2),seed=q.seed+51801)
    g=make_plan(up,q.approach,q.strength)
    compact_plan(g,up,q)
    if q.highest%q.stride and q.first_short:adjust_schedule(g,up,q,1)
    b=make_plan(down,q.approach*.942,q.strength)
    exit_profile(b,down,q);compact_plan(b,down,q)
    k=g['k'];f=g['foot'];n=len(k)
    t0=-k[0]
    gap=(k>n1)&(k<=first)
    other=k>first
    prev=(k<=n1)
    load=k-n1
    dist=g['wide'].copy()
    time=np.diff(g['times'],prepend=g['times'][0]-.317)
    # Shorter support near the two edges. The turning motion occupies
    # the body of the landing and is led slightly by the shoulders.
    j=load[gap].astype(float)
    ring=smoother(j,.0,2.7)*(1.-smoother(j,land-2.84,land+.3))
    dt=60./np.interp(q.side_speed,[1.72,2.32,2.91],[162.,176.,184.])
    i=dt-.052*(1.-ring)
    dv=q.side_speed*i*(1.-.158*(1.-ring))
    dv[:1]=.78*dv[:1]+.22*up.tread*q.stride
    dv[-1:]=.79*dv[-1:]+.21*up.tread
    dist[gap]=dv
    time[gap]=i
    jx=k[other]-first-b['k'][0]
    dist[other]=b['wide'][jx]
    time[other]=np.diff(b['times'],prepend=b['times'][0]-.316)[jx]
    g['n']=last
    g['wide']=dist
    g['times']=np.cumsum(time);g['times']-=g['times'][k==-q.before][0]
    g['total']=float(g['times'][k==last+q.after][0])
    g['at_time']=.5*(time+np.roll(time,-1))
    g['head']=s*PI*.5*smoother(load+.16,-.37,land-.25)
    g['track']=s*PI*.5*smoother(load-.5,.08,land-.37)
    trajectory=np.cumsum(V(np.sin(g['track'])*dist,0.,np.cos(g['track'])*dist),axis=0)
    trajectory-=trajectory[t0].copy();trajectory[:,2]-=q.tread*.5+.055
    height=g['y'].copy()
    height[k>n1]=q.rise*q.highest
    height[other]+=b['y'][jx]
    g['center']=trajectory;g['y']=height
    g['direction']=(abs(np.diff(height,prepend=0.))>.051).astype(float)
    for name in ('amount','blend'):
        w=g[name].copy()
        w[other]=b[name][jx]
        w[gap]=np.maximum(w[gap],np.interp(load[gap]-land,b['k'],b[name]))
        g[name]=w
    g['rs'][other]=b['rs'][jx];g['ds'][other]=b['ds'][jx]
    g['rs'][k==first]=-q.rise;g['ds'][k==first]=q.tread
    g['phase']=evaluate(g['ds'],g['rs'],g['at_time'],1.,np.gradient(g['head'])*f,up.assertive)
    knobs=dict(zip(steps()['keys'].tolist(),g['phase'].transpose(2,0,1)))
    g['motion']=knobs
    turnweight=ease(abs(np.gradient(g['head'])),.067,.421)
    spread=mix(.058,limit(knobs['width'][:,30],.054,.096,.008),g['amount'])
    spread+=.019*turnweight+.006*g['amount']
    g['roll']=g['head']+f*limit(knobs['r_footy'][:,30]*.68,-.054,.169,.035)
    g['anchor']=trajectory+mv(ry(g['head']),V(spread*f,0.,0.))
    g['anchor'][:,1]=height
    top=trajectory[t0+first];edge=top[0]*s+.5*q.tread+.055
    before=trajectory[t0-q.before,2]-1.64
    after=trajectory[t0+last+q.after,0]*s+1.74
    world=Floor(q,edge,top[2],before,after)
    g.update(world=world,top=n1,landing=first)
    # The actual geometry and every target beneath a loaded foot must agree.
    error=world.points(g['anchor'])-height
    if abs(error).max()>.005:raise ValueError('Landing width cannot support selected path')
    return up,g
class CrossingClock(StairTime):
    def __init__(self,q):
        self.request=q
        p,self.schedule=flight_layout(q)
        self.surface=self.schedule['world']
        Timeline.__init__(self,replace(p,seconds=self.schedule['total']))

def clearance(a,f,pad):
    sample=mv(ry(f['yaw'])[:,None],toe_patches(f['p'],f['toe'],0.))
    xz=f['ank'][:,None,:]+sample
    # Query both incoming and outgoing edge directions. The abscissa is
    # continuous between the final upper tread and the first downward contact.
    down=a.passClock>a.schedule['landing']-2.5
    x=xz[:,:,0]-a.surface.s*(down[:,None]*pad)
    z=xz[:,:,2]+(~down[:,None])*pad
    return np.max(a.surface.ground(x,z)-sample[:,:,1],axis=1)
class Unprojected:
    """The one-dimensional generator supplies swing arcs only. The 2D
    contact projection runs in the physical surface after armature yaw."""
    sign=1.
    def __call__(self,x,z):return np.zeros_like(z)-1.
def solve_feet(a):
    view=copy(a);view.surface=Unprojected()
    q=a.request;g=a.schedule
    feet=[stair_foot(view,s)for s in (-1,1)]
    for f in feet:
        f['ank'][:,1]+=a.groundY
        k,frac=indices(a,f['s'])
        # Carry a lower heel after the last downward step.
        last=g['k'][k]-g['n']
        down=g['k'][k]-g['landing']
        pad=smoother(down,-1.,2.)
        w=pad*(1.-smoother(last,0.,2.))
        z0,z1=rocker(f['p'],f['toe'])
        f['p']*=1.-.16*w;f['toe']*=1.-.16*w
        h1,d1=rocker(f['p'],f['toe'])
        f['ank']+=mv(ry(f['yaw']),V(0.,h1-z0,d1-z1))
        w0=(last==0)*smoother(frac,-.76,-.43)*(1.-smoother(frac,.44,.832))
        target=np.maximum(.0,-frac)*q.rise+h1+.037
        f['ank'][:,1]=mix(f['ank'][:,1],target,.82*w0)
        # Do not pull a short, departing ankle back through the last riser.
        delta=a.surface.s*f['ank'][:,0]-a.surface.edge-(q.highest-1)*q.tread
        shift=(last==1)*.009*np.logaddexp(0.,(-delta+.026)/.009)
        f['ank'][:,0]+=smooth(shift,.018*a.p.hz)*a.surface.s
        expected=clearance(a,f,.006)
        f['ank'][:,1]+=envelope(expected+.001-f['ank'][:,1],a.dt,.082)
        f['ank'][:,1]-=a.groundY
    from step_inertia13 import drift_in
    drift_in(view,feet)
    r=stair_legs(view,feet)
    a.root=view.root;a.adjust=view.adjust;a.y_info=view.y_info
    a.feet=feet;a.world=r
    # Stance + limb length can change the solution from the first sweep.
    for f in feet:
        d=clearance(a,f,.001)-f['ank'][:,1]
        f['ank'][:,1]+=envelope(d+.00077,a.dt,.047)
    settle_reach(a,feet,r[1]);solve_legs(a,feet,r)
    return r
def cross_stairs(cfg,debug=False):
    q=StairCorner(**cfg)if isinstance(cfg,dict)else cfg
    a=CrossingClock(q)
    r=solve_feet(a)
    a.arm_guard=guard_shin
    torso(a,r);arms(a,r)
    x=fixq(from_world(a.root,r)[a.window].copy())
    g=a.schedule
    def at(k):return float(g['times'][k-g['k'][0]])
    a.scene=a.surface.scene()
    a.events=[['踏上楼梯',at(1)],['登上平台',at(g['top'])],['向左转'if q.turn=='left'else '向右转',at(g['top']+q.landing_steps//2)],
        ['转入下梯',at(g['landing'])],['末级承重',at(g['n'])],['拉开步幅',at(g['n']+q.small_steps)],['接回快跑',at(g['n']+q.small_steps+1)]]
    crest=np.abs(a.t[a.window]-at(g['top']+q.landing_steps//2))<.23
    assert np.isfinite(x).all() and np.min(x[crest,1])>q.highest*q.rise+.439
    return (x,a)if debug else x
