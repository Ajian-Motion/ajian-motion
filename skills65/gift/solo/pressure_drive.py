"""I9. Walk against an opposing load on a moving surface.
The caller specifies a task and a route. No input skeleton example is needed.
All distances in metres. A positive heading/bearing points toward the actor's right.
"""
from dataclasses import dataclass
from types import SimpleNamespace as Record
import numpy as np
from scipy.interpolate import PchipInterpolator
from am import RAD,PI,HZ,LEG,EY
from am import mv,ry,smooth,V,clock,arr,length,unit,flat,yaw,tr
from pressure_field import both,asfields,load,infer,mirror
@dataclass(frozen=True)
class Push:
    seconds:float=5.
    speed:float=.954
    height:float=.936
    width:float=.316
    effort:float=.158
    low:float=.0
    direction:float=.0
    pull:bool=False
    hand:str='rail'
    speeds:tuple=()
    turns:tuple=()
    steering:tuple=()
    phase:float=.716
    tempo:float=1.
    model:str='context'
    steps:str='steps'
    plant:bool=True
    lanes:bool=False
    knee:float=.0
    window:tuple=()
    reach:bool=False
    release:bool=False
    impulse:float=1.
    settle:bool=False
    drift:float=.0
    steady:float=.0
    brace:float=.0
    clear:float=.0
    extension:float=None
    variation:float=.0
    seed:int=337
    def check(self):
        if not 0.<=self.drift<=1. or self.drift and (self.pull or abs(self.direction)>1.):raise ValueError('pressure motion drift requires forward push')
        if not 0.<=self.steady<=1. or (self.steady and (self.pull or abs(self.direction)>40.)):raise ValueError('steady is for forward surface pressure')
        if not 0.<=self.brace<=1.:raise ValueError('leaning support must be between 0 and 1')
        if self.brace and (self.pull or self.low>.38 or self.effort<.698 or self.hand=='rail'):raise ValueError('braced surface expects a resistant push and a high stance')
        if not 0.<=self.clear<=1.:raise ValueError('edge clearance')
        if not .0<=self.variation<=1.:raise ValueError('stride variation must be between 0 and 1')
        if self.extension is not None and not .53<=self.extension<=.96:raise ValueError('reach ratio must be between 0.53 and 0.96')
        if not 1.6<=self.seconds<=120.:raise ValueError('seconds must be between 1.6 and 120')
        minimum=.217 if self.steps=='ground' and self.effort>.72 and not self.pull and abs(self.direction)<26. else .397
        if not minimum<=self.speed<=1.94:raise ValueError('speed keys outside supported range')
        if not .15<=self.width<=.519:raise ValueError('distance between two grips')
        if not .61<=self.height<=1.29:raise ValueError('grip height')
        if not 0<=self.effort<=1 or not 0<=self.low<=1:raise ValueError('effort and crouch range 0 to 1')
        if not (0<=self.impulse<=1.)or not(0<=self.knee<=1.):raise ValueError('input strength outside range')
        if (self.reach or self.release)and not self.window:raise ValueError('reach and release require a motion window')
        if self.window and (len(self.window)!=2 or self.seconds>105.):raise ValueError('pressing interval')
        if self.hand not in ('rail','edge','surface'):raise ValueError('rail, edge or surface')
        if not .74<=self.tempo<=1.41 or not np.isfinite([self.phase,self.direction]).all():raise ValueError('invalid phase or tempo')
        return self
def curve(keys,t,v,s):
    if keys is None or not len(keys):return arr(v,len(t)).copy()
    y=np.array(keys,float)
    if y.ndim!=2 or y.shape[1]!=2 or len(y)<2 or not np.isfinite(y).all() or (np.diff(y[:,0])<=0).any():
        raise ValueError('specify increasing (seconds,value) points')
    return smooth(PchipInterpolator(y[:,0],y[:,1])(t.clip(*y[[0,-1],0])),HZ*s)
def integrate(z):
    return np.concatenate([np.zeros_like(z[:1]),np.cumsum(z[1:]+z[:-1],axis=0)*(.5/HZ)],axis=0)
def request(cmd):
    r=cmd.check()
    pad=round((6.8 if r.steps=='ground' and (r.speed<.543 or any(v<.54 for _,v in r.speeds))else 2.7)*HZ)
    n=round(r.seconds*HZ)+1
    t=np.arange(-pad,n+pad)/HZ
    speed=curve(r.speeds,t,r.speed,.105)
    minimum=.217 if r.steps=='ground' and r.effort>.72 and not r.pull and abs(r.direction)<26. else .397
    if speed.min()<minimum or speed.max()>1.94:raise ValueError('speed keys outside supported range')
    heading=curve(r.turns,t,.0,.142)*RAD
    relative=curve(r.steering,t,r.direction,.134)*RAD
    B=ry(heading);local=V(np.sin(relative),.0,np.cos(relative))
    rate=smooth(np.gradient(heading)*HZ,.132*HZ)
    # The curve is specified at the average actor lane. A wheeled cart
    # enters a corner in front of the body, before the pelvis has arrived.
    progress=mv(B,local*speed[:,None])
    route=integrate(progress)
    route-=route[pad].copy()
    off=.421+.224*r.effort
    contact=route+mv(B,[.0,r.height,off])
    control=np.column_stack([t*0.,speed/LEG,local[:,2],local[:,0],rate,
                       (t*0.+r.height+(.024 if r.hand!='surface'else -.026))/LEG,
                       (t*0.+r.width+.024)/.421,t*0.+r.effort,t*0.+r.low,t*0.+(-1. if r.pull else 1.)])
    return Record(cmd=r,t=t,n=len(t),use=slice(pad,pad+n),tau=slice(0,len(t)),
        forward=local,vel=progress,v=speed,axis=route,heading=heading,turn=rate,B=B,grip=contact,X=control)
def rate_curve(u,body):
    # Average out periodic terms before integrating the clock. Sample controls
    # sparsely since slope, pressure and direction are slower than the gait.
    slots=np.unique(np.r_[np.arange(0,u.n,5),u.n-1])
    a=np.repeat(u.X[slots],9,axis=0)
    a[:,0]=np.tile(np.arange(9)/9.,len(slots))
    rate=both(a,body)[0][:,-1].reshape(len(slots),9).mean(1)
    hz=np.interp(u.t,u.t[slots],rate)
    return np.clip(np.maximum(smooth(hz*u.cmd.tempo,.19*HZ),u.v/(LEG*1.988)),(.188 if u.cmd.steps=='ground'else .428),1.329)
def process(cmd):
    u=request(cmd)
    predictor=load(cmd.model)if isinstance(cmd.model,str)else cmd.model
    steps=load(cmd.steps) if isinstance(cmd.steps,str)else cmd.steps
    u.hz=rate_curve(u,predictor)
    z=integrate(u.hz)
    u.phase=u.X[:,0]=z-z[u.use.start]+cmd.phase
    if cmd.window:
        from pressure_start import motion,acclimate
        motion(u)
    if cmd.variation:
        from pressure_beats import schedule_beats,apply_beats
        schedule_beats(u)
    if cmd.drift:
        from pressure_pace import prepare,posture
        prepare(u)
    values,left,right=both(u.X,predictor)
    u.body=asfields(smooth(values,1.58))
    u.part={k:asfields(smooth(a,1.1))for k,a in ((-1,left),(1,right))}
    if cmd.brace:
        # Exclusive leg transfer. Retain the original learned rate and upper-body model.
        if np.min(u.forward[:,2])<.76:raise ValueError('forward brace only')
        _,a,b=both(u.X,'brace')
        for s,y in [(-1,a),(1,b)]:
            part=u.part[s];gain=cmd.brace
            part.ankleZ+=gain*(smooth(y[:,18],1.2)-part.ankleZ)
            part.roll+=gain*(smooth(y[:,15],1.2)-part.roll)
    if cmd.steady:
        from pressure_steady import steady
        steady(u)
    if cmd.variation:apply_beats(u)
    if cmd.extension is not None:
        # One optional working distance requested by the author. Retain
        # learned left/right differences and the cyclic action around it.
        baseline=np.median(.5*(u.part[-1].reach[u.use]+u.part[1].reach[u.use]))
        delta=cmd.extension-baseline
        for y in u.part.values():y.reach+=delta
    if cmd.steady:
        from pressure_steady import transition,inertia
        inertia(u)
    if cmd.drift:posture(u)
    if cmd.window:
        acclimate(u)
        if cmd.steady:transition(u)
    u.timings={s:infer(x,steps)for s,x in ((1,u.X),(-1,mirror(u.X)))}
    return u
