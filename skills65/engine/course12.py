"""M5 | A continuous clock for command-level pace changes, re-launch and turns.
No saved take, pose or timing match is required at generation. All lengths in m,
times in s, headings in degrees. levels = [(target pace, hold time [,intent])].
A hold is the time AFTER reaching the target speed. The controller adds ramps.
A 0 pace requests a real stop with a weight shift. It does not cut the timeline.
"""
from phase12 import *
from kin12 import smoother,EZ,EY,EX
from dataclasses import replace
from types import SimpleNamespace

@dataclass
class Course(Walk):
    gait:str='mix'
    version:str='D_multi'
    levels:tuple=((0.,.36),(3.25,1.45),(0.,.62))
    turns:tuple=()    # normalized path length, heading
    sharp:float=.5
    stance:float=.182
    pickup:float=1.0
    brake:float=1.0
    readiness:float=1.0
    def closed(self):
        super().closed()
        assert .105<=self.stance<=.32 and .0<=self.sharp<=1. and .0<=self.readiness<=1.15
        assert .54<=self.brake<=1.55 and .54<=self.pickup<=1.55
        return self

@lru_cache(1)
def tables():
    with np.load(model_folder()/'M5/change.npz',allow_pickle=False)as d:return dict(d)
def fetch(arr,knots,value):
    i=max(0,min(len(knots)-2,np.searchsorted(knots,value)-1))
    c=np.clip((value-knots[i])/(knots[i+1]-knots[i]),0.,1.)
    return mix(arr[i],arr[i+1],c)

def ramp(p,start,stop,t0):
    way=1 if stop>start else -1
    a,b=sorted([start,stop])
    i=int(way<0)
    table=tables()
    def val(tag):
        return fetch(fetch(table[tag][i],table['speed'],b),table['low'],a)
    dur,lag=val('timing')
    curve=val('pulse')
    z=table['time']
    limb=fetch(table['phase'][i],table['speed'],b)
    # Limit extrapolation outside the measured sustained running interval.
    mid=ease(b,1.29,2.54)
    rate=.65+.35*ease((b-a)/b,.02,.59)
    length=(1.23-.38*p.sharp)*rate
    length*=p.pickup if way>0 else p.brake
    dur=mix(.60,dur,mid)*length
    return SimpleNamespace(way=way,lo=a,hi=b,v0=start,v1=stop,t0=t0,t1=t0+2.*dur,tc=t0+dur,
             lag=lag,dt=dur,curve=curve,z=z,raw=limb,times=table['offset'],drive=mid)
def schedule(p):
    start=p.levels[0]
    assert len(p.levels)>1
    goal=[];stops=[];last=None;now=0.;nodes=[]
    for i,level in enumerate(p.levels):
        v,dwell=level[:2]
        power=level[2] if len(level)>2 else (.98*ease(v,4.20,5.34))
        assert 0.<=v<=6.6 and dwell>=0. and 0.<=power<=1.
        assert v==0. or v>.50
        if i:
            assert abs(last-v)>.026,'combine adjacent runs with identical speeds'
            evt=ramp(p,last,v,now)
            goal.append(evt);now=evt.t1
        if not v:
            stops.append(SimpleNamespace(before=(goal[-1]if i else None),after=None,at=now+dwell*.5))
        if i and last==0.:stops[-1].after=evt
        if not nodes or now-nodes[-1][0]>.0001:nodes.append((now,power))
        if dwell>.0001:nodes.append((now+dwell,power))
        if i>0:
            # Modulate effort before the full requested speed is reached.
            evt.from_power=nodes[-(3 if dwell>.0001 else 2)][1]
            evt.to_power=power
        last=v;now+=dwell
    rt=replace(p,seconds=now,burst=tuple(nodes)if max(a[1]for a in nodes)>.001 else ())
    return rt,goal,stops

def pace(a):
    p=a.p;t=a.t;v=a.q0+p.levels[0][0]
    hz=p.hz
    for cmd in a.ramps:
        x=(t-cmd.tc)/cmd.dt
        u=sample(cmd.z,cmd.curve[:,0],x)
        # Envelope roots and tails are flat for arbitrary sequences.
        ramp=cmd.drive*u+(1-cmd.drive)*ease(cmd.way*x,-.84,.84)
        ramp=(ramp if cmd.way>0 else 1.-ramp)
        full=np.interp(x,[-1.,1.],[0.,1.])
        ramp=ramp*ease(full,0.,.112)+(1-ramp)*ease(full,.89,1.)
        v+=(cmd.v1-cmd.v0)*ramp
        cmd.x=x
        cmd.gate=ease(x,-1.05,-.38)*(1-ease(x,.36,1.12))
        cmd.P=dict(zip(tables()['keys'],sample(cmd.z,cmd.curve,x).T))
    a.v=v=np.maximum(0.,smooth(v,.027*hz))
    a.s=integrate(v,t)
    a.route_length=float(a.s[a.window][-1]-a.s[a.pad])
    h=interpolate((a.s-a.s[a.pad])/max(a.route_length,.001),p.turns,p.heading)*RAD
    a.heading=h
    a.heading_speed=np.gradient(h,t)
    a.heading_slow=smooth(h,.092*p.hz)
    a.path=integrate(V(v*np.sin(h),a.q0,v*np.cos(h)),t)
    a.path-=a.path[a.pad].copy()
    for s in a.stops:
        s.pos=sample(t,a.path,[s.at])[0]
        s.h=sample(t,a.heading_slow,s.at)
        s.S=sample(t,a.s,s.at)
        for event in (s.before,s.after):
            if not event:continue
            plus=event.way>0
            high=event.hi
            # Find the push/brace footprint by remaining travel, not clip time.
            if plus:area=.27+.11*event.drive+.048*ease(high,3.1,5.11)
            else:area=.242+.071*event.drive+.064*ease(high,3.16,5.17)
            area=min(area,np.interp(event.tc,t,abs(a.s-s.S))+.128)
            time=np.interp(s.S+area*event.way,a.s,t)
            timing=event.tc+event.lag
            event.tm=mix(time,np.clip(timing,time-.043,time+.043),event.drive*.63)
            event.dist=abs(np.interp(event.tm,t,a.s)-s.S)
            event.stop=s

def step_clock(a):
    p=a.p;t=a.t;v=a.v;hz=p.hz
    # The entering steps and the outgoing steps anticipate a faster gait
    # without restarting a cycle or reaching run cadence while stationary.
    v0=np.interp(t-.19,t,v)
    v1=np.interp(t+.19,t,v)
    fast=np.maximum(v0,v1)
    a.pace_v=pv=np.maximum(.81,.62*v+.38*fast)
    a.runs=r=smooth(ease(.8*pv+.2*v1,1.52,2.46),.071*hz)
    freq=0.
    for name,weight in [(False,1.-r),(True,r)]:
        m=phase_model(name)
        freq+=weight*m.tempo(np.clip(pv,*m.v[[0,-1]]))
    if len(p.burst):
        from rush12 import request
        goal=np.interp(pv,[2.65,3.65,4.5,5.45,6.54],[179.,193.,201.,208.,218.])
        freq=mix(freq,goal,.44*request(p,t,v))
    rate=freq*p.tempo/60.*(1+p.life*(time_noise(t,a.seed,.92,.007)+time_noise(t,a.seed,1.69,.01)))
    # A braking support lasts long enough to take weight but does not pull
    # the following short recovery step into a slow-motion walk.
    nodes=[]
    for s in a.stops:
        for ev in (s.before,s.after):
            if ev is None:continue
            nodes.append(ev)
            shift=ev.way*(t-ev.tm)
            target=mix(1.68,3.05,ev.drive)*p.tempo
            active=ease(shift,-.64,-.285)*(1.-ease(shift,.054,.41))
            rate=mix(rate,target,active*.87)
    rate=smooth(rate,.067*hz)
    raw=integrate(rate,t)
    if not nodes:
        tau=raw-raw[a.pad]+2*p.phase
    else:
        x=np.array([r.tm for r in nodes]);u=np.interp(x,t,raw)
        # A constrained integer number of alternating footsteps inside
        # each run. Do not rush the last foot just to close a distance.
        tau=raw-u[0]
        for j,(left,right)in enumerate(zip(nodes,nodes[1:])):
            delta=u[j+1]-u[j]
            n=max(2,round(delta))
            if left.way<0:
                n=max(3,n)
                # Push with the rear foot after the prior braking stride.
                if n%2==0:n+=1 if delta>n else -1
            inv=(t-left.tm)/(right.tm-left.tm)
            adjustment=mix(np.clip(inv,0.,1.),ease(inv,0.,1.),.812)
            tau+=(n-delta)*adjustment
    a.tau=tau
    a.cad=a.c0=np.gradient(tau,t)*60.
    if np.min(a.cad)<.05:raise ValueError('infeasible sequence of full stops')
    for event in nodes:
        event.k=int(round(np.interp(event.tm,t,tau)))
        event.s=(-1 if p.left_lead else 1)*(-1 if event.k%2 else 1)
    for s in a.stops:
        s.sign=s.before.s if s.before else -s.after.s
        s.width=p.stance*(1.+.106*(s.before.drive if s.before else .0))
        s.bias=(.063+.092*s.before.drive if s.before else .068)
        s.warm=0.
        s.redirect=0.
        if s.after and s.before:
            # Very short pauses are transfers of support, not separate
            # standing commands. Blend attention *through* the change of course.
            i=s.before;j=s.after
            overlap=1.-smoother(j.tm-i.tm,1.,1.926)
            forward=min(i.drive,j.drive)
            s.warm=overlap*forward*p.readiness
            s.width+=.098*s.warm
            s.bias+=.096*s.warm
            s.redirect=np.clip(np.interp(j.tm+.077,t,a.heading)-np.interp(i.tm-.089,t,a.heading),-1.98,1.98)
            z=ease(t,i.tm-.132,s.at)*(1-ease(t,s.at,j.tm+.153))
            left=np.interp(i.tm-.073,t,a.heading);right=left+s.redirect
            ang=mix(left,right,smoother(t,i.tm-.283,j.tm+.143))
            a.heading_slow=mix(a.heading_slow,ang,.795*s.warm*z)
    a.phi=tau*.50+(.5 if p.left_lead else 0.)
    a.nodes=nodes

class CourseTime(Timeline):
    def __init__(self,p):
        p,self.ramps,self.stops=schedule(p)
        super().__init__(p)
    def angular(self,t):pace(self)
    def phase_profile(self):
        step_clock(self)
        self.decode()
        from course_pose12 import coordinate
        coordinate(self)
    def prepare(self):
        super().prepare()
        from steer12 import learned_turn
        learned_turn(self)
    def eu(self,k,v):return sample(self.tau,v,k)
    def event_time(self,k):return sample(self.tau,self.t,k)

def course(profile,debug=False):
    if isinstance(profile,dict):profile=Course(**profile)
    a=CourseTime(profile)
    from course_pose12 import finish
    y=finish(a)
    if not np.isfinite(y).all():raise ArithmeticError('non-finite pose')
    return (y,a) if debug else y
