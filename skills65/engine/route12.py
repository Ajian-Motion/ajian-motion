"""Distance-driven paths, starts, stops and steering. Different body parts
prepare on overlapping clocks inferred from the event study. No motion file input.
"""
from body12 import *
from kin12 import smoother,EZ,EY,ID
from feet12 import foot_plan,rocker,vertical,straight_hip,solve_legs
from couple12 import joint_solve
import math
@dataclass
class Travel(Walk):
    distance:float=4.65
    # fractions of the walking section and commanded values
    pace_profile:tuple=()
    bearing_profile:tuple=()
    wait:float=.38
    settle:float=.77
    steps:int=0
    stance:float=.176
    stop_bias:float=.021
    course:str='flat'
    quick:float=0.
    incline:float=0.
    def closed(self):
        super().closed()
        assert self.distance>=.28 and self.wait>=.0 and self.settle>=.0
        assert 0.12<=self.stance<=.31
        return self
@lru_cache(None)
def event_table():
    with np.load(model_folder()/'M2/events.npz')as f:return dict(f)
class Event:
    def __init__(self,stop,v):
        d=event_table()
        z=d['halt'if stop else 'init'];speed=d['speeds']
        self.curve=CubicSpline(speed,z,axis=0)(np.clip(v,*speed[[0,-1]]))
        self.grid=d['grid'];self.names=d['names'].tolist()
    def sample(self,s):
        y=PchipInterpolator(self.grid,self.curve,axis=0)(np.clip(s,self.grid[0],self.grid[-1]))
        return dict(zip(self.names,y.T))
def running(p,v):
    if p.gait=='walk':return np.zeros_like(v)
    if p.gait in ('run','sprint'):return np.ones_like(v)
    return ease(v,1.71,2.35)
def event_guide(p,k,grain=60):
    tau=np.linspace(-3.0,k+3.5,int(round((6.5+k)*grain))+1)
    u=np.clip((tau+.31)/(k+.91),0,1)
    base=interpolate(u,p.pace_profile,p.speed)
    v0,v1=base[0],base[-1]
    on=Event(False,v0).sample(tau)
    off=Event(True,v1).sample(tau-k)
    r=running(p,base)
    cad=base*0
    for rr,amount in [(False,1-r),(True,r)]:
        if amount.max()<=.00001:continue
        f=phase_model(rr)
        cad+=f.tempo(np.clip(base,*f.v[[0,-1]]))*amount
    # Breathe across steps, never randomly per frame.
    cad*=p.tempo*(1+time_noise(tau,np.random.default_rng(p.seed),2.12,.014)*p.life)
    pace=60/cad
    pace*=1.+(.056+.13*r)*np.exp(-((tau+.12)/1.04)**2)+(.139+.21*r)*np.exp(-((tau-k-.52)/1.12)**2)
    t=integrate(pace,tau)
    t-=np.interp(-1.53,tau,t)
    start=on['v'];end=off['v']
    start=mix(start,ease(tau,-1.33,.64),.19)
    end=mix(end,1-ease(tau-k,-.70,1.32),.16)
    # The captured source and AC02 have different reach and terminal foot spacing.
    # Anticipate the first/last wider footprints. Move the speed profile rather
    # than stretching the leading knee after its ankle is already in contact.
    idx0=tau<=0; idx1=tau>=k
    def shift(ev,cap,where,init):
        lo=0.;hi=1.35
        for _ in range(11):
            val=.5*(lo+hi)
            q=np.interp(tau+(-val if init else val),tau,ev)
            area=np.trapz((base*q)[where],t[where])
            if area>cap:lo=val
            else:hi=val
        return np.interp(tau+(-hi if init else hi),tau,ev)
    start=shift(start,.286+.033*r[0],idx0,True)
    end=shift(end,.294+.069*r[-1],idx1,False)
    vel=base*start*end
    total=np.trapz(vel,t)
    return tau,t,base,vel,total
def plan(p):
    assert p.distance>.20
    if p.steps>0:candidates=[p.steps-1]
    else:
        guess=5
        for _ in range(3):
            expected=event_guide(p,guess,32)[-1]
            guess=max(0,round((guess+1)*p.distance/expected-1))
        candidates=range(max(0,guess-1),guess+2)
    sel=[]
    for n in candidates:
        tau,t,base,vel,total=event_guide(p,n)
        sel.append((abs(np.log(total/p.distance)),n,tau,t,base,vel,total))
    _,n,tau,t,base,vel,total=min(sel,key=lambda s:s[0])
    scale=p.distance/max(total,.01)
    # Share a small mismatch between the actual step length and the cadence.
    time_scale=np.clip(scale**.54,.919,1.097)
    t=t*time_scale
    vel=vel*scale/time_scale
    duration=p.wait+np.interp(n+1.96,tau,t)+p.settle
    return dict(n=n,tau=tau,t=t+p.wait,speed=vel,base=base,adjust=scale,seconds=duration)
def extend(xp,fp,x):
    z=np.interp(x,xp,fp)
    z+=np.minimum(0,x-xp[0])*(fp[1]-fp[0])/(xp[1]-xp[0])
    z+=np.maximum(0,x-xp[-1])*(fp[-1]-fp[-2])/(xp[-1]-xp[-2])
    return z
class TravelTime(Timeline):
    def __init__(self,p):
        from dataclasses import replace
        self.blue=plan(p)
        self.n=self.blue['n']
        super().__init__(replace(p,seconds=self.blue['seconds']))
    def angular(self,t):
        p=self.p
        b=self.blue
        self.tau=u=extend(b['t'],b['tau'],t)
        v=np.interp(t,b['t'],b['speed'])
        self.v=v=v*p.distance/np.trapz(v,t)
        self.s=integrate(v,t)
        self.pace_v=np.interp(t,b['t'],b['base'])
        h=interpolate(self.s/p.distance,p.bearing_profile,p.heading)*RAD
        self.heading=h
        self.heading_speed=np.gradient(h,t)
        self.heading_slow=smooth(h,.092*p.hz)
        self.path=integrate(V(v*np.sin(h),self.q0,v*np.cos(h)),t)
        self.i_start=Event(False,self.pace_v[0]).sample(u)
        self.i_stop=Event(True,self.pace_v[-1]).sample(u-self.n)
    def phase_profile(self):
        p=self.p
        self.runs=running(p,self.pace_v)
        self.first_sign=-1 if p.left_lead else 1
        self.last_sign=self.first_sign*(-1 if self.n%2 else 1)
        self.c0=self.cad=np.gradient(self.tau,self.t)*60
        self.phi=self.tau*.5+(.5 if p.left_lead else 0.)
        self.decode()
    def prepare(self):
        super().prepare()
        # Non-periodic preparation and recovery, no re-triggered idle frames.
        p=self.p;u=self.tau;d=u-self.n;t=self.t;n=self.n
        s=self.first_sign;end=self.last_sign
        on,off=self.i_start,self.i_stop
        g0=ease(u,-1.30,.76)
        g1=1-ease(d,-.115,1.46)
        w=g0*g1
        hard=ease(u,-.66,.47)*(1-ease(d,-.31,.96))
        idle=1-w
        self.walkweight=w
        self.armlife=ease(u,-.89,1.32)*(1-ease(d,.075,1.75))
        self.ratio=limit(self.ratio,.84,1.087,.012)
        self.set_turn()
        # Weight is placed over the support side before the free foot advances.
        idle_sway=(.011*np.sin(1.58*t+.26)+.0029*np.sin(2.52*t-.9))*p.life
        sw0=s*on['sway']*.75
        sw1=end*off['sway']*.72
        sw=mix(s*p.stop_bias*.57+idle_sway,sw0,smoother(u,-1.87,-.72))
        sw=mix(sw,self.sway,smoother(u,-.21,.74))
        sw=mix(sw,sw1,smoother(d,-.52,.22))
        sw=mix(sw,-end*p.stop_bias+idle_sway*.65,smoother(d,1.,2.13))
        self.sway=sw
        self.depth=self.depth*hard+.002*idle*np.sin(1.92*t)
        self.root=self.path+mv(self.R,V(sw,0,self.depth))
        # A very small breath is independent of the walk cycle.
        self.vertical*=w
        btm=smoother(u,-1.48,-.65)*(1-smoother(u,-.08,.84))
        top=smoother(d,-.61,.18)*(1-smoother(d,.48,1.65))
        self.extra_lean=self.extra_lean+btm*(2.9*RAD+on['pitch']*.71)+top*(-1.2*RAD+off['pitch']*.42)
        self.extra_lean=self.extra_lean+2.64*RAD*smoother(u,-.24,.35)*(1-smoother(u,.50,1.84))
        self.pose_lead=self.pose_lead+on['chest']*s*btm*.31+end*top*off['chest']*.31
        self.gaze_lead=self.gaze_lead+RAD*(1.74*s*btm-2.3*end*top)
        self.extra_side=self.extra_side+-sw*1.07*idle
        self.bias=self.bias+.0016*idle*np.sin(1.85*t)
        self.eyes=self.eyes+RAD*(1.31*btm+.9*top)
        # Turn readiness belongs to the route; resting torso still has asymmetry.
        lr=mix(s,end,ease(u,-.56,self.n+.31))
        restyaw=lr*.041+np.sin(1.83*t)*.013
        f=self.y
        f['hip_yaw']=w*f['hip_yaw']+idle*restyaw-.034*lr*top
        f['chest_yaw']=w*f['chest_yaw']+idle*(restyaw*.54+.026*np.sin(1.22*t+.62))-.032*end*np.exp(-((d-.59)/.34)**2)
        f['hip_roll']=w*f['hip_roll']+(1.-w)*sw*1.29
        f['chest_roll']=w*f['chest_roll']-(1-w)*sw*.76
        f['side_bend']*=w
        f['neckx']*=w
        f['pitch']=mix(-.024+.009*np.sin(1.68*t),f['pitch'],w)
        self.rest=idle
        self.end_motion=top
        self.btm=btm
        from rest12 import stand_bounds
        stand_bounds(self)
    def set_turn(self):
        from steer12 import learned_turn
        learned_turn(self)
    def event_time(self,k):
        return sample(self.tau,self.t,k)
    def eu(self,k,v):
        return sample(self.tau,v,k)
def anchor(a,s,k):
    # Footprint coordinates are derived from the requested path, not a captured trajectory.
    k=np.asarray(k)
    moment=k+.365
    base=a.eu(moment,a.path)
    x=a.eu(moment,a.get(s,'ax')*LEG*s+a.sway)
    z=a.eu(moment,a.get(s,'az')*LEG*a.ratio+a.depth)
    wd=limit(s*x,.037,.067,.008)*a.p.stride_width
    h=a.eu(moment,a.h)
    roll=a.eu(moment,a.get(s,'footy'))
    delta=a.eu(moment,a.heading_speed)
    # Avoid narrowing the stance at the cost of an inside crossover.
    w=wd+np.minimum(.023,.012*abs(delta))
    rel=V(s*w,0,limit(z,-.087,.124))
    if hasattr(a,'outside'):
        rel[:,0]-=a.eu(moment,a.outside)
    pos=base+mv(ry(h),rel)
    heading=h+limit(roll,-.02,.19)*s*.79
    # Positions at rest place weight a little ahead of the ankles.
    startpos=a.path[0]+ry(a.h[0])@np.array([a.p.stance*.5*s,0.,-.039-.023*a.first_sign*s])
    endpos=a.path[-1]+ry(a.h[-1])@np.array([a.p.stance*.50*s,0.,-.043+.057*a.last_sign*s])
    pos=np.where((k<0)[:,None],startpos,pos)
    pos=np.where((k>=a.n)[:,None],endpos,pos)
    heading=np.where(k<0,a.h[0]+s*.129+a.first_sign*.037,heading)
    heading=np.where(k>=a.n,a.h[-1]+s*.116-.052*a.last_sign,heading)
    return pos,heading
def route_foot(a,s):
    f=foot_plan(a,s)
    t=a.t;u=a.tau;d=u-a.n;r=a.runs
    lead=(s==a.first_sign);finish=(s==a.last_sign)
    offset=0 if lead else 1
    # From planted contact to the next on the same side.
    k=2*np.floor((u-offset)*.5-.18)+offset
    w=(u-k)/2.
    pos0,h0=anchor(a,s,k)
    pos1,h1=anchor(a,s,k+2)
    on,off=a.i_start,a.i_stop
    first=1-ease(u,.02,.30) if lead else 1-ease(u,-.30,.31)
    last=ease(d,-.26,.066) if finish else ease(d,-.12,.19)
    alive=(1.-first)*(1.-last)
    # Pitch and clearance arise from the measured first/final swing; each side has its own timing.
    p0=(on['rtoe']*smoother(u,-1.14,-.78)*(1.-ease(u,.0,.22))) if lead else on['ltoe']*smoother(u,-.50,.11)
    p1=off['rtoe']*(1-ease(d,-.09,.15))if finish else off['ltoe']*(1-ease(d,.54,1.01))
    f['p']=p=mix(mix(f['p'],p0,first),p1,last)
    f['toe']=b=mix(mix(f['toe'],p0*(.42 if lead else .09),first),p1*(.42 if not finish else 1.),last)
    h,roll=rocker(p,b)
    # Reconstruct swing progress from the learned sole path in unwrapped phase.
    step_m=a.pace_v*120/np.maximum(a.cad,55)
    local_forward=(a.get(s,'az')*LEG*a.ratio+a.y['depth']*LEG-roll)/step_m
    reference=a.eu(k+.365,local_forward)
    advance=np.clip(w-.1825+local_forward-reference,0.,1.)
    free=ease(w,.515-.189*r,.65-.167*r)
    arrive=ease(w,.915+.044*r,1.012+.094*r)
    progress=advance*free*(1.-arrive)+arrive
    if lead:progress=np.where(k==-2,on['progress'],progress)
    if not finish:progress=np.where(k==a.n-1,off['progress'],progress)
    # Before the first strike and after the final one, both footprints are
    # identical. At rest the old cyclic swing could still shift a planted foot.
    active=(k>=-2)&(k<a.n)
    progress=np.where(active,progress,0.)
    depart=active&(k<0)
    land=active&(k+2>=a.n)
    # Eliminate movement across a flat sole. Preserve the weight transfer and
    # toe roll after liftoff. A running lead foot has to brake before strike.
    intro=ease(progress,.003,.116)
    progress=np.where(depart,progress*intro,progress)
    if finish:
        at_end=ease(d,-.19,.027+.017*r)
    else:
        at_end=ease(d,.64,.987)
    progress=np.where(land,mix(progress,1.,at_end),progress)
    # Upper/lower event envelope for ankle altitude and knee aim.
    lift0=on['flight'] if lead else np.maximum(0.,on['lift_l']-.006)*ease(u,-.06,.28)
    lift1=off['flight']if not finish else np.maximum(0.,off['lift_r']-.005)*(1-ease(d,-.12,.02))
    lift=mix(mix(f['lift'],lift0,first),lift1,last)
    # During the two bookend swings the shoe must clear the ground as the
    # limb travels. Keep a shallow arc until the last few cm before contact.
    step_dist=length(pos1-pos0)
    margin=progress*(1-progress)*step_dist
    low=.022*ease(margin,.0,.068)
    flight=.0019*np.logaddexp(0,(low-lift)/.0019)
    lift=lift+flight*ease(margin,.0,.018)*(depart|land)
    m=ease(progress,0,1)
    # Side path curves away from the loaded ankle rather than lifting a straight rigid leg.
    flex=4*progress*(1-progress)
    hdir=mix(h0,h1,m)
    spread=s*.022*flex
    # When the turn is sharp let the swing trace the corner, instead of cutting across both legs.
    arc=length(pos1-pos0)/5*np.sin(np.clip(h1-h0,-1.33,1.33))*flex
    mid=mix(pos0,pos1,progress[:,None])
    foot_yaw=hdir+flex*s*.052
    goal=mid+mv(ry(hdir),V(spread-arc,0,0))+mv(ry(foot_yaw),V(0,0,roll))
    goal[:,1]=h+lift
    f['ank']=smooth(goal,.014*a.p.hz)
    f['yaw']=foot_yaw
    f['floor']=h;f['lift']=lift
    f['lock']=1.-ease(flex,.012,.19)
    f['anchor']=mid
    f['rom']=progress
    f['k']=k
    f['pole']=s*limit(f['pole']*s,-.24,.32)*a.walkweight+.078*s*a.rest
    idle_knee=(.217+.042*(-s)*a.sway/.045)+.011*np.cos(a.t*1.29+.45*s)
    if lead:k0=mix(idle_knee,on['rknee'],smoother(u,-1.31,-.71))
    else:k0=mix(idle_knee,on['lknee'],smoother(u,-1.16,-.32))
    k1=mix(off['rknee' if finish else 'lknee'],idle_knee,smoother(d,.59,1.46))
    f['bend']=limit(mix(mix(f['bend'],k0,first),k1,last),.109,2.5)
    rest_knee=a.rest_signal[('r' if s>0 else 'l')+'_knee']
    f['bend']=mix(f['bend'],rest_knee,1.-smoother(u,-1.76,-.84)+smoother(d,1.01,1.90))
    return f
def route_body(a):
    feet=[route_foot(a,s)for s in (-1,1)]
    from steer12 import separate
    separate(a,feet)
    r={0:np.broadcast_to(ID,(len(a.t),3,3)),1:straight_hip(a)}
    vertical(a,feet,r[1])
    joint_solve(a,feet,r[1])
    solve_legs(a,feet,r)
    a.feet=feet
    torso(a,r)
    arms(a,r)
    a.world=r
    return fixq(from_world(a.root,r)[a.window].copy())
def travel(cfg,debug=False):
    if isinstance(cfg,dict):cfg=Travel(**cfg)
    tl=TravelTime(cfg)
    out=route_body(tl)
    assert np.isfinite(out).all()
    return (out,tl)if debug else out
