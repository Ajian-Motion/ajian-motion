"""M9.1 | Let the free thigh travel under the rotating pelvis.
Use foot contacts, exit velocity and turn angle to time heel return.
The ankle path is independent of knee steering during stance.
"""
from paced_bend13 import *
from dataclasses import dataclass
@dataclass
class Recovery:
    sweep:float=.219
    knee:float=-.094
    heel:float=.261
    cross:float=.02
    strength:float=.984
    shift:float=.0
    peak:float=.456
    settle:float=0.
    inertia:float=0.
    heel_turn:float=0.
    follow_line:float=0.
    lift:float=0.
    follow_pole:float=0.
class RecoveryClock(MidStep):
    def __init__(self,q,d,b,z):
        self.recovery=z
        super().__init__(q,d,b)
    def stride_rate(self,rate,u):
        r=self.recovery
        # Share the extra time between free swing and the following stance.
        # Do not interrupt the loading contact or phase-lock later strides.
        g=np.exp(-.5*((u-.368)/.154)**2)
        weight=ease(self.cut.v,1.65,2.61)*(1.-ease(self.cut.v,3.56,4.64))
        return rate*(1.-r.settle*weight*g)
def follow_through(a,feet,hip,z):
    # Centre the receiving leg under the exit path while the former
    # support clears behind it. Translate one complete support patch.
    d=a.cut;s=d.land;t=a.t
    chain=feet[1 if s>0 else 0]
    follow=feet[0 if s>0 else 1]
    hit=min(chain['anchors13'],key=lambda row:abs(row[3]))
    next0=next(k for k,row in enumerate(follow['anchors13']) if row[0]>hit[0])
    rev=follow['anchors13']
    prev,current,future=rev[next0-1:next0+2]
    i,j=current[:2];on=prev[1];off=future[0]
    enter=smoother(t,t[on],t[i])
    exit=1.-smoother(t,t[j],t[off])
    arc=enter*exit
    weight=(1.-ease(abs(d.curve)/RAD,104.,134.))*ease(abs(d.curve)/RAD,52.,86.)*ease(d.v,1.62,2.78)*float(d.outside)
    delta=s*z.follow_line*weight*mv(ry(a.h[(i+j)//2]),EX)
    follow['ank']+=arc[:,None]*delta
    k=69 if s>0 else 83
    # Ease the knee pole toward the line of travel as the stance changes.
    pole=follow['pole']
    follow['pole']=mix(pole,-s*.042,arc*z.follow_pole*weight)
def unweight(a,r,z):
    d=a.cut
    f=a.feet[0 if d.land<0 else 1]
    hit=min(f['anchors13'],key=lambda row:abs(row[3]))
    front=min([v for v in f['anchors13']if v[0]>hit[1]],key=lambda row:row[0])
    i=hit[1];j=front[0];s=f['s']
    u=(a.t-a.t[i])/max(.186,a.t[j]-a.t[i])
    speed=ease(d.v,1.703,3.171)
    diff=ease(abs(d.curve)/RAD,46.,86.)
    wave=smoother(u,-.016,.463+z.shift)*(1.-smoother(u,z.peak+z.shift,.991))
    clear=smoother(u,.0,.292)*(1.-smoother(u,.622,1.))
    force=(.545+.465*speed)*(.624+.376*diff)
    turning=(1.-ease(abs(d.curve)/RAD,106.,137.))
    force*=turning
    easeOff=smoother(u,-.471,.237)*(1.-smoother(u,.612,1.268))
    neutral=s*(z.knee*easeOff+.026*(1.-easeOff))
    # Alignment of the upper leg is independent of the yaw of the free foot.
    # Guide the knee back towards neutral as the step comes through.
    p=neutral-a.y['hip_yaw']*.048
    f['pole']=mix(f['pole'],p,z.strength*easeOff*turning)
    j0=69 if s<0 else 83
    hip=a.root+mv(r[1],L[j0])
    local=mv(tr(a.R),f['ank']-hip)
    speed0=.978+.088*(a.request.exit-2.51)
    limit0=np.clip(speed0,.82,1.089)*force
    lag=z.sweep*limit0*wave
    local[:,2]-=lag
    local[:,0]-=s*clear*z.cross*limit0
    local[:,1]+=z.lift*wave*limit0
    # Respect both bone lengths throughout the airborne interval.
    reach=length(L[j0+1])+length(L[j0+2])
    minimum=np.sqrt(np.maximum(.037,(reach*.985)**2-local[:,2]**2-local[:,0]**2))
    lift=.007*np.logaddexp(0.,(-local[:,1]-minimum)/.007)
    free=smoother(u,.0,.209)*(1.-smoother(u,.818,1.))
    local[:,1]+=lift*free
    f['ank']=hip+mv(a.R,local)
    heel=z.heel*wave*force
    f['p']+=heel;f['toe']+=heel*.911
    f['yaw']-=s*z.heel_turn*wave*force
    a.exitSwing=dict(t0=float(a.t[i]),t1=float(a.t[j]),peak=float(a.t[i]+(a.t[j]-a.t[i])*.465))
    solve_legs(a,a.feet,r)
def rolling_bend(p,debug=False,*,model=None):
    q=Redirect(**p) if isinstance(p,dict) else p
    if not (2.15<=q.speed<=3.81 and 1.98<=q.exit<=3.66 and 64<=abs(q.degrees)<=113 and not q.pause):
        raise ValueError('The moving turn requires a continuous moderate-speed exit')
    if q.side=='in':raise ValueError('This bend uses the outside leg to brake')
    z=Recovery(.219,-.085,.36,.019,settle=.169,inertia=.069,heel_turn=.092,follow_line=.1,lift=.031,follow_pole=.78)
    return elastic(replace(q,side='out'),debug,model=model,recovery=z)
def elastic(p,debug=False,*,model=None,style=None,recovery=None):
    q=Redirect(**p)if isinstance(p,dict)else p
    if model is None:model=learned()
    c=style or Compression()
    z=recovery or Recovery()
    b=calibration(q,foot_choice(q,model))
    b=replace(b,foot_at=b.foot_at-c.delay*1.478)
    from functools import partial
    a=prep(q,model,b,leg_clock=partial(RecoveryClock,z=z))
    if z.inertia:
        d=a.cut
        lag=z.inertia*np.exp(-.5*((d.u-.369)/.235)**2)*d.active
        d.hip=np.interp(a.t-lag,a.t,d.hip)
        d.rib=np.interp(a.t-lag*.84,a.t,d.rib)
        d.neck=np.interp(a.t-lag*.54,a.t,d.neck)
    heading_clock(a,c)
    r=stepper(a,b,c,plant=partial(follow_through,z=z))
    knees_before_exit(a,r,b)
    unweight(a,r,z)
    x=finish(a,r)
    return (x,a)if debug else x
