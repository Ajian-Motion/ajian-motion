"""Follow a wrist rhythm without changing its path. One strictly monotone
clock drives the whole pose, hand, attention and prop together. The static
table, total duration and contact instant are invariant."""
from elbow_space13 import *
from pace_field13 import PHASE,expected
from scipy.integrate import cumulative_trapezoid
@dataclass
class TimedShelf(SwingShelf):
    curve:float=.68
    close_in:float=.22
    elbow:float=.892
    timing:float=.35
    rest:float=.502
    backstep:float=1.
    meter:float=.891
    outgoing:float=.823
    span:float=.516
    borrow:float=.381
    even:float=.36
    def closed(self):
        super().closed()
        if any(not .0<=k<=1. for k in (self.meter,self.outgoing,self.span,self.borrow,self.even)):
            raise ValueError('Timing values are fractions')
        return self
def exposure(u,flow,touch):
    c=cumulative_trapezoid(flow,u,initial=0.)
    return mix(c/max(.0001,c[-1]),u,touch)
def scheduled(a,meter):
    t=a.t;d=a.dt;q=a.p
    if q.meter<.001 or high_table(a)<.0001 or a.stow:return t
    rate=q.meter*high_table(a)
    before=a.d
    after=a.back
    w=estimate(a.root,a.r,35)
    w=smooth(w,.023*a.hz)
    speed=length(np.gradient(w,t,axis=0))
    # Predict progress for the task, then find the time at which the
    # current wrist has travelled the same fraction of its own path.
    shape=expected(a.transfer.args,meter)
    proposed=t.copy()
    u=np.linspace(0.,1.,201)
    slack=.068+.372*q.even
    for j,sign,base in ((0,-1.,before),(1,1.,after)):
        active=sign*d>=-.00001
        length0=base*(.866+.321*q.span)
        step=ease(a.step,.0,.246)
        # The empty arm needs extra space if it initially hangs at the side.
        bare=(j==0 and not a.placing)or(j==1 and a.placing)
        length0=min(length0,(t[-1]-a.c if j else a.c)*.959)
        pad=q.borrow*min(.172,length0*.201)*(.893 if bare else .591)
        pad*=1.-step*(.25 if j else .51)
        real=length0+pad
        old=np.interp(a.c+length0*u*sign,t,speed)
        want=np.interp(u,PHASE,shape[j])
        src=exposure(u,old,slack);dst=exposure(u,want,slack)
        match=np.interp(dst,src,u)*length0
        ti=abs(d[active])
        # Outside the measured travel, take a little extra room to
        # return to the existing clock, without changing the next task.
        mapped=np.interp(ti,real*u,match)
        outside=ease(ti,real,real+.416)
        mapped=np.where(ti>real,ti-pad*(1.-outside),mapped)
        amount=rate*(1. if not j else q.outgoing)
        proposed[active]+=sign*amount*(mapped-ti)
    # Taper excessive rate change at the contact point. Project the
    # integrated speed on each side back to the same exact duration.
    intervals=np.diff(t)
    u=.5*(d[:-1]+d[1:])
    velocity=smooth(np.diff(proposed)/intervals,.033*a.hz)
    bound=1.+.423*(1.-.166*ease(a.step,.0,.193))
    scale=ease(abs(u),.0,.182)*.806+.194
    for j in [-1.,1.]:
        side=(j*u>.0)
        r=velocity[side]-1.
        factor=scale[side]
        band=abs(u[side])/(before if j<0 else after)
        roi=.004+smoother(band,.0,.295)*(1.-smoother(band,1.,1.596))
        lo=-1.;hi=1.
        for k in range(24):
            m=.5*(lo+hi)
            gain=np.clip(r+m*roi,-.464,bound-1.)
            if np.sum(gain*factor)>0.:hi=m
            else:lo=m
        velocity[side]=1.+gain*factor
    # A final gentle filter avoids a hard kink at the speed bounds.
    velocity=smooth(velocity,.014*a.hz)
    for sign in [-1.,1.]:
        mask=u*sign>.0
        w=velocity[mask]
        w=w+(1.-np.mean(w))
        velocity[mask]=w
    time=np.r_[t[0],t[0]+np.cumsum(velocity*intervals)]
    if abs(time[a.grasp]-a.c)>2.e-6 or np.any(velocity<.511):raise ArithmeticError('Timing map')
    time[0]=t[0];time[-1]=t[-1];time[a.grasp]=a.c
    return time
def apply_clock(x,a,tau):
    t=a.t
    if np.max(abs(t-tau))<1.e-8:return x
    x=sample(x,tau,t)
    pp,world=fk(mirror(x)if a.sign<0 else x)
    a.root=pp[1];a.r=world
    def shift(v):return CubicSpline(t,v,axis=0)(tau)
    for key in ('grip','engage','ret','path','guide','eyeWeight','influence','hold','restPoint','progress','plant'):
        if hasattr(a,key):setattr(a,key,shift(getattr(a,key)))
    for key,v in vars(a.profile).items():setattr(a.profile,key,shift(v))
    a.profile.axis=unit(a.profile.axis)
    a.contact.tip=pp[35];a.contact.elbow=pp[34];a.contact.hand=world[35]
    a.contact.point=holding_point(world,a.root,1,a.profile)
    a.contact.axis=mv(world[35],a.profile.axis)
    a.contact.delta=length(a.contact.point-a.path)
    a.events=[[k,float(np.interp(s,tau,t))]for k,s in a.events]
    object_track(a)
    return x
def serve(cfg,debug=False,trained=None,meter=None):
    p=TimedShelf(**cfg)if isinstance(cfg,dict)else cfg
    x,a=cupboard(p,True,trained)
    a.clock=scheduled(a,meter)
    x=apply_clock(x,a,a.clock)
    return (x,a)if debug else x
