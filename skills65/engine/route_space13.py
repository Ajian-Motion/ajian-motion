"""S10 | Recover the booked running distance without stretching time,
teleporting a prop or smearing the two flight windows. The extension field
is applied at a material coordinate on the route. A planted foot samples
the same coordinate while the pelvis moves over it.
"""
from route_mix13 import *
from feet12 import bend_chain
from action12 import envelope

def arc(x,h):
    centre=smooth(x[:,:3],h*.047)
    delta=flat(np.diff(centre,axis=0))
    speed=length(delta)
    return np.r_[0.,np.cumsum(speed)]
def horizontal(q):
    r=np.array(q,copy=True)
    r[...,1]=0.
    return r

def stretch_map(x,h,t,on,off,goal,limit=.182,leave=.19,enter=.186):
    # Smooth the horizontal velocity that represents the course. Do not
    # amplify the small sideways wobble of the pelvis.
    u=smooth(x[:,:3],h*.112)
    dx=horizontal(np.diff(u,axis=0))
    leg=off-on
    alpha=np.minimum(.261,leg*.169)
    tick=(t[1:]+t[:-1])*.5
    accept=smoother(tick,on+leave,on+leave+alpha)*(1.-smoother(tick,off-enter-alpha,off-enter))
    field=np.r_[np.zeros((1,3)),np.cumsum(accept[:,None]*dx,axis=0)]
    ref=arc(x,h)
    distance=lambda path:float(np.interp(off,t,path)-np.interp(on,t,path))
    nominal=distance(ref)
    excess=goal-nominal
    reach=np.sum(length(accept[:,None]*dx))
    if reach<.236:raise ValueError('too little running space to preserve the two obstacles')
    scale=float(np.clip(excess/reach,-limit,limit))
    # Arc length is measured after blending. Use the same smoothed measure
    # for both the request and its verification.
    for n in range(3):
        final=field*scale
        achieved=distance(arc(x[:,:3]+final,h))
        slope=scale
        if abs(achieved-goal)<.00022:break
        scale=float(np.clip(scale+(goal-achieved)/reach,-limit,limit))
        if abs(slope-scale)<.0000001:break
    tang=unit(horizontal(np.gradient(u,axis=0)))
    s=np.r_[0.,np.cumsum(length(dx))]
    def offset_of(p):
        xi=s+dot(p-u,tang)
        return np.column_stack([np.interp(xi,s,y)for y in final.T])
    return NS(offset=final,foot=offset_of,scale=slope,amount=final[-1].copy(),target=goal,at=nominal,after=achieved,dt=accept)

def nudge_shin(x,y,da,db,h,active):
    # Move the foot along with the terrain mapping, solve only the change
    # in pole direction. Preserve skin twist, foot pitch and the toe roll.
    p,r=fk(x)
    needs=[]
    for j,delta in [(69,da),(83,db)]:
        d=p[j]-p[j+2]-delta
        extended=(length(L[j+1])+length(L[j+2]))-.0033
        excess=d[:,1]-np.sqrt(np.maximum(.01,extended*extended-length(flat(d))**2))
        needs.append(excess)
    pay=envelope(np.maximum(*needs),.059*h,.00096)*active
    origin=y.copy()
    origin[:,1]-=pay
    for j,delta in [(69,da),(83,db)]:
        u=p[j+1]-p[j]
        v=p[j+2]-p[j+1]
        hint=unit(u)-unit(v)
        hip=origin+mv(r[1],L[j])
        goal=p[j+2]+y-p[1]+delta
        knee,end=bend_chain(hip,goal,hint,length(L[j+1]),length(L[j+2]))
        r[j]=align(u,knee-hip)@r[j]
        r[j+1]=align(v,end-knee)@r[j+1]
    z=from_world(origin,r)
    z[active==0.,3:]=x[active==0.,3:]
    return z,pay

def interval(x,h,t,on,off,goal,limit,exit_margin,shape=1.):
    sm=stretch_map(x,h,t,on,off,goal,limit,.144,exit_margin)
    root=x[:,:3]
    p,r=fk(x,False)
    offsets=[]
    w=smoother(t,on+.024,on+.224)*(1.-smoother(t,off-exit_margin-.006,off-.031))
    for ankle in (71,85):
        # A rolling foot has a stable forefoot until toe release. Follow
        # its supporting part while leaving the free heel light.
        sole=ground(p,r,ankle)
        rise=sole[:,0,1]-sole[:,2,1]
        center=mix(sole[:,0],sole[:,2],smoother(rise,-.018,.042)[:,None])
        delta=sm.foot(center)-sm.offset
        # Bounded correction for the swing, full shift at the stance.
        vel=length(flat(np.gradient(smooth(center,.025*h),axis=0)))*h
        weight=(1.-(.832*(1.-shape)+.288*shape)*ease(vel,1.3,6.8))
        offsets.append(delta*(weight*w)[:,None])
    z,pay=nudge_shin(x,root+sm.offset,*offsets,h,w)
    sm.lower=float(pay.max())
    return z,sm

def section(a,i):
    A,B=a.routes[i:i+2]
    on=A.start/a.hz+A.actor.end
    off=B.start/a.hz+B.actor.begin
    active=np.where((a.t>on-.264)&(a.t<off+.264))[0]
    return int(active[0]),int(active[-1]+1),on,off
def restage(x,a,limit=.182,shape=1.):
    # Displacements are accumulated once, and are rigid on both sides of
    # a running link, including all obstacle contacts.
    delta=np.zeros(3)
    y=x.copy()
    measurements=[]
    last=0
    for i,w in enumerate(a.windows):
        left,right,on,off=section(a,i)
        # The margins can overlap a neighbouring airborne interval by a
        # few samples. Only its rigid offset may change there.
        left=max(last,left)
        assert left/a.hz<=on+.005
        window=a.routes[i+1]
        margin=.361 if window.actor.kind=='Shelter'else .171
        span=slice(left,right)
        body,method=interval(x[span],a.hz,a.t[span],on,off,w.link.goal,limit,margin,shape)
        y[last:left,:3]+=delta
        y[span]=body
        y[span,:3]+=delta
        delta+=method.amount
        window.loc=window.loc+delta
        window.x[:,:3]+=delta
        measurements.append(method)
        last=right
    y[last:,:3]+=delta
    a.fit=measurements
    a.root=y[:,:3]
    return fixq(y),a
def conform(plan,limit=.182,shape=1.,patch=None):
    x,a=synthesize(plan,patch)
    return restage(x,a,limit,shape)
