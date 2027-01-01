"""Keep a fast moving heel clear until it decelerates, before a plant.
Applies to the *generated* swing only. The loaded foot and pelvis stay put.
"""
from kin12 import *
from swing_recover13 import intervals,rephase,key_motion
from types import SimpleNamespace as NS
def contact_measure(x,t,plane=0.):
    p,r=fk(x)
    return {j:traces(p,r,t,j,plane)for j in (71,85)}
def traces(p,r,t,j,plane):
    m=ground(p,r,j)
    h=1./np.median(np.diff(t));v=np.gradient(m,t,axis=0)
    y=m[:,:,1]-plane
    speed=length(flat(v))
    foot_speed=length(v)
    low=y.min(1)
    near= speed[np.arange(len(low)),y.argmin(1)]
    is_fixed=(np.min(np.where(y<.021,foot_speed,np.inf),axis=1)<.485)
    shifts=[]
    for a,b in intervals(is_fixed):
        if b-a<max(2,.046*h) or a<3:continue
        # Locate the last small interval on the approach to this exact plant.
        # Exclude the previous toe-off and the early part of the swing.
        prior=(t<t[a])&(t>t[a]-.21)&(low>.032)
        u=max(0,a-round(.169*h))
        if np.any(prior):u=max(u,np.flatnonzero(prior)[-1])
        available=(t>=t[u])&(t<=t[a])&(low<.013)&(near>.95)
        distance=float(np.sum(near[available])/h)
        shifts.append((a,b,distance,u))
    return NS(near=near,low=low,fixed=is_fixed,shifts=shifts,heel=y[:,0],speed=speed,v=v)
def approach(x,t,plane=.0,start=None,end=None,strength=1.,version=1,records=None):
    if strength<=.0:return x
    if strength>1.:raise ValueError('Clearance should be in [0, 1]')
    p,r=fk(x);hz=1./np.median(np.diff(t))
    out=x
    for j in (71,85):
        m=traces(p,r,t,j,plane)
        high=np.zeros(len(t))
        for a,b,distance,u in m.shifts:
            if (start is not None and t[a]<start) or (end is not None and t[a]>end):continue
            if distance<.031:continue
            z=t[a]-t
            prior=np.where(m.fixed[:a])[0]
            prev=prior[-1] if len(prior)else 0
            margin=t[a]-t[prev]
            if margin<.13:continue
            duration=min(.281,margin)
            if version==1:
                phase=np.clip(z/duration,.0,1.)
                arc=np.sin(np.pi*phase)**2
            else:
                # Shift the velocity peak toward the plant to prevent the foot
                # dropping early when crossing at jogging speed.
                duration=min(.298,margin)
                peak=np.clip(.065+.19*distance,.058,.44*duration)
                arc=smoother(z,.0,peak)*(1.-smoother(z,peak,duration))
            mask=(z>=.008)&(z<=duration)&(m.near>=.81)
            preference=np.clip(.007+.0059*m.near,.009,.039)
            needed=preference-m.low
            weight=ease(distance,.027,.108)
            possible=mask&(arc>.112)
            if not np.any(possible):continue
            amp=np.clip(np.max((needed/(arc+.109))[possible]),.0,.043)*strength*weight
            high=np.maximum(high,amp*arc)
            if records is not None:records.append((j,t[a],distance,amp))
        if not np.any(high):continue
        y=p[j].copy()
        y[:,1]+=high
        rephase(p,r,j,y)
        out=key_motion(out,r,j,high>1e-8)
    return out
