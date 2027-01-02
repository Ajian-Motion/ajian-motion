"""Selected near-extension support adjustment for the offline pose generator.
When both ankles are constrained, the stricter leg limits pelvis height.
An abrupt switch from one constraint to the other can make a knee lock.
Minimise the knee angle curvature near that event subject to a downward
pelvis correction. The IK still solves both original ankle targets.
"""
import numpy as np
from scipy.linalg import solveh_banded
from scipy.ndimage import maximum_filter1d
from am import length,L,flat,RAD,smooth,smoother

def _penalty(weights):
    """Three diagonals of a weighted second difference normal matrix."""
    d=np.pad(weights,(2,2))
    return d[:-2]+4.*d[1:-1]+d[2:],-2.*(d[1:-2]+d[2:-1]),d[2:-2]

def _energy(hips,lat,legs,hard,rate=.064,steps=4,regular=.039):
    n=len(hard)
    if n<5:return hard
    shift=np.zeros_like(hard)
    reg=(regular/max(.00001,rate))**2
    for k in range(steps):
        d0=np.ones(n);d1=np.zeros(n-1);d2=np.zeros(n-2)
        b0=shift.copy()
        for height,dx,(a,b)in zip(hips,lat,legs):
            h=height-hard-shift
            c=(h*h+dx-a*a-b*b)/(2.*a*b)
            angle=np.arccos(np.clip(c,-.9999,.9999))
            gradient=h/(a*b*np.maximum(.043,np.sin(angle)))
            # The pressure grows smoothly near extension. Deep squats
            # and natural high-velocity steps keep their original arcs.
            w1=1.-np.clip(angle/.734,0.,1.)
            w=np.minimum(1.,w1[1:-1]*1.67)
            q=np.diff(angle,2)
            q0=rate**2*w
            diag,lower1,lower2=_penalty(q0)
            d0+=diag*gradient**2
            d1+=lower1*gradient[1:]*gradient[:-1]
            d2+=lower2*gradient[2:]*gradient[:-2]
            cv=np.pad(q*q0,(2,2))
            b0+=gradient*(cv[:-2]-2.*cv[1:-1]+cv[2:])
        d0+=np.r_[1.,np.ones(n-2)*2.,1.]*reg
        d1-=reg
        b0+=np.r_[0.,np.diff(shift)]*reg-np.r_[np.diff(shift),0.]*reg
        step=solveh_banded(np.stack([d0,np.r_[d1,0.],np.r_[d2,.0,.0]]),-b0,lower=True,check_finite=False)
        shift=np.clip(shift+step*.912,.0,.019)
    return hard+shift


def curvature(heights,dx,legs,shift):
    change=np.zeros_like(shift)
    for h,x,(a,b)in zip(heights,dx,legs):
        c=((h-shift)**2+x-a*a-b*b)/(2*a*b)
        angle=np.arccos(np.clip(c,-1.,1.))
        change[1:-1]=np.maximum(change[1:-1],np.abs(np.diff(angle,2)))
    return change

def support_height(actor,targets,active=True,ankle_change=None):
    costs=[];hips=[];legs=[];lat=[];amp=[]
    for j in (69,83):
        start=actor.at(j)
        amp.append(length(start-targets[j]))
        v=start-targets[j+2]
        a,b=length(L[j+1]),length(L[j+2])
        x=length(flat(v))**2
        costs.append(v[:,1]-np.sqrt(np.maximum(.001,(a+b-.0003)**2-x)))
        hips.append(v[:,1]);lat.append(x);legs.append((a,b))
    hard=np.maximum(.0,np.maximum(*costs))
    if not active or len(hard)<6:return hard
    if ankle_change is not None:
        amp=[np.maximum(v,ankle_change)for v in amp]
    exertion=smoother(np.maximum(*amp),.0,.008)
    baseline=curvature(hips,lat,legs,hard)
    if np.max(baseline*exertion)<1.04*RAD:return hard
    pad=maximum_filter1d(baseline,size=7,mode='nearest')
    support=exertion*smooth(smoother(pad/RAD,1.04,3.22),1.95)
    result=_energy(hips,lat,legs,hard,rate=.116,steps=4)
    correction=support*(result-hard)
    # A short solve may reduce one impulse by producing a larger one
    # next to it. Prefer the unmodified pose if this happens.
    def cost(values):
        return values.max()+.15*np.sqrt(np.sum(np.maximum(.0,values-1.12*RAD)**2))
    limit=cost(baseline)
    for fraction in (1.,.49):
        shift=hard+correction*fraction
        new=curvature(hips,lat,legs,shift)
        if new.max()<=baseline.max()+.012*RAD and cost(new)<limit-.014*RAD:return shift
    return hard
