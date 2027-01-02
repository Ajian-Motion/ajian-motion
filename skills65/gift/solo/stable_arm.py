"""Offset-aware reach for contacts with a short shoulder-to-grip distance.

The lower arm and hand offset give a single virtual segment from elbow to grip.
Solve the elbow on the plane selected by the *grip*, then account for bend and
deviation between the wrist and that virtual segment. Never direct the elbow by
the unstable wrist estimate when the grip is very close to the shoulder.
"""
from types import SimpleNamespace
import numpy as np
from kin12 import L,EX,EY,EZ,PI,RAD,ID,unit,length,cross,mv,dot,smooth,angle,mat,tr,rotvec,ease
from reach12 import estimate,wrist,safeaxis,wrist_cap,palm_directions,limit
from grip12 import muscle_arm

def close_reach(r,root,s,goal,rotation,guide,shape,on,hz,bend=.218,soft=.021):
    w=wrist(s);j=w-2
    start=estimate(root,r,j)
    target=goal-start
    a,b=length(L[j+1]),length(L[w])
    radius=length(target)
    # When the requested grip lies almost on the shoulder, keep the default
    # reach direction continuously defined and allow a contact residual.
    ahead=unit(mv(r[3],EZ))
    d=unit(target+((1-ease(radius,.013,.122))*.102)[:,None]*ahead)
    hint=mv(r[3],s*.797*EX+.109*EY-.205*EZ)
    elbowplane=safeaxis(guide,d,hint)
    q=d.copy()
    fore=d.copy()
    hand=wrist_cap(s,fore,rotation,.382,.427,.206)
    adjust=np.zeros_like(radius)
    for iteration in range(6):
        shift=mv(hand,shape.origin)
        vec=fore*b+shift
        effective=length(vec)
        theta=np.clip(bend+adjust,.059,.56)
        flex=np.clip(2.385+adjust,1.995,2.743)
        low=np.sqrt(a*a+effective**2+2*a*effective*np.cos(flex))
        high=np.sqrt(a*a+effective**2+2*a*effective*np.cos(theta))
        span=limit(radius,low,high,.009)
        gap=(a*a-effective**2+span**2)/(2*span)
        reach=d*gap[:,None]+elbowplane*np.sqrt(np.maximum(1e-8,a*a-gap**2))[:,None]
        upper=unit(reach)
        q=unit(d*span[:,None]-reach)
        fore=unit(q*effective[:,None]-shift)
        hand=wrist_cap(s,fore,rotation,.382,.427,.206)
        adjust=angle(upper,q)-angle(upper,fore)
    muscle_arm(r,s,upper,fore,hand,on,hz,soft)
    point=estimate(root,r,w)+mv(r[w],shape.origin)
    elbow=start+upper*a
    return SimpleNamespace(point=point,delta=length(goal-point),tip=elbow+b*fore,
                    elbow=elbow,hand=hand,axis=mv(r[w],shape.axis))

def qualities(r,s,delta,on):
    """Return rotation increments in degrees and the errors under active contact."""
    j=wrist(s)-2
    limb=np.stack([tr(r[i-1])@r[i] for i in (j,j+1,j+2)],axis=1)
    step=rotvec(tr(limb[:-1])@limb[1:])/RAD
    peak=float(length(step).max())
    change=float(length(np.diff(step,axis=0)).max(initial=0.))
    mask=on>.94
    miss=float(np.percentile(delta[mask],95)) if mask.any()else 0.
    return peak,change,miss
