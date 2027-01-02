"""Redistribute horizontal velocity across a transition using reliable sole contacts.
The final translation is applied to every later frame. The joints remain unchanged.
"""
import numpy as np
from am import fk,ground,length,flat,ease,smoother,HZ
def contact_velocity(x,floor=0.):
    p,r=fk(x,False)
    pads=np.concatenate([ground(p,r,j)for j in (71,85)],axis=1)
    motion=np.diff(pads,axis=0);ds=flat(motion)
    clearance=np.maximum(pads[:-1,:,1],pads[1:,:,1])-floor
    # Select a material point with low clearance and low roll speed. At double
    # support, a planted toe and the incoming heel can both carry weight.
    cost=clearance+.59*length(ds);cost-=cost.min(axis=1)[:,None]
    weight=(1.-ease(clearance,.006,.021))*np.exp(-cost/.0052)
    summed=weight.sum(1)
    speed=(ds*weight[:,:,None]).sum(axis=1)/np.maximum(summed[:,None],1.e-8)
    confidence=np.clip(summed,0.,1.)
    return speed,confidence

def distribute(x,*,floor=0.,strength=10.,change=150.,curvature=380.,maximum=.39):
    n=len(x)-1
    if n<7:return x.copy(),np.zeros(3)
    slip,weight=contact_velocity(x,floor)
    unit=np.eye(n);D=np.diff(unit,axis=0)
    D2=np.diff(D,axis=0)
    cost=np.diag(1.+strength*weight)+change*(D.T@D)+curvature*(D2.T@D2)
    v=np.zeros((n,2))
    v[2:-2]=np.linalg.solve(cost[2:-2,2:-2],(-strength*slip*weight[:,None])[2:-2])
    v*=min(1.,maximum/(max(1.e-8,length(v).max())*HZ))
    corr=np.zeros((n+1,3))
    corr[1:,[0,2]]=np.cumsum(v,axis=0)
    result=x.copy();result[:,:3]+=corr
    return result,corr[-1].copy()

def evaluate(q,*,floor=0.):
    """A local transition score, not a realism rating. Uses support-point
    drift, pace changes, penetrations and joint angular shock."""
    from am import local,tr,rotvec,RAD
    mid=q.frame;w=q.radius
    x=q.body[mid-w-1:mid+w+2]
    if len(x)!=2*w+3:
        x=q.body[mid-w:mid+w+1]
    slide,confidence=contact_velocity(x,floor)
    drift=length(slide)*HZ
    slip=float(np.sum(drift*confidence)/max(.1,confidence.sum()))
    speed=length(np.diff(flat(x[:,:3]),axis=0))*HZ
    accel=np.abs(np.diff(speed))*HZ
    jerk=np.abs(np.diff(speed,n=2))*HZ
    delta=np.abs(np.diff(x[:,1],n=2))*HZ*HZ
    theta=local(x)
    velocity=rotvec(tr(theta[:-1])@theta[1:])/RAD
    shock=float(length(np.diff(velocity,axis=0)).max())
    sudden=max(0.,.73*min(speed[0],speed[-1])-speed.min())
    rate=1.+np.mean(speed)*.31
    return float(3.9*slip/rate+.046*accel.max()/rate+.034*jerk.max()/rate+
                 .022*delta.max()/rate+.041*shock+2.*sudden/rate)

def choose_root(x,y,i,j,seconds,level,lead,floor,source):
    """One decision per join. The selected offset propagates to later clips."""
    from locomotion import splice
    from types import SimpleNamespace as State
    result=splice(x,y,i,j,seconds,join='flow',level=level,lead=lead)
    options=[('velocity',result)]
    baseline=splice(x,y,i,j,seconds,join='fixed',shift=(x[i,0]-y[j,0],level,x[i,2]-y[j,2]),lead=lead)
    options.append(('position',baseline))
    for title,q in options.copy():
        k=q.frame;w=q.radius
        m=q.body[k-w:k+w+1]
        adjusted,bias=distribute(m,floor=floor,strength=78.,change=240.,curvature=360.)
        curve=q.body.copy();curve[k-w:k+w+1]=adjusted;curve[k+w+1:,:3]+=bias
        extra=State(**vars(q))
        extra.body=curve;extra.shift=bias+q.shift
        options.append((title+'+support',extra))
    scores=[evaluate(q,floor=floor)for title,q in options]
    index=np.argmin(scores)
    chosen=options[index][1]
    chosen.variant=options[index][0];chosen.rank=scores[index];chosen.selection=source
    return chosen
